// SPDX-License-Identifier: GPL-3.0-only
#include "host/native_object_cache.hpp"

#include <array>
#include <atomic>
#include <barrier>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <ios>
#include <iostream>
#include <llvm/ADT/ArrayRef.h>
#include <llvm/ADT/ScopeExit.h>
#include <llvm/ADT/SmallString.h>
#include <llvm/ADT/StringExtras.h>
#include <llvm/Support/FileSystem.h>
#include <llvm/Support/MemoryBuffer.h>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>

namespace {

using Cache = lead_a1::detail::NativeObjectCache;
using Core = lead_a1::detail::NativeObjectCore;
constexpr Cache::Key first{1, 2, 3};
constexpr Cache::Key second{1, 2, 4};

std::filesystem::path record(const std::filesystem::path &root, const Cache::Key &key) {
  return root / (llvm::toHex(llvm::ArrayRef(key), true) + ".object");
}

void check_integrity(const std::filesystem::path &root, const Cache &cache) {
  if (cache.load(first)) { throw std::runtime_error("Unexpected cold cache hit"); }
  const auto object = llvm::MemoryBuffer::getMemBufferCopy("owned relocatable object fixture");
  cache.store(first, *object);
  const auto read = cache.load(first);
  if (!read || read->getBuffer() != object->getBuffer() || cache.load(second)) {
    throw std::runtime_error("Cache did not preserve its payload and input identity");
  }
  std::filesystem::copy_file(record(root, first), record(root, second));
  if (cache.load(second)) {
    throw std::runtime_error("Renamed record bypassed its input identity");
  }
  {
    std::ofstream altered(record(root, first), std::ios::app | std::ios::binary);
    altered.put('!');
  }
  if (cache.load(first)) { throw std::runtime_error("Altered record passed integrity validation"); }
  cache.store(first, *object);
  if (const auto repaired = cache.load(first);
      !repaired || repaired->getBuffer() != object->getBuffer()) {
    throw std::runtime_error("Cache did not replace an invalid record");
  }
}

void check_batch(const Cache &cache) {
  constexpr Cache::Key batch_first{2, 1};
  constexpr Cache::Key batch_second{2, 2};
  const auto a = llvm::MemoryBuffer::getMemBufferCopy("first owned batch object");
  const auto b = llvm::MemoryBuffer::getMemBufferCopy("second owned batch object");
  Cache::Batch batch(cache);
  batch.add(batch_first, *a);
  batch.add(batch_second, *b);
  if (cache.load(batch_first) || cache.load(batch_second)) {
    throw std::runtime_error("A native object batch was visible before publication");
  }
  batch.publish();
  const auto cached_a = cache.load(batch_first);
  const auto cached_b = cache.load(batch_second);
  if (!cached_a || !cached_b || cached_a->getBuffer() != a->getBuffer() ||
      cached_b->getBuffer() != b->getBuffer()) {
    throw std::runtime_error("Batch publication did not preserve both cache records");
  }
}

void check_retention(const std::filesystem::path &root, const Cache &cache) {
  using Clock = std::filesystem::file_time_type::clock;
  constexpr std::uintmax_t sparse_bytes = std::uintmax_t{1} << 28U;
  constexpr std::size_t old_records = 8;
  constexpr std::uint8_t old_namespace = 0xfd;
  constexpr auto oldest_age = std::chrono::hours(24);
  std::array<std::filesystem::path, old_records> retired;
  for (std::size_t index = 0; index < retired.size(); ++index) {
    const Cache::Key old_key{old_namespace, static_cast<std::uint8_t>(index)};
    auto &file = retired[index];
    file = record(root, old_key);
    std::ofstream(file).put('a');
    std::filesystem::resize_file(file, sparse_bytes);
    std::filesystem::last_write_time(file, Clock::now() - oldest_age + std::chrono::hours(index));
  }
  auto stale = record(root, first);
  stale += ".tmp-Ab7Zx1";
  std::ofstream(stale).put('s');
  const auto unrelated = stale.parent_path() / "operator-notes.object";
  std::ofstream(unrelated).put('u');

  constexpr auto workers = 4U;
  constexpr std::uint8_t writer_namespace = 0xbe;
  std::barrier start(workers);
  std::atomic<bool> invalid{};
  std::array<std::jthread, workers> writers;
  std::size_t worker = 0;
  for (auto &writer : writers) {
    writer = std::jthread([&, work = worker++] {
      const Cache::Key key{writer_namespace, static_cast<std::uint8_t>(work)};
      const auto text = "cache payload " + std::to_string(work);
      const auto payload = llvm::MemoryBuffer::getMemBufferCopy(text);
      start.arrive_and_wait();
      for (unsigned repeat = 0; repeat < 16; ++repeat) {
        cache.store(first, *payload);
        const auto shared = cache.load(first);
        if (shared && !shared->getBuffer().starts_with("cache payload ")) { invalid.store(true); }
        cache.store(key, *payload);
        const auto result = cache.load(key);
        if (!result || result->getBuffer() != text) { invalid.store(true); }
      }
    });
  }
  for (auto &writer : writers) { writer.join(); }
  if (invalid.load() || std::filesystem::exists(stale) ||
      std::filesystem::exists(retired.front()) || !std::filesystem::exists(retired.back()) ||
      !std::filesystem::exists(unrelated)) {
    throw std::runtime_error("Cache retention or concurrent publication failed");
  }
}

void check_core_budgets(const std::filesystem::path &legacy, const Cache &arm) {
  const Cache sharc(legacy.parent_path(), Core::sharc);
  const auto before = arm.load(first);
  if (!before || sharc.load(first)) {
    throw std::runtime_error("A scoped ARM object appeared in the SHARC cache");
  }
  const auto arm_record = record(legacy / "armv5", first);
  const auto timestamp = std::filesystem::last_write_time(arm_record);
  check_retention(legacy / "sharc", sharc);
  const auto after = arm.load(first);
  if (!after || after->getBuffer() != before->getBuffer() ||
      std::filesystem::last_write_time(arm_record) != timestamp) {
    throw std::runtime_error("SHARC retention altered a scoped ARM record");
  }
}

void check_legacy_read(const std::filesystem::path &legacy, const Cache &arm) {
  const auto scoped_record = record(legacy / "armv5", first);
  const auto legacy_record = record(legacy, first);
  const auto original = arm.load(first);
  std::filesystem::rename(scoped_record, legacy_record);
  const auto reused = arm.load(first);
  if (!original || !reused || reused->getBuffer() != original->getBuffer() ||
      std::filesystem::exists(scoped_record)) {
    throw std::runtime_error("The scoped cache did not reuse a matching legacy record");
  }
  const auto timestamp = std::filesystem::last_write_time(legacy_record);
  const auto replacement = llvm::MemoryBuffer::getMemBufferCopy("owned scoped fixture");
  arm.store(first, *replacement);
  const auto scoped = arm.load(first);
  if (!scoped || scoped->getBuffer() != replacement->getBuffer() ||
      std::filesystem::last_write_time(legacy_record) != timestamp) {
    throw std::runtime_error("A scoped cache write replaced its legacy input");
  }
}

}

int main() try {
  const Cache disabled({}, Core::armv5);
  if (disabled.enabled() || disabled.load(first)) {
    throw std::runtime_error("The cache was enabled without a configured directory");
  }

  llvm::SmallString<128> directory;
  if (const auto error =
          llvm::sys::fs::createUniqueDirectory("lead-a1-native-cache-test", directory)) {
    throw std::system_error(error, "Create cache test directory");
  }
  const std::filesystem::path root(directory.str().str());
  const auto cleanup = llvm::make_scope_exit([&root] {
    std::error_code ignored;
    std::filesystem::remove_all(root, ignored);
  });
  const Cache arm(root, Core::armv5);
  const auto legacy = root / "lead-a1-native-v2";
  check_integrity(legacy / "armv5", arm);
  check_batch(arm);
  check_core_budgets(legacy, arm);
  check_legacy_read(legacy, arm);
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
