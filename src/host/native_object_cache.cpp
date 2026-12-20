// SPDX-License-Identifier: GPL-3.0-only
#include "host/native_object_cache.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <llvm/ADT/ArrayRef.h>
#include <llvm/ADT/SmallString.h>
#include <llvm/ADT/StringExtras.h>
#include <llvm/ADT/StringRef.h>
#include <llvm/Support/Error.h>
#include <llvm/Support/FileSystem.h>
#include <llvm/Support/MemoryBuffer.h>
#include <llvm/Support/Path.h>
#include <llvm/Support/Process.h>
#include <llvm/Support/SHA256.h>
#include <llvm/Support/raw_ostream.h>
#include <memory>
#include <span>
#include <system_error>
#include <unistd.h>
#include <utility>
#include <vector>
#if defined(__APPLE__)
#include <sys/fcntl.h>
#else
#include <fcntl.h>
#include <sys/file.h>
#endif

namespace lead_a1::detail {
namespace {

using Key = NativeObjectCache::Key;
constexpr std::uintmax_t cache_limit = std::uintmax_t{2} << 30U;
constexpr std::uintmax_t object_limit = std::uintmax_t{1} << 28U;
constexpr auto record_header = 2 * Key{}.size();
constexpr unsigned lock_permissions =
    unsigned{llvm::sys::fs::owner_read} | unsigned{llvm::sys::fs::owner_write};

llvm::StringRef as_text(const Key &key) {
  return {reinterpret_cast<const char *>(key.data()), key.size()};
}

Key digest(llvm::StringRef bytes) {
  return llvm::SHA256::hash({reinterpret_cast<const std::uint8_t *>(bytes.data()), bytes.size()});
}

std::filesystem::path record_path(const std::filesystem::path &root, const Key &key) {
  return root / (llvm::toHex(llvm::ArrayRef(key), true) + ".object");
}

class Lock {
public:
  explicit Lock(const std::filesystem::path &root)
      : fd_(::open((root / ".lock").c_str(), O_RDWR | O_CREAT | O_CLOEXEC, lock_permissions)) {}

  ~Lock() {
    if (fd_ >= 0) { static_cast<void>(::close(fd_)); }
  }

  Lock(const Lock &) = delete;
  Lock &operator=(const Lock &) = delete;

  [[nodiscard]] bool acquire() const { return fd_ >= 0 && ::flock(fd_, LOCK_EX) == 0; }

private:
  int fd_;
};

bool record_name(llvm::StringRef name) {
  constexpr std::size_t hex_size = 2 * Key{}.size();
  return name.ends_with(".object") && name.drop_back(7).size() == hex_size &&
         std::ranges::all_of(name.take_front(hex_size), llvm::isHexDigit);
}

struct Record {
  std::filesystem::path path;
  std::uintmax_t bytes;
  std::filesystem::file_time_type written;
};

bool collect(const std::filesystem::path &directory,
             std::vector<Record> &records,
             std::vector<std::filesystem::path> &stale,
             std::uintmax_t &retained,
             const std::filesystem::path &excluded) {
  std::error_code error;
  auto file = std::filesystem::directory_iterator(directory, error);
  const auto end = std::filesystem::directory_iterator{};
  while (file != end && !error) {
    if (file->path() != excluded &&
        file->symlink_status(error).type() == std::filesystem::file_type::regular) {
      const auto name = file->path().filename().string();
      const auto [record, temporary] = llvm::StringRef(name).split(".tmp-");
      if (record_name(record)) {
        if (temporary.size() == 6 && std::ranges::all_of(temporary, llvm::isAlnum)) {
          stale.push_back(file->path());
        } else if (temporary.empty() && record == name) {
          const auto bytes = file->file_size(error);
          if (error || bytes > std::numeric_limits<std::uintmax_t>::max() - retained) {
            return false;
          }
          retained += bytes;
          records.push_back({.path = file->path(), .bytes = bytes, .written = {}});
        }
      }
    }
    if (error) { return false; }
    file.increment(error);
  }
  return !error;
}

bool admit(const std::filesystem::path &directory,
           std::uintmax_t incoming,
           const std::filesystem::path &excluded = {}) {
  std::vector<Record> records;
  std::vector<std::filesystem::path> stale;
  std::uintmax_t retained{};
  if (!collect(directory, records, stale, retained, excluded)) { return false; }
  std::error_code error;
  // The caller holds the same lock used when creating these records.
  for (const auto &temporary : stale) {
    if (!std::filesystem::remove(temporary, error) || error) { return false; }
  }
  const auto capacity = cache_limit - incoming;
  if (retained <= capacity) { return true; }
  for (auto &record : records) {
    record.written = std::filesystem::last_write_time(record.path, error);
    if (error) { return false; }
  }
  std::ranges::sort(records, {}, &Record::written);
  for (const auto &record : records) {
    if (!std::filesystem::remove(record.path, error) || error) { return false; }
    retained -= record.bytes;
    if (retained <= capacity) { return true; }
  }
  return false;
}

}

NativeObjectCache::NativeObjectCache(std::filesystem::path root, NativeObjectCore core) {
  if (root.empty()) { return; }
  root /= "lead-a1-native-v2";
  auto scoped = root / (core == NativeObjectCore::armv5 ? "armv5" : "sharc");
  std::error_code error;
  std::filesystem::create_directories(scoped, error);
  if (!error) {
    root_ = std::move(scoped);
    legacy_root_ = std::move(root);
  }
}

namespace {

std::unique_ptr<llvm::MemoryBuffer> load_record(const std::filesystem::path &root, const Key &key) {
  const auto path = record_path(root, key);
  std::error_code error;
  const auto size = std::filesystem::file_size(path, error);
  if (error || size > object_limit || size <= record_header) { return {}; }
  auto file = llvm::MemoryBuffer::getFile(path.string(), false, false);
  if (!file) { return {}; }
  const auto record = (*file)->getBuffer();
  if (record.size() != size || record.take_front(key.size()) != as_text(key)) { return {}; }
  const auto bytes = record.drop_front(record_header);
  if (record.substr(key.size(), key.size()) != as_text(digest(bytes))) { return {}; }
  return llvm::MemoryBuffer::getMemBufferCopy(bytes, path.string());
}

}

std::unique_ptr<llvm::MemoryBuffer> NativeObjectCache::load(const Key &key) const {
  if (!enabled()) { return {}; }
  auto object = load_record(root_, key);
  if (object) { return object; }
  return load_record(legacy_root_, key);
}

namespace {

void write_record(const std::filesystem::path &target,
                  const Key &key,
                  const llvm::MemoryBuffer &object) {
  constexpr unsigned mode =
      unsigned{llvm::sys::fs::owner_read} | unsigned{llvm::sys::fs::owner_write};
  const auto path = target.string();
  auto file = llvm::sys::fs::TempFile::create(path + ".tmp-%%%%%%", mode);
  if (!file) {
    llvm::consumeError(file.takeError());
    return;
  }
  const auto bytes = object.getBuffer();
  llvm::raw_fd_ostream output(file->FD, false);
  output << as_text(key) << as_text(digest(bytes)) << bytes;
  output.flush();
  if (output.has_error()) {
    output.clear_error();
    llvm::consumeError(file->discard());
    return;
  }
  llvm::consumeError(file->keep(path));
}

}

void NativeObjectCache::store(const Key &key, const llvm::MemoryBuffer &object) const {
  if (!enabled() || object.getBufferSize() > object_limit - record_header) { return; }
  const Lock lock(root_);
  const auto target = record_path(root_, key);
  if (!lock.acquire() || !admit(root_, object.getBufferSize() + record_header, target)) { return; }
  write_record(target, key, object);
}

void NativeObjectCache::store_batch(std::span<const Write> entries, std::uintmax_t bytes) const {
  const Lock lock(root_);
  // Reserve the entire batch before writing. Until replaced, an existing
  // record still consumes its space, including after a failed write.
  if (!lock.acquire() || !admit(root_, bytes)) { return; }
  for (const auto &entry : entries) {
    write_record(record_path(root_, entry.key), entry.key, *entry.object);
  }
}

void NativeObjectCache::Batch::add(const Key &key, const llvm::MemoryBuffer &object) {
  if (!cache_.enabled() || object.getBufferSize() > object_limit - record_header) { return; }
  constexpr std::uintmax_t batch_limit = std::uintmax_t{4} << 20U;
  constexpr std::size_t maximum_entries = 64;
  const auto bytes = object.getBufferSize() + record_header;
  if (bytes > batch_limit - bytes_ || entries_.size() == maximum_entries) { publish(); }
  if (bytes > batch_limit) {
    cache_.store(key, object);
    return;
  }
  entries_.push_back(
      {.key = key, .object = llvm::MemoryBuffer::getMemBufferCopy(object.getBuffer())});
  bytes_ += bytes;
}

void NativeObjectCache::Batch::publish() {
  if (entries_.empty()) { return; }
  if (entries_.size() == 1) {
    cache_.store(entries_.front().key, *entries_.front().object);
  } else {
    cache_.store_batch(entries_, bytes_);
  }
  entries_.clear();
  bytes_ = 0;
}

const NativeObjectCache &native_object_cache(NativeObjectCore core) {
  static const auto root = []() -> std::filesystem::path {
    if (const auto configured = llvm::sys::Process::GetEnv("LEAD_A1_NATIVE_CACHE")) {
      return *configured;
    }
    llvm::SmallString<128> directory;
    if (!llvm::sys::path::cache_directory(directory)) { return {}; }
    llvm::sys::path::append(directory, "lead-a1-emu");
    return directory.c_str();
  }();
  if (core == NativeObjectCore::armv5) {
    static const NativeObjectCache arm(root, NativeObjectCore::armv5);
    return arm;
  }
  static const NativeObjectCache sharc(root, NativeObjectCore::sharc);
  return sharc;
}

}
