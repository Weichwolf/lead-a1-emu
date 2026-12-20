// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstdint>
#include <filesystem>
#include <llvm/Support/MemoryBuffer.h>
#include <llvm/Support/SHA256.h>
#include <memory>
#include <span>
#include <vector>

namespace lead_a1::detail {

enum class NativeObjectCore : std::uint8_t { armv5, sharc };

class NativeObjectCache {
public:
  using Key = decltype(llvm::SHA256{}.final());

private:
  struct Write {
    Key key;
    std::unique_ptr<llvm::MemoryBuffer> object;
  };

public:
  class Batch {
  public:
    explicit Batch(const NativeObjectCache &cache) noexcept : cache_(cache) {}

    void add(const Key &key, const llvm::MemoryBuffer &object);
    void publish();

  private:
    const NativeObjectCache &cache_;
    std::vector<Write> entries_;
    std::uintmax_t bytes_{};
  };

  NativeObjectCache(std::filesystem::path root, NativeObjectCore core);

  [[nodiscard]] bool enabled() const noexcept { return !root_.empty(); }

  [[nodiscard]] std::unique_ptr<llvm::MemoryBuffer> load(const Key &key) const;
  void store(const Key &key, const llvm::MemoryBuffer &object) const;

private:
  void store_batch(std::span<const Write> entries, std::uintmax_t bytes) const;

  std::filesystem::path root_;
  std::filesystem::path legacy_root_;
};

[[nodiscard]] const NativeObjectCache &native_object_cache(NativeObjectCore core);

}
