// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <filesystem>
#include <llvm/Support/MemoryBuffer.h>
#include <llvm/Support/SHA256.h>
#include <memory>

namespace lead_a1::detail {

class NativeObjectCache {
public:
  using Key = decltype(llvm::SHA256{}.final());

  explicit NativeObjectCache(std::filesystem::path root);

  [[nodiscard]] bool enabled() const noexcept { return !root_.empty(); }

  [[nodiscard]] std::unique_ptr<llvm::MemoryBuffer> load(const Key &key) const;
  void store(const Key &key, const llvm::MemoryBuffer &object) const;

private:
  std::filesystem::path root_;
};

[[nodiscard]] const NativeObjectCache &native_object_cache();

}
