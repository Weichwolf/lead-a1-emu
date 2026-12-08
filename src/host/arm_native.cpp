// SPDX-License-Identifier: GPL-3.0-only
#include "host/arm_native.hpp"

#include <armv5/core.hpp>
#include <cstddef>
#include <cstdint>
#include <llvm/ADT/StringRef.h>
#include <llvm/Bitcode/BitcodeReader.h>
#include <llvm/ExecutionEngine/Orc/IRCompileLayer.h>
#include <llvm/ExecutionEngine/Orc/JITTargetMachineBuilder.h>
#include <llvm/ExecutionEngine/Orc/LLJIT.h>
#include <llvm/IR/DebugInfo.h>
#include <llvm/IR/Function.h>
#include <llvm/IR/LLVMContext.h>
#include <llvm/IR/Module.h>
#include <llvm/Support/CodeGen.h>
#include <llvm/Support/Error.h>
#include <llvm/Support/MemoryBufferRef.h>
#include <llvm/Support/TargetSelect.h>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#if defined(__GLIBC__)
#include <malloc.h>
#endif

namespace lead_a1 {
namespace {

void check(llvm::Error error) {
  if (error) { throw std::runtime_error(llvm::toString(std::move(error))); }
}

template <class T> T unwrap(llvm::Expected<T> result) {
  if (!result) { check(result.takeError()); }
  return std::move(*result);
}

std::shared_ptr<llvm::orc::LLJIT> create_jit() {
  static const bool native_ready =
      !llvm::InitializeNativeTarget() && !llvm::InitializeNativeTargetAsmPrinter();
  if (!native_ready) { throw std::runtime_error("LLVM native target initialization failed"); }
  auto target = unwrap(llvm::orc::JITTargetMachineBuilder::detectHost());
  target.setCodeGenOptLevel(llvm::CodeGenOptLevel::None);
  return unwrap(llvm::orc::LLJITBuilder().setJITTargetMachineBuilder(std::move(target)).create());
}

void release_compiler_heap() {
#if defined(__GLIBC__)
  // LLVM's released IR allocations can leave whole pages in glibc's arenas.
  static_cast<void>(malloc_trim(0));
#endif
}

class ArmObjects {
public:
  armv5::NativeBuilder builder() noexcept {
    return {.owner = this, .emit = emit, .finish = finish};
  }

private:
  static void emit(void *owner, std::string_view name, std::span<const std::byte> bitcode) {
    auto &self = *static_cast<ArmObjects *>(owner);
    self.add(name, bitcode);
    release_compiler_heap();
    // Materialize each object before the compiler allocates the next unit.
    const auto address = unwrap(self.jit_->lookup(llvm::StringRef(name)));
    self.symbols_.push_back(
        {.name = std::string(name), .address = static_cast<std::uintptr_t>(address.getValue())});
  }

  void add(std::string_view name, std::span<const std::byte> bitcode) {
    llvm::LLVMContext context;
    const llvm::StringRef bytes(reinterpret_cast<const char *>(bitcode.data()), bitcode.size());
    auto module = unwrap(llvm::parseBitcodeFile(llvm::MemoryBufferRef(bytes, "armv5"), context));
    module->setDataLayout(jit_->getDataLayout());
    module->setTargetTriple(jit_->getTargetTriple().str());
    // Exact mode reports guest faults in the core. No native fault map is needed.
    llvm::StripDebugInfo(*module);
    const auto *entry = module->getFunction(name);
    if (entry == nullptr || entry->isDeclaration() || !entry->hasPrefixData()) {
      throw std::runtime_error("Missing native ARM entry or prefix: " + std::string(name));
    }
    auto &compile = jit_->getIRCompileLayer().getCompiler();
    check(jit_->addObjectFile(unwrap(compile(*module))));
  }

  static armv5::NativeSymbols finish(void *owner, std::span<const std::string> /*exports*/) {
    auto &self = *static_cast<ArmObjects *>(owner);
    release_compiler_heap();
    return {.symbols = self.symbols_, .lifetime = std::move(self.jit_), .report = {}};
  }

  std::shared_ptr<llvm::orc::LLJIT> jit_{create_jit()};
  std::vector<armv5::NativeSymbols::Symbol> symbols_;
};

}

armv5::NativeImage prepare_arm(const armv5::CodeImage &image) {
  ArmObjects objects;
  return armv5::Core::compile(image, {}, objects.builder());
}

}
