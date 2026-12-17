// SPDX-License-Identifier: GPL-3.0-only
#include "host/sharc_native.hpp"

#include "host/compiler_heap.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <llvm/ADT/StringRef.h>
#include <llvm/Analysis/CGSCCPassManager.h>
#include <llvm/Analysis/LoopAnalysisManager.h>
#include <llvm/Bitcode/BitcodeReader.h>
#include <llvm/ExecutionEngine/Orc/IRCompileLayer.h>
#include <llvm/ExecutionEngine/Orc/JITTargetMachineBuilder.h>
#include <llvm/ExecutionEngine/Orc/LLJIT.h>
#include <llvm/IR/Function.h>
#include <llvm/IR/LLVMContext.h>
#include <llvm/IR/Module.h>
#include <llvm/IR/PassManager.h>
#include <llvm/Passes/OptimizationLevel.h>
#include <llvm/Passes/PassBuilder.h>
#include <llvm/Support/CodeGen.h>
#include <llvm/Support/Error.h>
#include <llvm/Support/MemoryBufferRef.h>
#include <llvm/Support/TargetSelect.h>
#include <llvm/Transforms/InstCombine/InstCombine.h>
#include <llvm/Transforms/Scalar/EarlyCSE.h>
#include <llvm/Transforms/Scalar/SROA.h>
#include <memory>
#include <sharc/core.hpp>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace lead_a1 {
namespace {

void check(llvm::Error error) {
  if (error) { throw std::runtime_error(llvm::toString(std::move(error))); }
}

template <class T> T unwrap(llvm::Expected<T> result) {
  if (!result) { check(result.takeError()); }
  return std::move(*result);
}

void simplify(llvm::Module &module, llvm::TargetMachine &machine) {
  llvm::LoopAnalysisManager loops;
  llvm::FunctionAnalysisManager functions;
  llvm::CGSCCAnalysisManager calls;
  llvm::ModuleAnalysisManager modules;
  llvm::PassBuilder passes(&machine);
  passes.registerModuleAnalyses(modules);
  passes.registerCGSCCAnalyses(calls);
  passes.registerFunctionAnalyses(functions);
  passes.registerLoopAnalyses(loops);
  passes.crossRegisterProxies(loops, functions, calls, modules);
  auto pipeline = passes.buildO0DefaultPipeline(llvm::OptimizationLevel::O0);
  llvm::FunctionPassManager scalars;
  scalars.addPass(llvm::SROAPass(llvm::SROAOptions::PreserveCFG));
  scalars.addPass(llvm::InstCombinePass());
  scalars.addPass(llvm::EarlyCSEPass());
  pipeline.addPass(llvm::createModuleToFunctionPassAdaptor(std::move(scalars)));
  pipeline.run(module, modules);
}

class SharcObjects {
public:
  SharcObjects() {
    static const bool native_ready =
        !llvm::InitializeNativeTarget() && !llvm::InitializeNativeTargetAsmPrinter();
    if (!native_ready) { throw std::runtime_error("LLVM native target initialization failed"); }
    auto target = unwrap(llvm::orc::JITTargetMachineBuilder::detectHost());
    target.setCodeGenOptLevel(llvm::CodeGenOptLevel::None);
    machine_ = unwrap(target.createTargetMachine());
    jit_ = unwrap(llvm::orc::LLJITBuilder().setJITTargetMachineBuilder(std::move(target)).create());
  }

  sharc::NativeBuilder builder() noexcept {
    return {.owner = this, .emit = emit, .finish = finish};
  }

private:
  static void emit(void *owner, std::string_view name, std::span<const std::byte> bitcode) {
    auto &self = *static_cast<SharcObjects *>(owner);
    llvm::LLVMContext context;
    const llvm::StringRef bytes(reinterpret_cast<const char *>(bitcode.data()), bitcode.size());
    auto module = unwrap(llvm::parseBitcodeFile(llvm::MemoryBufferRef(bytes, name), context));
    module->setDataLayout(self.jit_->getDataLayout());
    module->setTargetTriple(self.jit_->getTargetTriple().str());
    const auto *entry = module->getFunction(name);
    if (entry == nullptr || entry->isDeclaration() || !entry->hasPrefixData()) {
      throw std::runtime_error("Missing native SHARC entry or prefix: " + std::string(name));
    }
    simplify(*module, *self.machine_);
    auto &compile = self.jit_->getIRCompileLayer().getCompiler();
    check(self.jit_->addObjectFile(unwrap(compile(*module))));
  }

  static sharc::NativeSymbols finish(void *owner, std::span<const std::string> exports) {
    auto &self = *static_cast<SharcObjects *>(owner);
    std::vector<sharc::NativeSymbol> symbols;
    symbols.reserve(exports.size());
    // Resolve inter-unit branches after all objects are available to the linker.
    for (const auto &name : exports) {
      const auto address = unwrap(self.jit_->lookup(name));
      symbols.push_back({.name = name, .address = static_cast<std::uintptr_t>(address.getValue())});
    }
    return {.entries = std::move(symbols), .lifetime = std::move(self.jit_)};
  }

  std::unique_ptr<llvm::TargetMachine> machine_;
  std::shared_ptr<llvm::orc::LLJIT> jit_;
};

}

sharc::NativeImage prepare_sharc(const sharc::CodeImage &code,
                                 const std::vector<std::uint32_t> &mode1_contexts) {
  SharcObjects objects;
  const bool owner_boundaries = std::ranges::any_of(
      code.variants, [](const auto &variant) { return !variant.owner_boundaries.empty(); });
  auto native = sharc::Core::compile(
      code,
      {.callbacks = {}, .mode1_contexts = mode1_contexts, .owner_io_boundaries = owner_boundaries},
      objects.builder());
  detail::release_compiler_heap();
  return native;
}

}
