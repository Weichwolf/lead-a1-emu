// SPDX-License-Identifier: GPL-3.0-only
#include "host/sharc_native.hpp"

#include "host/compiler_heap.hpp"

#include <cstdint>
#include <llvm/ADT/StringRef.h>
#include <llvm/Analysis/CGSCCPassManager.h>
#include <llvm/Analysis/LoopAnalysisManager.h>
#include <llvm/Bitcode/BitcodeReader.h>
#include <llvm/ExecutionEngine/Orc/JITTargetMachineBuilder.h>
#include <llvm/ExecutionEngine/Orc/LLJIT.h>
#include <llvm/IR/Constants.h>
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
#include <stdexcept>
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

}

sharc::NativeImage prepare_sharc(const sharc::CodeImage &code,
                                 const std::vector<std::uint32_t> &mode1_contexts) {
  const auto semantic =
      sharc::Core::lower(code, {.callbacks = {}, .mode1_contexts = mode1_contexts});
  detail::release_compiler_heap();
  static const bool native_ready =
      !llvm::InitializeNativeTarget() && !llvm::InitializeNativeTargetAsmPrinter();
  if (!native_ready) { throw std::runtime_error("LLVM native target initialization failed"); }
  auto target = unwrap(llvm::orc::JITTargetMachineBuilder::detectHost());
  target.setCodeGenOptLevel(llvm::CodeGenOptLevel::None);
  const auto machine = unwrap(target.createTargetMachine());
  auto jit = std::shared_ptr<llvm::orc::LLJIT>(
      unwrap(llvm::orc::LLJITBuilder().setJITTargetMachineBuilder(std::move(target)).create()));
  auto context = std::make_unique<llvm::LLVMContext>();
  const auto bitcode = semantic.bitcode();
  const llvm::StringRef bytes(reinterpret_cast<const char *>(bitcode.data()), bitcode.size());
  auto module = unwrap(llvm::parseBitcodeFile(llvm::MemoryBufferRef(bytes, "sharc"), *context));
  module->setDataLayout(jit->getDataLayout());
  module->setTargetTriple(jit->getTargetTriple().str());

  for (const auto &name : semantic.exports()) {
    auto *entry = module->getFunction(name);
    if (entry == nullptr || entry->isDeclaration()) {
      throw std::runtime_error("Missing native SHARC export " + name);
    }
    // The function sanitizer reads the eight bytes before an indirect call target.
    if (!entry->hasPrefixData()) {
      entry->setPrefixData(llvm::ConstantInt::get(llvm::Type::getInt64Ty(*context), 0));
    }
  }
  simplify(*module, *machine);
  detail::release_compiler_heap();
  check(jit->addIRModule(llvm::orc::ThreadSafeModule(std::move(module), std::move(context))));
  std::vector<sharc::NativeSymbol> symbols;
  symbols.reserve(semantic.exports().size());
  for (const auto &name : semantic.exports()) {
    const auto address = unwrap(jit->lookup(name));
    symbols.push_back({.name = name, .address = static_cast<std::uintptr_t>(address.getValue())});
  }
  auto native =
      sharc::Core::bind(semantic, {.entries = std::move(symbols), .lifetime = std::move(jit)});
  detail::release_compiler_heap();
  return native;
}

}
