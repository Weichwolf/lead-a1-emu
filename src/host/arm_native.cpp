// SPDX-License-Identifier: GPL-3.0-only
#include "host/arm_native.hpp"

#include <algorithm>
#include <armv5/core.hpp>
#include <cstdint>
#include <llvm/Bitcode/BitcodeReader.h>
#include <llvm/ExecutionEngine/Orc/IRCompileLayer.h>
#include <llvm/ExecutionEngine/Orc/JITTargetMachineBuilder.h>
#include <llvm/ExecutionEngine/Orc/LLJIT.h>
#include <llvm/IR/BasicBlock.h>
#include <llvm/IR/Constants.h>
#include <llvm/IR/Function.h>
#include <llvm/IR/GlobalValue.h>
#include <llvm/IR/LLVMContext.h>
#include <llvm/IR/Module.h>
#include <llvm/Support/CodeGen.h>
#include <llvm/Support/Error.h>
#include <llvm/Support/MemoryBufferRef.h>
#include <llvm/Support/TargetSelect.h>
#include <llvm/Transforms/Utils/Cloning.h>
#include <llvm/Transforms/Utils/SplitModule.h>
#include <llvm/Transforms/Utils/ValueMapper.h>
#include <memory>
#include <ranges>
#include <span>
#include <stdexcept>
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

bool can_retire_units(const llvm::Module &module, std::span<llvm::Function *const> units) {
  if (!module.global_empty() || !module.alias_empty() || !module.ifunc_empty() ||
      !module.getModuleInlineAsm().empty()) {
    return false;
  }
  const auto visible = std::ranges::count_if(module, [](const llvm::Function &function) {
    return !function.isDeclaration() && !function.hasLocalLinkage();
  });
  return visible == std::ranges::ssize(units) &&
         std::ranges::all_of(units, &llvm::Function::hasExternalLinkage) &&
         std::ranges::all_of(module, [](const llvm::Function &function) {
           if (function.isDeclaration()) { return true; }
           // Each object gets its own local helpers. External definitions remain
           // linkable by name. A block address can require its original definition.
           return !function.hasComdat() &&
                  (function.hasExternalLinkage() ||
                   (function.hasLocalLinkage() && !function.hasAddressTaken())) &&
                  std::ranges::none_of(function, &llvm::BasicBlock::hasAddressTaken);
         });
}

void add_objects(llvm::orc::LLJIT &jit, const armv5::SemanticImage &semantic) {
  llvm::LLVMContext context;
  const auto bitcode = semantic.bitcode();
  const llvm::StringRef bytes(reinterpret_cast<const char *>(bitcode.data()), bitcode.size());
  auto module = unwrap(llvm::parseBitcodeFile(llvm::MemoryBufferRef(bytes, "armv5"), context));
  module->setDataLayout(jit.getDataLayout());
  module->setTargetTriple(jit.getTargetTriple().str());
  std::vector<llvm::Function *> units;
  units.reserve(semantic.exports().size());
  for (const auto &name : semantic.exports()) {
    auto *entry = module->getFunction(name);
    if (entry == nullptr || entry->isDeclaration()) {
      throw std::runtime_error("Missing native ARM export " + name);
    }
    units.push_back(entry);
    // Clang's function sanitizer probes the eight bytes before an indirect
    // call target. Give generated entries a mapped prefix even at page start.
    if (!entry->hasPrefixData()) {
      entry->setPrefixData(llvm::ConstantInt::get(llvm::Type::getInt64Ty(context), 0));
    }
  }
  auto &compile = jit.getIRCompileLayer().getCompiler();
  const auto emit = [&](llvm::Module &part) { check(jit.addObjectFile(unwrap(compile(part)))); };
  if (units.size() == 1) {
    emit(*module);
    return;
  }
  // Register all objects before lookup so references can resolve across units.
  if (can_retire_units(*module, units)) {
    for (auto *unit : units) {
      llvm::ValueToValueMapTy references;
      auto part = llvm::CloneModule(*module, references, [unit](const llvm::GlobalValue *value) {
        return value == unit || value->hasLocalLinkage();
      });
      unit->deleteBody();
      emit(*part);
    }
    return;
  }
  llvm::SplitModule(
      *module,
      static_cast<unsigned int>(units.size()),
      [&](std::unique_ptr<llvm::Module> part) { emit(*part); },
      false,
      true);
}

}

armv5::NativeImage prepare_arm(const armv5::CodeImage &image) {
  const auto semantic = armv5::Core::lower(image);
  release_compiler_heap();
  auto jit = create_jit();
  add_objects(*jit, semantic);
  release_compiler_heap();
  std::vector<armv5::NativeSymbols::Symbol> symbols;
  symbols.reserve(semantic.exports().size());
  for (const auto &name : semantic.exports()) {
    const auto address = unwrap(jit->lookup(name));
    symbols.push_back({.name = name, .address = static_cast<std::uintptr_t>(address.getValue())});
  }
  auto bound =
      armv5::Core::bind(semantic, {.symbols = symbols, .lifetime = std::move(jit), .report = {}});
  release_compiler_heap();
  return bound;
}

}
