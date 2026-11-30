// SPDX-License-Identifier: GPL-3.0-only
#include "host/arm_native.hpp"

#include <armv5/core.hpp>
#include <cstdint>
#include <llvm/Bitcode/BitcodeReader.h>
#include <llvm/ExecutionEngine/Orc/JITTargetMachineBuilder.h>
#include <llvm/ExecutionEngine/Orc/LLJIT.h>
#include <llvm/IR/Constants.h>
#include <llvm/IR/Function.h>
#include <llvm/IR/LLVMContext.h>
#include <llvm/IR/Module.h>
#include <llvm/Support/CodeGen.h>
#include <llvm/Support/Error.h>
#include <llvm/Support/MemoryBufferRef.h>
#include <llvm/Support/TargetSelect.h>
#include <memory>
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

std::shared_ptr<llvm::orc::LLJIT> create_jit() {
  static const bool native_ready =
      !llvm::InitializeNativeTarget() && !llvm::InitializeNativeTargetAsmPrinter();
  if (!native_ready) { throw std::runtime_error("LLVM native target initialization failed"); }
  auto target = unwrap(llvm::orc::JITTargetMachineBuilder::detectHost());
  target.setCodeGenOptLevel(llvm::CodeGenOptLevel::None);
  return unwrap(llvm::orc::LLJITBuilder().setJITTargetMachineBuilder(std::move(target)).create());
}

void add_module(llvm::orc::LLJIT &jit, const armv5::SemanticImage &semantic) {
  auto context = std::make_unique<llvm::LLVMContext>();
  const auto bitcode = semantic.bitcode();
  const llvm::StringRef bytes(reinterpret_cast<const char *>(bitcode.data()), bitcode.size());
  auto module = unwrap(llvm::parseBitcodeFile(llvm::MemoryBufferRef(bytes, "armv5"), *context));
  module->setDataLayout(jit.getDataLayout());
  module->setTargetTriple(jit.getTargetTriple().str());
  for (const auto &name : semantic.exports()) {
    auto *entry = module->getFunction(name);
    if (entry == nullptr || entry->isDeclaration()) {
      throw std::runtime_error("Missing native ARM export " + name);
    }
    // Clang's function sanitizer probes the eight bytes before an indirect
    // call target. Give generated entries a mapped prefix even at page start.
    if (!entry->hasPrefixData()) {
      entry->setPrefixData(llvm::ConstantInt::get(llvm::Type::getInt64Ty(*context), 0));
    }
  }
  check(jit.addIRModule(llvm::orc::ThreadSafeModule(std::move(module), std::move(context))));
}

}

armv5::NativeImage prepare_arm(const armv5::CodeImage &image) {
  const auto semantic = armv5::Core::lower(image);
  auto jit = create_jit();
  add_module(*jit, semantic);
  std::vector<armv5::NativeSymbols::Symbol> symbols;
  symbols.reserve(semantic.exports().size());
  for (const auto &name : semantic.exports()) {
    const auto address = unwrap(jit->lookup(name));
    symbols.push_back({.name = name, .address = static_cast<std::uintptr_t>(address.getValue())});
  }
  return armv5::Core::bind(semantic,
                           {.symbols = symbols, .lifetime = std::move(jit), .report = {}});
}

}
