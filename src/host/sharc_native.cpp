// SPDX-License-Identifier: GPL-3.0-only
#include "host/sharc_native.hpp"

#include "host/compiler_heap.hpp"
#include "host/native_object_cache.hpp"
#include "host/native_object_key.hpp"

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
#include <llvm/Object/ObjectFile.h>
#include <llvm/Object/SymbolicFile.h>
#include <llvm/Passes/OptimizationLevel.h>
#include <llvm/Passes/PassBuilder.h>
#include <llvm/Support/CodeGen.h>
#include <llvm/Support/Error.h>
#include <llvm/Support/MemoryBuffer.h>
#include <llvm/Support/MemoryBufferRef.h>
#include <llvm/Support/TargetSelect.h>
#include <llvm/TargetParser/Triple.h>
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

constexpr std::string_view optimized_pipeline = "sharc-exact-streamed-o3-v1";
constexpr std::string_view scalar_pipeline = "sharc-exact-streamed-scalar-v1";

bool uses_scalar_pipeline(const llvm::Triple &target) {
  return target.isOSLinux() && target.getArch() == llvm::Triple::x86_64;
}

void optimize(llvm::Module &module, llvm::TargetMachine &machine, bool use_scalar_pipeline) {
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
  auto pipeline = use_scalar_pipeline
                      ? passes.buildO0DefaultPipeline(llvm::OptimizationLevel::O0)
                      : passes.buildPerModuleDefaultPipeline(llvm::OptimizationLevel::O3);
  if (use_scalar_pipeline) {
    llvm::FunctionPassManager scalars;
    scalars.addPass(llvm::SROAPass(llvm::SROAOptions::PreserveCFG));
    scalars.addPass(llvm::InstCombinePass());
    scalars.addPass(llvm::EarlyCSEPass());
    pipeline.addPass(llvm::createModuleToFunctionPassAdaptor(std::move(scalars)));
  }
  pipeline.run(module, modules);
}

llvm::orc::JITTargetMachineBuilder configure_target() {
  static const bool native_ready =
      !llvm::InitializeNativeTarget() && !llvm::InitializeNativeTargetAsmPrinter();
  if (!native_ready) { throw std::runtime_error("LLVM native target initialization failed"); }
  auto target = unwrap(llvm::orc::JITTargetMachineBuilder::detectHost());
  // Large original SPORT units spend substantial startup time in LLVM
  // optimization and register allocation on Linux x86-64.
  target.setCodeGenOptLevel(uses_scalar_pipeline(target.getTargetTriple())
                                ? llvm::CodeGenOptLevel::None
                                : llvm::CodeGenOptLevel::Aggressive);
  return target;
}

bool has_text_export(const llvm::MemoryBuffer &buffer,
                     llvm::Triple::ArchType architecture,
                     llvm::StringRef expected) {
  auto object = llvm::object::ObjectFile::createObjectFile(buffer.getMemBufferRef());
  if (!object) {
    llvm::consumeError(object.takeError());
    return false;
  }
  if ((*object)->getArch() != architecture) { return false; }
  for (const auto &symbol : (*object)->symbols()) {
    auto name = symbol.getName();
    if (!name) {
      llvm::consumeError(name.takeError());
      return false;
    }
    if (*name != expected) { continue; }
    auto section = symbol.getSection();
    if (!section) {
      llvm::consumeError(section.takeError());
      return false;
    }
    return *section != (*object)->section_end() && (*section)->isText();
  }
  return false;
}

class SharcObjects {
public:
  sharc::NativeBuilder builder() noexcept {
    return {.owner = this, .emit = emit, .finish = finish, .reuse = reuse};
  }

private:
  [[nodiscard]] detail::NativeObjectCache::Key key(std::string_view name,
                                                   std::string_view pipeline) const {
    return detail::native_object_key(
        {.core = sharc::Core::compiler_identity(), .pipeline = pipeline}, target_, name);
  }

  static bool reuse(void *owner, std::string_view name) {
    auto &self = *static_cast<SharcObjects *>(owner);
    const auto &cache = detail::native_object_cache(detail::NativeObjectCore::sharc);
    if (!cache.enabled()) { return false; }
    return self.reuse_cached(cache, name, optimized_pipeline) ||
           (self.use_scalar_pipeline_ && self.reuse_cached(cache, name, scalar_pipeline));
  }

  [[nodiscard]] bool reuse_cached(const detail::NativeObjectCache &cache,
                                  std::string_view name,
                                  std::string_view pipeline) {
    auto object = cache.load(key(name, pipeline));
    if (!object ||
        !has_text_export(*object, target_.getTargetTriple().getArch(), jit_->mangle(name))) {
      return false;
    }
    if (auto error = jit_->addObjectFile(std::move(object))) {
      llvm::consumeError(std::move(error));
      return false;
    }
    return true;
  }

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
    optimize(*module, *self.machine_, self.use_scalar_pipeline_);
    auto &compile = self.jit_->getIRCompileLayer().getCompiler();
    auto object = unwrap(compile(*module));
    const auto &cache = detail::native_object_cache(detail::NativeObjectCore::sharc);
    if (cache.enabled()) {
      const auto pipeline = self.use_scalar_pipeline_ ? scalar_pipeline : optimized_pipeline;
      cache.store(self.key(name, pipeline), *object);
    }
    check(self.jit_->addObjectFile(std::move(object)));
    detail::release_compiler_heap();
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

  llvm::orc::JITTargetMachineBuilder target_{configure_target()};
  const bool use_scalar_pipeline_{uses_scalar_pipeline(target_.getTargetTriple())};
  std::unique_ptr<llvm::TargetMachine> machine_{unwrap(target_.createTargetMachine())};
  // Dispatch dependent Mach-O objects off the SHARC owner's stack. The
  // single materialization worker queues further dependencies during linking.
  std::shared_ptr<llvm::orc::LLJIT> jit_{
      unwrap(llvm::orc::LLJITBuilder()
                 .setJITTargetMachineBuilder(target_)
                 .setNumCompileThreads(target_.getTargetTriple().isMacOSX() ? 1U : 0U)
                 .create())};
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
