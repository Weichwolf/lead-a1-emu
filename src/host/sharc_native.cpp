// SPDX-License-Identifier: GPL-3.0-only
#include "host/sharc_native.hpp"

#include "host/compiler_heap.hpp"
#include "host/native_compilation.hpp"
#include "host/native_object_cache.hpp"
#include "host/native_object_key.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <llvm/ADT/StringRef.h>
#include <llvm/Analysis/CGSCCPassManager.h>
#include <llvm/Analysis/LoopAnalysisManager.h>
#include <llvm/Bitcode/BitcodeReader.h>
#include <llvm/ExecutionEngine/Orc/CompileUtils.h>
#include <llvm/ExecutionEngine/Orc/IRCompileLayer.h>
#include <llvm/ExecutionEngine/Orc/JITTargetMachineBuilder.h>
#include <llvm/ExecutionEngine/Orc/LLJIT.h>
#include <llvm/ExecutionEngine/Orc/ThreadSafeModule.h>
#include <llvm/IR/Function.h>
#include <llvm/IR/LLVMContext.h>
#include <llvm/IR/Module.h>
#include <llvm/IR/PassManager.h>
#include <llvm/Object/ObjectFile.h>
#include <llvm/Object/SymbolSize.h>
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
#include <unordered_set>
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

std::atomic<std::uint64_t> compiled_objects{};

constexpr std::string_view optimized_pipeline = "sharc-exact-streamed-o3-v1";
constexpr std::string_view scalar_pipeline = "sharc-exact-streamed-scalar-v1";
constexpr std::string_view linux_large_pipeline = "sharc-exact-linux-scalar-ir-less-v1";
constexpr std::string_view linux_o1_pipeline = "sharc-exact-linux-o1-ir-less-v1";
// Larger Linux bodies benefit from register allocation before linking.
constexpr std::size_t linux_large_body_bytes = std::size_t{1} << 19U;
// The two sampled bodies that benefit from O1 exceed this size
// after the bounded scalar pipeline and optimized register allocation.
constexpr std::size_t linux_o1_body_bytes = 1'000'000;
// Large inputs can select O1 before generating a scalar object. The text
// size check still applies to smaller inputs and prepared scalar records.
constexpr std::size_t linux_o1_input_bytes = std::size_t{4} << 20U;

bool native_body_at_least(const llvm::MemoryBuffer &buffer,
                          llvm::StringRef expected,
                          std::size_t threshold) {
  if (buffer.getBufferSize() < threshold) { return false; }
  auto object = llvm::object::ObjectFile::createObjectFile(buffer.getMemBufferRef());
  if (!object) {
    llvm::consumeError(object.takeError());
    return false;
  }
  for (const auto &[symbol, size] : llvm::object::computeSymbolSizes(**object)) {
    auto name = symbol.getName();
    if (!name) {
      llvm::consumeError(name.takeError());
      return false;
    }
    if (*name == expected) { return size >= threshold; }
  }
  return false;
}

constexpr std::string_view bounded_darwin_pipeline = "sharc-exact-streamed-darwin-scalar-less-v1";

bool uses_scalar_pipeline(const llvm::Triple &target) {
  return target.isOSLinux() && target.getArch() == llvm::Triple::x86_64;
}

enum class IrPipeline : std::uint8_t { scalar, o1, o3 };

void optimize(llvm::Module &module, llvm::TargetMachine &machine, IrPipeline ir) {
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
  const auto level =
      ir == IrPipeline::o1 ? llvm::OptimizationLevel::O1 : llvm::OptimizationLevel::O3;
  auto pipeline = ir == IrPipeline::scalar
                      ? passes.buildO0DefaultPipeline(llvm::OptimizationLevel::O0)
                      : passes.buildPerModuleDefaultPipeline(level);
  if (ir == IrPipeline::scalar) {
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

std::unique_ptr<llvm::orc::TMOwningSimpleCompiler>
configure_bounded_darwin_compiler(llvm::orc::JITTargetMachineBuilder target) {
  target.setCodeGenOptLevel(llvm::CodeGenOptLevel::Less);
  auto machine = unwrap(target.createTargetMachine());
  machine->setGlobalISel(false);
  return std::make_unique<llvm::orc::TMOwningSimpleCompiler>(std::move(machine));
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
    if (self.use_scalar_pipeline_) {
      if (self.reuse_cached(cache, name, linux_o1_pipeline) ||
          self.reuse_cached(cache, name, linux_large_pipeline)) {
        return true;
      }
      if (self.linux_o1_units_.contains(std::string(name))) { return false; }
    }
    return self.reuse_cached(cache, name, optimized_pipeline) ||
           (self.darwin_aarch64_ && self.reuse_cached(cache, name, bounded_darwin_pipeline)) ||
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
    const auto unit = jit_->mangle(std::string(name) + ".unit");
    if (pipeline == linux_large_pipeline &&
        native_body_at_least(*object, unit, linux_o1_body_bytes)) {
      linux_o1_units_.emplace(name);
      return false;
    }
    if (pipeline == scalar_pipeline &&
        native_body_at_least(*object, unit, linux_large_body_bytes)) {
      linux_large_units_.emplace(name);
      return false;
    }
    if (auto error = jit_->addObjectFile(std::move(object))) {
      llvm::consumeError(std::move(error));
      return false;
    }
    return true;
  }

  void publish(std::string_view name,
               std::string_view pipeline,
               std::unique_ptr<llvm::MemoryBuffer> object) {
    compiled_objects.fetch_add(1, std::memory_order_relaxed);
    const auto &cache = detail::native_object_cache(detail::NativeObjectCore::sharc);
    if (cache.enabled()) { cache_batch_.add(key(name, pipeline), *object); }
    check(jit_->addObjectFile(std::move(object)));
    detail::release_compiler_heap();
  }

  auto publisher() {
    return [this](std::string_view name, std::unique_ptr<llvm::MemoryBuffer> object) {
      publish(name, bounded_darwin_pipeline, std::move(object));
    };
  }

  std::unique_ptr<llvm::Module> parse(llvm::MemoryBufferRef input, llvm::LLVMContext &context) {
    auto module = unwrap(llvm::parseBitcodeFile(input, context));
    module->setDataLayout(jit_->getDataLayout());
    module->setTargetTriple(jit_->getTargetTriple().str());
    return module;
  }

  std::unique_ptr<llvm::MemoryBuffer> compile_linux_large(llvm::Module &module,
                                                          IrPipeline pipeline) {
    auto target = target_;
    target.setCodeGenOptLevel(llvm::CodeGenOptLevel::Less);
    auto machine = unwrap(target.createTargetMachine());
    optimize(module, *machine, pipeline);
    llvm::orc::TMOwningSimpleCompiler compiler(std::move(machine));
    return unwrap(compiler(module));
  }

  void
  publish_linux_large(std::string_view name, llvm::Module &module, llvm::MemoryBufferRef input) {
    auto object = compile_linux_large(module, IrPipeline::scalar);
    if (native_body_at_least(
            *object, jit_->mangle(std::string(name) + ".unit"), linux_o1_body_bytes)) {
      // Native emission can rewrite the IR. The O1 pipeline uses the original module.
      llvm::LLVMContext context;
      auto original = parse(input, context);
      publish(name, linux_o1_pipeline, compile_linux_large(*original, IrPipeline::o1));
      return;
    }
    publish(name, linux_large_pipeline, std::move(object));
  }

  static void emit(void *owner, std::string_view name, std::span<const std::byte> bitcode) {
    auto &self = *static_cast<SharcObjects *>(owner);
    auto context = std::make_unique<llvm::LLVMContext>();
    const llvm::StringRef bytes(reinterpret_cast<const char *>(bitcode.data()), bitcode.size());
    const llvm::MemoryBufferRef input(bytes, name);
    auto module = self.parse(input, *context);
    const auto *entry = module->getFunction(name);
    if (entry == nullptr || entry->isDeclaration() || !entry->hasPrefixData()) {
      throw std::runtime_error("Missing native SHARC entry or prefix: " + std::string(name));
    }
    // Keep IR cleanup bounded for large Mach-O units. Optimized register
    // allocation keeps live SHARC state across instruction boundaries and
    // limits stack spills on the owner thread.
    constexpr auto bounded_bitcode_bytes = std::size_t{256} << 10U;
    constexpr std::size_t bounded_block_count = 1'024;
    const bool bounded = self.darwin_aarch64_ && (bitcode.size() >= bounded_bitcode_bytes ||
                                                  entry->size() >= bounded_block_count);
    if (bounded) {
      self.pending_.submit(
          name,
          [unit = llvm::orc::ThreadSafeModule(std::move(module), std::move(context)),
           target = self.target_]() mutable {
            return unit.withModuleDo([&](llvm::Module &ir) {
              auto machine = unwrap(target.createTargetMachine());
              optimize(ir, *machine, IrPipeline::scalar);
              auto compiler = configure_bounded_darwin_compiler(target);
              return unwrap((*compiler)(ir));
            });
          },
          self.publisher());
      return;
    }
    if (self.use_scalar_pipeline_ && (self.linux_o1_units_.erase(std::string(name)) != 0 ||
                                      bitcode.size() >= linux_o1_input_bytes)) {
      self.publish(name, linux_o1_pipeline, self.compile_linux_large(*module, IrPipeline::o1));
      return;
    }
    if (self.use_scalar_pipeline_ && self.linux_large_units_.erase(std::string(name)) != 0) {
      self.publish_linux_large(name, *module, input);
      return;
    }
    optimize(
        *module, *self.machine_, self.use_scalar_pipeline_ ? IrPipeline::scalar : IrPipeline::o3);
    auto &compile = self.jit_->getIRCompileLayer().getCompiler();
    auto object = unwrap(compile(*module));
    if (self.use_scalar_pipeline_ &&
        native_body_at_least(
            *object, self.jit_->mangle(std::string(name) + ".unit"), linux_large_body_bytes)) {
      llvm::LLVMContext original_context;
      auto original = self.parse(input, original_context);
      self.publish_linux_large(name, *original, input);
      return;
    }
    self.publish(
        name, self.use_scalar_pipeline_ ? scalar_pipeline : optimized_pipeline, std::move(object));
  }

  static sharc::NativeSymbols finish(void *owner, std::span<const std::string> exports) {
    auto &self = *static_cast<SharcObjects *>(owner);
    self.pending_.finish(self.publisher());
    self.cache_batch_.publish();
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
  const bool darwin_aarch64_{target_.getTargetTriple().isMacOSX() &&
                             target_.getTargetTriple().isAArch64()};
  std::unordered_set<std::string> linux_large_units_;
  std::unordered_set<std::string> linux_o1_units_;
  detail::NativeCompilation pending_;
  std::unique_ptr<llvm::TargetMachine> machine_{unwrap(target_.createTargetMachine())};
  // Dispatch dependent Mach-O objects off the SHARC owner's stack. The
  // single materialization worker queues further dependencies during linking.
  std::shared_ptr<llvm::orc::LLJIT> jit_{
      unwrap(llvm::orc::LLJITBuilder()
                 .setJITTargetMachineBuilder(target_)
                 .setNumCompileThreads(target_.getTargetTriple().isMacOSX() ? 1U : 0U)
                 .create())};
  detail::NativeObjectCache::Batch cache_batch_{
      detail::native_object_cache(detail::NativeObjectCore::sharc)};
};

}

sharc::NativeImage prepare_sharc(const sharc::CodeImage &code,
                                 const sharc::CompileOptions &options) {
  SharcObjects objects;
  auto native = sharc::Core::compile(code, options, objects.builder());
  detail::release_compiler_heap();
  return native;
}

std::uint64_t sharc_native_objects_built() noexcept {
  return compiled_objects.load(std::memory_order_relaxed);
}

}
