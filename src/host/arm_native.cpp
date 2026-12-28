// SPDX-License-Identifier: GPL-3.0-only
#include "host/arm_native.hpp"

#include "host/arm_register_slots.hpp"
#include "host/compiler_heap.hpp"
#include "host/native_compilation.hpp"
#include "host/native_object_cache.hpp"
#include "host/native_object_key.hpp"

#include <armv5/core.hpp>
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
#include <llvm/IR/DebugInfo.h>
#include <llvm/IR/Function.h>
#include <llvm/IR/Instructions.h>
#include <llvm/IR/LLVMContext.h>
#include <llvm/IR/Module.h>
#include <llvm/IR/PassManager.h>
#include <llvm/Passes/PassBuilder.h>
#include <llvm/Support/Casting.h>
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

namespace lead_a1 {
namespace {

void check(llvm::Error error) {
  if (error) { throw std::runtime_error(llvm::toString(std::move(error))); }
}

template <class T> T unwrap(llvm::Expected<T> result) {
  if (!result) { check(result.takeError()); }
  return std::move(*result);
}

llvm::orc::JITTargetMachineBuilder configure_target() {
  static const bool native_ready =
      !llvm::InitializeNativeTarget() && !llvm::InitializeNativeTargetAsmPrinter();
  if (!native_ready) { throw std::runtime_error("LLVM native target initialization failed"); }
  auto target = unwrap(llvm::orc::JITTargetMachineBuilder::detectHost());
  target.setCodeGenOptLevel(llvm::CodeGenOptLevel::None);
  return target;
}

std::unique_ptr<llvm::TargetMachine>
configure_optimized_machine(llvm::orc::JITTargetMachineBuilder target) {
  target.setCodeGenOptLevel(llvm::CodeGenOptLevel::Less);
  return unwrap(target.createTargetMachine());
}

// A dense unit with an indirect call on most instruction paths pays the
// allocation cost at preparation but still has to spill at the call sites.
// Count calls in the incoming IR. No dependency on core symbol spelling.
bool optimize_registers(const llvm::Function &entry) {
  constexpr std::size_t blocks_per_call = 6;
  const auto limit = entry.size() / blocks_per_call;
  std::size_t calls{};
  for (const auto &block : entry) {
    for (const auto &op : block) {
      const auto *call = llvm::dyn_cast<llvm::CallInst>(&op);
      if (call != nullptr && call->isIndirectCall() && ++calls > limit) { return false; }
    }
  }
  return true;
}

void simplify_registers(llvm::Module &module, llvm::TargetMachine &machine) {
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
  // Keep the slots local. Full scalar replacement would reconstruct
  // the joins just removed by compact_arm_registers.
  llvm::ModulePassManager pipeline;
  check(passes.parsePassPipeline(
      pipeline, "function(simplifycfg,early-cse,instcombine<max-iterations=6>,simplifycfg,adce)"));
  pipeline.run(module, modules);
}

std::unique_ptr<llvm::MemoryBuffer> compile_dense_arm(llvm::Module &module,
                                                      llvm::Function &entry,
                                                      llvm::orc::JITTargetMachineBuilder target) {
  const bool optimize = optimize_registers(entry);
  detail::compact_arm_registers(entry);
  if (optimize) { target.setCodeGenOptLevel(llvm::CodeGenOptLevel::Less); }
  auto machine = unwrap(target.createTargetMachine());
  // LLVM 19 enables GlobalISel for AArch64 at O0. Its register-bank pass
  // repeatedly walks nested PHIs in the original ARM interrupt units.
  machine->setGlobalISel(false);
  if (optimize) { simplify_registers(module, *machine); }
  llvm::orc::TMOwningSimpleCompiler compiler(std::move(machine));
  return unwrap(compiler(module));
}

std::atomic<std::uint64_t> compiled_objects{};

class ArmObjects {
public:
  armv5::NativeBuilder builder() noexcept {
    return {.owner = this, .emit = emit, .finish = finish, .reuse = reuse};
  }

private:
  void publish(std::string_view name, std::unique_ptr<llvm::MemoryBuffer> object) {
    compiled_objects.fetch_add(1, std::memory_order_relaxed);
    const auto &cache = detail::native_object_cache(detail::NativeObjectCore::armv5);
    if (cache.enabled()) { cache_batch_.add(key(name), *object); }
    check(jit_->addObjectFile(std::move(object)));
    detail::release_compiler_heap();
    record(name, unwrap(jit_->lookup(llvm::StringRef(name))));
  }

  auto publisher() {
    return [this](std::string_view name, std::unique_ptr<llvm::MemoryBuffer> object) {
      publish(name, std::move(object));
    };
  }

  static void emit(void *owner, std::string_view name, std::span<const std::byte> bitcode) {
    static_cast<ArmObjects *>(owner)->compile(name, bitcode);
  }

  static bool reuse(void *owner, std::string_view name) {
    auto &self = *static_cast<ArmObjects *>(owner);
    const auto &cache = detail::native_object_cache(detail::NativeObjectCore::armv5);
    if (!cache.enabled()) { return false; }
    auto object = cache.load(self.key(name));
    if (!object) { return false; }
    const auto transaction = self.jit_->getMainJITDylib().createResourceTracker();
    if (auto error = self.jit_->addObjectFile(transaction, std::move(object))) {
      llvm::consumeError(std::move(error));
      check(transaction->remove());
      return false;
    }
    auto address = self.jit_->lookup(llvm::StringRef(name));
    if (!address) {
      llvm::consumeError(address.takeError());
      check(transaction->remove());
      return false;
    }
    self.record(name, *address);
    return true;
  }

  void record(std::string_view name, llvm::orc::ExecutorAddr address) {
    symbols_.push_back(
        {.name = std::string(name), .address = static_cast<std::uintptr_t>(address.getValue())});
  }

  [[nodiscard]] detail::NativeObjectCache::Key key(std::string_view name,
                                                   std::string_view pipeline) {
    return detail::native_object_key(
        {.core = armv5::Core::compiler_identity(), .pipeline = pipeline}, target_, name);
  }

  [[nodiscard]] detail::NativeObjectCache::Key key(std::string_view name) {
    return key(name,
               darwin_aarch64_ ? "arm-exact-register-slots-darwin-v4"
                               : "arm-exact-bounded-less-1mib-v1");
  }

  void compile(std::string_view name, std::span<const std::byte> bitcode) {
    auto context = std::make_unique<llvm::LLVMContext>();
    const llvm::StringRef bytes(reinterpret_cast<const char *>(bitcode.data()), bitcode.size());
    auto module = unwrap(llvm::parseBitcodeFile(llvm::MemoryBufferRef(bytes, "armv5"), *context));
    module->setDataLayout(jit_->getDataLayout());
    module->setTargetTriple(jit_->getTargetTriple().str());
    // Exact mode reports guest faults in the core. No native fault map is needed.
    llvm::StripDebugInfo(*module);
    auto *entry = module->getFunction(name);
    if (entry == nullptr || entry->isDeclaration() || !entry->hasPrefixData()) {
      throw std::runtime_error("Missing native ARM entry or prefix: " + std::string(name));
    }
    constexpr std::size_t maximum_optimized_bitcode = std::size_t{1} << 20U;
    constexpr std::size_t large_block_count = 1'024;
    // On Darwin, dense control flow can dominate allocation even in small bitcode units.
    if (darwin_aarch64_ &&
        (bitcode.size() > maximum_optimized_bitcode || entry->size() >= large_block_count)) {
      pending_.submit(
          name,
          [unit = llvm::orc::ThreadSafeModule(std::move(module), std::move(context)),
           entry,
           target = target_]() mutable {
            return unit.withModuleDo(
                [&](llvm::Module &ir) { return compile_dense_arm(ir, *entry, target); });
          },
          publisher());
      return;
    }
    publish(name,
            bitcode.size() <= maximum_optimized_bitcode
                ? unwrap(optimizing_compiler_(*module))
                : unwrap(jit_->getIRCompileLayer().getCompiler()(*module)));
  }

  static armv5::NativeSymbols finish(void *owner, std::span<const std::string> /*exports*/) {
    auto &self = *static_cast<ArmObjects *>(owner);
    self.pending_.finish(self.publisher());
    self.cache_batch_.publish();
    detail::release_compiler_heap();
    return {.symbols = self.symbols_, .lifetime = std::move(self.jit_), .report = {}};
  }

  llvm::orc::JITTargetMachineBuilder target_{configure_target()};
  std::shared_ptr<llvm::orc::LLJIT> jit_{
      unwrap(llvm::orc::LLJITBuilder().setJITTargetMachineBuilder(target_).create())};
  llvm::orc::TMOwningSimpleCompiler optimizing_compiler_{configure_optimized_machine(target_)};
  const bool darwin_aarch64_{target_.getTargetTriple().isMacOSX() &&
                             target_.getTargetTriple().isAArch64()};
  detail::NativeCompilation pending_;
  detail::NativeObjectCache::Batch cache_batch_{
      detail::native_object_cache(detail::NativeObjectCore::armv5)};
  std::vector<armv5::NativeSymbols::Symbol> symbols_;
};

}

armv5::NativeImage prepare_arm(const armv5::CodeImage &image,
                               const armv5::CompileOptions &options) {
  ArmObjects objects;
  return armv5::Core::compile(image, options, objects.builder());
}

std::uint64_t arm_native_objects_built() noexcept {
  return compiled_objects.load(std::memory_order_relaxed);
}

}
