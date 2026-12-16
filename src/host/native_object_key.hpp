// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <llvm/ADT/StringRef.h>
#include <llvm/Config/llvm-config.h>
#include <llvm/ExecutionEngine/Orc/JITTargetMachineBuilder.h>
#include <llvm/Support/SHA256.h>
#include <string_view>

namespace lead_a1::detail {

struct NativeCompiler {
  std::string_view core;
  std::string_view pipeline;
};

inline auto native_object_key(NativeCompiler compiler,
                              const llvm::orc::JITTargetMachineBuilder &target,
                              std::string_view unit) {
  llvm::SHA256 hash;
  const auto field = [&hash](llvm::StringRef value) {
    hash.update(value);
    hash.update(llvm::StringRef("\0", 1));
  };
  field("lead-a1-native-object-v2");
  field(LLVM_VERSION_STRING);
  field(compiler.core);
  field(compiler.pipeline);
  field(target.getTargetTriple().getTriple());
  field(target.getCPU());
  field(target.getFeatures().getString());
  field(unit);
  return hash.final();
}

}
