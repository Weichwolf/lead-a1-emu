// SPDX-License-Identifier: GPL-3.0-only
#pragma once

namespace llvm {
class Function;
}

namespace lead_a1::detail {

// Lower dense integer PHI groups to shared function-local register slots.
void compact_arm_registers(llvm::Function &function);

}
