// SPDX-License-Identifier: GPL-3.0-only
#include "host/arm_register_slots.hpp"

#include <iterator>
#include <llvm/ADT/DenseMap.h>
#include <llvm/ADT/MapVector.h>
#include <llvm/ADT/STLExtras.h>
#include <llvm/IR/BasicBlock.h>
#include <llvm/IR/CFG.h>
#include <llvm/IR/Function.h>
#include <llvm/IR/IRBuilder.h>
#include <llvm/IR/Instructions.h>
#include <llvm/Support/Casting.h>
#include <vector>

namespace lead_a1::detail {
namespace {

using Values = llvm::DenseMap<llvm::BasicBlock *, llvm::Value *>;
using Field = std::vector<llvm::PHINode *>;

struct Slot {
  Values incoming;
  // Bounded path proofs can stop at the recursion limit. Visit stores in
  // IR order so their decisions do not depend on the allocator's addresses.
  llvm::MapVector<llvm::BasicBlock *, llvm::Value *> outgoing;

  // A single store before a branch must satisfy every successor using
  // this field. Keep the original SSA form if two edges disagree.
  bool collect(const Field &field) {
    auto *type = field.front()->getType();
    if (!type->isIntegerTy()) { return false; }
    for (auto *phi : field) {
      if (phi->getType() != type) { return false; }
      incoming[phi->getParent()] = phi;
      for (unsigned index = 0; index < phi->getNumIncomingValues(); ++index) {
        auto *source = phi->getIncomingBlock(index);
        auto *value = phi->getIncomingValue(index);
        const auto [position, added] = outgoing.try_emplace(source, value);
        if (!added && position->second != value) { return false; }
      }
    }
    return true;
  }

  // Seed the slot once before dispatch when a case forwards an entry
  // value. Every path to a converted PHI still supplies its own input.
  void seed(llvm::BasicBlock &entry) {
    auto *dispatch = llvm::dyn_cast<llvm::SwitchInst>(entry.getTerminator());
    if (dispatch == nullptr || dispatch->getNumCases() == 0 || outgoing.contains(&entry)) {
      return;
    }
    auto *value = outgoing.lookup(dispatch->getSuccessor(1));
    const auto *instruction = llvm::dyn_cast_or_null<llvm::Instruction>(value);
    if (instruction != nullptr && instruction->getParent() == &entry) { outgoing[&entry] = value; }
  }

  // A value is reusable only when every path carries the same SSA value.
  // Cache an unknown result before descending to break cycles conservatively.
  llvm::Value *reaching(llvm::BasicBlock *block, unsigned depth = 0) {
    if (auto pos = incoming.find(block); pos != incoming.end()) { return pos->second; }
    constexpr unsigned max_depth = 128;
    if (depth >= max_depth) { return nullptr; }
    incoming[block] = nullptr;
    llvm::Value *result = nullptr;
    for (auto *pred : llvm::predecessors(block)) {
      auto *value = outgoing.lookup(pred);
      if (value == nullptr) { value = reaching(pred, depth + 1); }
      if (value == nullptr || (result != nullptr && result != value)) { return nullptr; }
      result = value;
    }
    incoming[block] = result;
    return result;
  }

  void lower(llvm::BasicBlock &entry, const Field &field) {
    seed(entry);
    auto *type = field.front()->getType();
    auto *slot = llvm::IRBuilder<>(&entry.front()).CreateAlloca(type);
    for (auto [source, value] : outgoing) {
      if (reaching(source) != value) {
        llvm::IRBuilder<>(source->getTerminator()).CreateStore(value, slot);
      }
    }
    // Place reloads at the use when possible, keeping fault-only state
    // out of the hot path. PHI operands need the original dominating load.
    std::vector<llvm::LoadInst *> reloads;
    for (auto *phi : field) {
      Values loads;
      for (auto &use : llvm::make_early_inc_range(phi->uses())) {
        auto *user = llvm::cast<llvm::Instruction>(use.getUser());
        auto *block = user->getParent();
        if (llvm::isa<llvm::PHINode>(user) || reaching(block) != phi) { block = phi->getParent(); }
        auto *&load = loads[block];
        if (load == nullptr) {
          auto *read = llvm::IRBuilder<>(&*block->getFirstInsertionPt()).CreateLoad(type, slot);
          reloads.push_back(read);
          load = read;
        }
        use.set(load);
      }
    }
    for (auto *phi : field) { phi->eraseFromParent(); }
    for (auto *load : reloads) {
      if (load->use_empty()) { load->eraseFromParent(); }
    }
  }
};

}

void compact_arm_registers(llvm::Function &function) {
  constexpr unsigned register_count = 16;
  std::vector<Field> fields;
  for (auto &block : function) {
    if (!llvm::isa<llvm::BranchInst, llvm::SwitchInst, llvm::ReturnInst, llvm::UnreachableInst>(
            block.getTerminator())) {
      return;
    }
    if (std::ranges::distance(block.phis()) < register_count) { continue; }
    unsigned index = 0;
    for (auto &phi : block.phis()) {
      if (index == fields.size()) { fields.emplace_back(); }
      fields[index++].push_back(&phi);
    }
  }
  for (const auto &field : fields) {
    Slot slot;
    if (slot.collect(field)) { slot.lower(function.getEntryBlock(), field); }
  }
}

}
