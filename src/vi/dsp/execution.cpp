// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/execution.hpp"

#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/board/sharc_worker.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"

#include <cstdint>
#include <exception>
#include <sharc/core.hpp>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t flag0_sample = 1U;
constexpr std::uint32_t flag1_high = 1U << 2;
constexpr std::uint32_t flag1_output = 1U << 3;

}

SharcExecution::SharcExecution() {
  memory_.map_2148x_5mbit_ram();
  memory_.map_io({.first_word = sharc_sysctl_word, .words = 1}, control_);
}

void SharcExecution::trace_boot_dma(SharcMemoryBus::CompletionTrace trace) {
  ram_bus_.trace_completions(trace);
}

void SharcExecution::start_serial_dma(SharcMemoryBus::CompletionTrace trace) {
  application_.start_serial_dma(control_, spi_, ram_bus_.state(), trace);
}

bool SharcExecution::transfer_boot_word() {
  constexpr auto master = SharcMemoryMaster::io0;
  const auto request = spi_.dma_word_request();
  if (!request) { throw std::logic_error("SHARC boot DMA has no word request"); }
  ram_bus_.request(master, *request);
  ram_bus_.advance();
  if (!ram_bus_.grant(master)) { ram_bus_.advance(); }
  spi_.service_dma_word(ram_bus_);
  return spi_.dma_word_request().has_value();
}

void SharcExecution::bind() {
  if (!worker_) { worker_.emplace(); }
}

SharcWorker &SharcExecution::worker() {
  if (!worker_) { throw std::logic_error("SHARC execution requires a bound owner"); }
  return *worker_;
}

std::uint32_t SharcExecution::local_limit(const Interval &interval) const {
  const auto &core = interval.core;
  const auto pc = core.state().registers.pc;
  if (!cadence_ || !application_.has_serial_dma() || spi_.state().interrupt_pending ||
      ((application_.instruction_pending() || application_.timed_instruction(pc)) &&
       !application_.waiting_read_at(pc))) {
    return 0;
  }
  return startup_.application_window_limit(
      core, {.transport = interval.transport, .cycles = interval.clocks});
}

bool SharcExecution::start(Interval interval) {
  if (work_) { throw std::logic_error("SHARC owner has an unpublished interval"); }
  interval.clocks = local_limit(interval);
  if (interval.clocks == 0) { return false; }
  auto &owner = worker();
  auto &work = work_.emplace(Work{.owner = *this, .interval = interval});
  try {
    owner.submit({.context = &work, .execute = execute});
  } catch (...) {
    work_.reset();
    throw;
  }
  return true;
}

std::uint64_t SharcExecution::finish() {
  if (!work_) { throw std::logic_error("SHARC owner has no interval to publish"); }
  try {
    worker().complete();
  } catch (...) {
    work_.reset();
    throw;
  }
  const auto elapsed = work_->elapsed;
  work_.reset();
  return elapsed;
}

void SharcExecution::publish_effect(Effect &effect) {
  auto &owner = worker();

  struct Publication {
    SharcExecution &owner;
    Effect &effect;
  } publication{.owner = *this, .effect = effect};

  owner.submit({.context = &publication, .execute = [](void *context) {
                  auto &work = *static_cast<Publication *>(context);
                  work.owner.execute_effect(work.effect);
                }});
  owner.complete();
}

void SharcExecution::execute_effect(Effect &effect) {
  auto &core = effect.core;
  if (effect.released != ((core.state().registers.flags & flag0_sample) != 0)) {
    auto registers = core.registers();
    registers.flags = (registers.flags & ~flag0_sample) | (effect.released ? flag0_sample : 0U);
    core.set_registers(registers);
  }
  const auto outputs = core.flag_outputs();
  effect.ready = (outputs & (flag1_output | flag1_high)) == (flag1_output | flag1_high);
  const bool booting = !startup_.started();
  auto cycles = effect.deadline_distance;
  if (cycles > 1) {
    try {
      if (spi_.state().interrupt_pending || spi_.dma_word_request()) { cycles = 1; }
    } catch (const std::exception &) { cycles = 1; }
  }
  auto delivery = SharcStartup::ReadDelivery::deferred;
  if (cadence_ && effect.inputs_published && !spi_.state().interrupt_pending) {
    delivery = startup_.advance_held_read(core, effect.transport);
  }
  if (delivery == SharcStartup::ReadDelivery::waiting) {
    effect.elapsed = 1;
  } else {
    effect.elapsed = startup_.advance(
        core,
        {.transport = effect.transport,
         .cycles = cycles,
         .delivered_read_response = delivery == SharcStartup::ReadDelivery::ready});
  }
  if (effect.audio_clock && application_.has_serial_dma()) {
    if (!cadence_) { cadence_.emplace(*effect.audio_clock); }
    effect.elapsed = cadence_->advance(effect.elapsed);
  }
  if (booting) { spi_.acknowledge_interrupt(); }
  effect.runnable = core.state().execution != sharc::ExecutionState::sleeping ||
                    core.wake_delayed_idle(SharcStartup::spi_interrupt_source);
}

void SharcExecution::execute(void *context) {
  auto &work = *static_cast<Work *>(context);
  auto &owner = work.owner;
  auto &interval = work.interval;
  auto &core = interval.core;
  const auto flags = core.flag_outputs();
  const auto deadline = interval.clocks;
  while (interval.clocks != 0) {
    if (owner.application_.waiting_read_at(core.state().registers.pc)) {
      owner.startup_.age_application_foreground(interval.clocks);
      work.elapsed += interval.clocks;
      return;
    }
    const auto progress = owner.startup_.run_native_until(
        core, {.transport = interval.transport, .cycles = interval.clocks});
    if (progress.clocks == 0) { return; }
    owner.startup_.age_application_foreground(progress.clocks);
    work.elapsed += progress.clocks;
    if (work.elapsed >= deadline || core.flag_outputs() != flags) { return; }
    // A prepared image can end inside the same private SRAM interval.
    // Recheck local interrupt and I/O admission before entering its successor.
    interval.clocks = static_cast<std::uint32_t>(deadline - work.elapsed);
    interval.clocks = owner.local_limit(interval);
  }
}

}
