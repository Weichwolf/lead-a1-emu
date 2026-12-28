// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/execution.hpp"

#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/board/sharc_worker.hpp"
#include "vi/dsp/memory/sharc_dma_arbiter.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <optional>
#include <sharc/core.hpp>
#include <stdexcept>
#include <utility>

namespace lead_a1 {
namespace {

constexpr std::uint32_t flag0_sample = 1U;
constexpr std::uint32_t flag1_high = 1U << 2;
constexpr std::uint32_t flag1_output = 1U << 3;

void sample_release(sharc::Core &core, bool released) {
  if (released == ((core.state().registers.flags & flag0_sample) != 0)) { return; }
  auto registers = core.registers();
  registers.flags = (registers.flags & ~flag0_sample) | (released ? flag0_sample : 0U);
  core.set_registers(registers);
}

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
  if (needs_effect_ || !cadence_ || !application_.has_serial_dma() ||
      spi_.state().interrupt_pending ||
      ((application_.instruction_pending() || application_.timed_instruction(pc)) &&
       !application_.waiting_read_at(pc) && !application_.local_dma_read(pc))) {
    return 0;
  }
  return startup_.owner_window_limit(core,
                                     {.transport = interval.transport, .cycles = interval.clocks});
}

bool SharcExecution::park(Work &work) {
  const auto &interval = work.interval;
  const auto &core = interval.core;
  const auto transport = interval.transport;
  const auto &dma = interval.dma;
  const auto period = core.fixed_point_branch_cycles();
  if (period == 0) { return false; }
  const auto available =
      std::numeric_limits<std::uint64_t>::max() - core.state().progress.base_cycles;
  PendingDma pending;
  auto deadline = interval.clocks;
  while (deadline > work.progress.elapsed && !application_.instruction_pending() &&
         !application_.dai_low_p2_pending() && !application_.sport_frame_pending(transport)) {
    // A branch issues before the event and can complete after its refill.
    // Preserve this phase across consecutive private DMA completions.
    const auto remaining = deadline - work.progress.elapsed;
    const auto elapsed = (1 + (remaining - 1) / period) * period;
    if (elapsed > std::numeric_limits<std::uint32_t>::max() - work.progress.elapsed ||
        wait_clocks_ > available || elapsed > available - wait_clocks_ ||
        !application_.can_age_with_quiet_serial(static_cast<std::uint32_t>(elapsed))) {
      break;
    }
    startup_.age_application_foreground(static_cast<std::uint32_t>(elapsed));
    wait_clocks_ += elapsed;
    work.progress.elapsed += elapsed;
    work.progress.parked = true;
    if (!dma || work.progress.elapsed >= dma->clocks) { break; }
    deadline = continue_dma(work, pending);
  }
  // DMA may wake the core inside a paired interval. Recheck interrupt
  // admission and keep the first outstanding DMA deadline exclusive.
  if (work.progress.parked && deadline > work.progress.elapsed &&
      application_.sport_frame_pending(transport)) {
    work.interval.clocks = static_cast<std::uint32_t>(deadline - work.progress.elapsed);
    const auto admitted = local_limit(work.interval);
    if (admitted != 0) {
      work.interval.clocks = admitted;
      work.admitted = work.progress.elapsed + admitted;
      work.progress.parked = false;
    }
  }
  return work.progress.parked;
}

void SharcExecution::retire_wait(sharc::Core &core) {
  if (wait_clocks_ == 0) { return; }
  const auto poll = cadence_ ? 0U : core.fixed_flag_poll_cycles();
  const auto period = poll != 0 ? poll : core.fixed_point_branch_cycles();
  if (period == 0) { throw std::logic_error("SHARC wait lost its native continuation"); }
  const auto elapsed = std::exchange(wait_clocks_, 0);
  const auto result = core.run_until_before_io(core.state().progress.base_cycles + elapsed,
                                               sharc::OwnerIoPolicy::local_callbacks);
  const auto prefix = elapsed % period;
  const auto instructions = ((elapsed / period) * (poll != 0 ? 2U : 1U)) + (prefix != 0 ? 1U : 0U);
  const auto full_turn =
      poll != 0 ? core.fixed_flag_poll_cycles() : core.fixed_point_branch_cycles();
  if (result.has_fault || result.progress.base_cycles != elapsed ||
      result.progress.instructions != instructions || (prefix == 0 && full_turn != period)) {
    throw std::logic_error("SHARC wait retirement differs from its certified branch interval");
  }
}

void SharcExecution::flush_wait(sharc::Core &core) {
  if (wait_clocks_ == 0) { return; }

  struct Wait {
    SharcExecution &owner;
    sharc::Core &core;
  } wait{.owner = *this, .core = core};

  worker().submit({.context = &wait, .execute = [](void *context) {
                     auto &job = *static_cast<Wait *>(context);
                     job.owner.retire_wait(job.core);
                   }});
  worker().complete();
}

bool SharcExecution::publish_spi(sharc::Core &core, bool parked) {
  boot_poll_entry_.reset();

  struct Interrupt {
    SharcExecution &owner;
    sharc::Core &core;
    bool parked;
    bool wake{};
  } interrupt{.owner = *this, .core = core, .parked = parked};

  worker().submit({.context = &interrupt, .execute = [](void *context) {
                     auto &input = *static_cast<Interrupt *>(context);
                     input.owner.retire_wait(input.core);
                     constexpr auto source = SharcStartup::spi_interrupt_source;
                     input.core.latch_interrupt(source);
                     input.wake = input.parked && input.core.wake_delayed_idle(source);
                   }});
  worker().complete();
  return interrupt.wake;
}

bool SharcExecution::start(Interval interval) {
  if (work_) { throw std::logic_error("SHARC owner has an unpublished interval"); }
  // The first shared deadline bounds the initial issue. The owner can
  // retain its IOP deadline through subsequent private RAM grants.
  const auto first = interval.clocks;
  if (interval.dma) { interval.clocks = interval.dma->clocks; }
  const auto admitted = local_limit(interval);
  interval.clocks = std::min(first, admitted);
  if (interval.clocks == 0) { return false; }
  if (interval.dma && (!application_.can_continue_dma() ||
                       (application_.instruction_pending() &&
                        !application_.local_dma_read(interval.core.state().registers.pc)))) {
    if (interval.dma->exchange != nullptr) { interval.dma->exchange->close(interval.transport); }
    interval.dma.reset();
  }
  // The first exchange can already have both lanes in SRAM-backed
  // transmit buffers. Publish before submission so the peer can consume
  // them even when the sender is still computing its preceding interval.
  if (interval.dma && interval.dma->exchange != nullptr && interval.dma->exchange->size() != 0) {
    auto &window = *interval.dma;
    if (window.link.starts_frame || (window.link.completion && !window.link.buffered)) {
      window.published = application_.following_words(!window.link.starts_frame);
      if (window.published) { window.exchange->send(interval.transport, *window.published, 0); }
    }
  }
  auto &owner = worker();
  auto &work = work_.emplace(Work{.owner = *this, .interval = interval, .admitted = admitted});
  try {
    owner.submit({.context = &work, .execute = execute});
  } catch (...) {
    work_.reset();
    throw;
  }
  return true;
}

SharcExecution::Retirement SharcExecution::finish() {
  if (!work_) { throw std::logic_error("SHARC owner has no interval to publish"); }
  try {
    worker().complete();
  } catch (...) {
    work_.reset();
    throw;
  }
  const auto elapsed = work_->progress;
  work_.reset();
  return elapsed;
}

std::optional<std::uint32_t> SharcExecution::flag_poll_clocks(const Effect &effect) const {
  if (cadence_ || needs_effect_ || !effect.inputs_published || spi_.state().interrupt_pending ||
      spi_.dma_word_request() || application_.has_serial_dma()) {
    return {};
  }
  if (boot_poll_entry_ != effect.core.state().registers.pc) { return {}; }
  const auto period = effect.core.fixed_flag_poll_cycles();
  if (period == 0 || !std::in_range<std::uint32_t>(effect.deadline_distance)) { return {}; }
  // A grant that admits the branch also retires its full refill. The test
  // itself retires in one clock, so its continuation can straddle a grant.
  const auto phase = ((wait_clocks_ % period) + (effect.deadline_distance % period)) % period;
  const auto refill = phase > 1 ? period - phase : 0;
  const auto elapsed = effect.deadline_distance + refill;
  const auto left =
      std::numeric_limits<std::uint64_t>::max() - effect.core.state().progress.base_cycles;
  if (wait_clocks_ > left || elapsed > left - wait_clocks_ ||
      !startup_.can_age_before_serial_poll(effect.core,
                                           {.transport = effect.transport, .cycles = elapsed})) {
    return {};
  }
  return static_cast<std::uint32_t>(elapsed);
}

bool SharcExecution::can_defer_flag_poll(const Effect &effect) const {
  return flag_poll_clocks(effect).has_value();
}

bool SharcExecution::defer_flag_poll(Effect &effect) {
  const auto elapsed = flag_poll_clocks(effect);
  if (!elapsed) { return false; }
  startup_.age_before_serial_poll(*elapsed);
  wait_clocks_ += *elapsed;
  const auto outputs = effect.core.flag_outputs();
  effect.ready = (outputs & (flag1_output | flag1_high)) == (flag1_output | flag1_high);
  effect.elapsed = *elapsed;
  effect.deferred_flag_poll = true;
  effect.runnable = true;
  return true;
}

void SharcExecution::publish_effect(Effect &effect) {
  if (defer_flag_poll(effect)) { return; }
  boot_poll_entry_.reset();
  const auto &core = effect.core;
  const bool setup = !cadence_ && !application_.has_serial_dma() && wait_clocks_ == 0;
  const auto period = setup ? core.fixed_flag_poll_cycles() : 0U;
  const auto pc = core.state().registers.pc;
  const auto before = core.state().progress;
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
  if (period == 0 || !effect.inputs_published || core.state().registers.pc != pc) { return; }
  const auto clocks = core.state().progress.base_cycles - before.base_cycles;
  const auto instructions = core.state().progress.instructions - before.instructions;
  if (clocks != 0 && clocks % period == 0 && instructions == 2 * (clocks / period) &&
      core.fixed_flag_poll_cycles() == period) {
    boot_poll_entry_ = pc;
  }
}

void SharcExecution::execute_effect(Effect &effect) {
  auto &core = effect.core;
  retire_wait(core);
  needs_effect_ = false;
  sample_release(core, effect.released);
  const auto outputs = core.flag_outputs();
  effect.ready = (outputs & (flag1_output | flag1_high)) == (flag1_output | flag1_high);
  const bool booting = !startup_.started();
  // The caller already bounds native execution at the boot DMA grant or
  // the next application transfer. An asserted SPI interrupt still needs
  // publication before the following issue.
  const auto cycles = spi_.state().interrupt_pending ? 1U : effect.deadline_distance;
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
  // Before the link opens, local loader accesses stay with
  // the DSP until the ARM or a transfer can observe a change. The caller
  // bounds this interval at the next external input, including SPI DMA.
  while (effect.elapsed < cycles && startup_.loader_active(core) &&
         !application_.has_serial_dma() && !spi_.state().interrupt_pending &&
         !spi_.dma_word_request() && core.flag_outputs() == outputs &&
         core.state().execution != sharc::ExecutionState::sleeping) {
    effect.elapsed +=
        startup_.advance(core, {.transport = effect.transport, .cycles = cycles - effect.elapsed});
  }
  if (effect.audio_clock && application_.has_serial_dma()) {
    if (!cadence_) { cadence_.emplace(*effect.audio_clock); }
    effect.elapsed = cadence_->advance(effect.elapsed);
  }
  if (booting) { spi_.acknowledge_interrupt(); }
  effect.runnable = core.state().execution != sharc::ExecutionState::sleeping ||
                    core.wake_delayed_idle(SharcStartup::spi_interrupt_source);
}

namespace {
void publish_transmit(SharcExecution::DmaWindow &window,
                      const SharcApplicationIo &application,
                      unsigned owner) {
  const auto &words = application.launched_words();
  if (!window.published) {
    window.exchange->send(owner, words, window.received);
    return;
  }
  if (*window.published != words) {
    throw std::logic_error("Published DMA word changed before launch");
  }
  window.published.reset();
}
}

bool SharcExecution::transfer_word(Work &work, SharcApplicationIo::LocalEvent &event) {
  if (!work.interval.dma) { throw std::logic_error("Missing SHARC transfer window"); }
  auto &window = *work.interval.dma;
  const auto offset = event.offset;
  using Kind = SharcApplicationIo::LocalEvent::Kind;
  const auto owner = work.interval.transport;
  auto *exchange = window.exchange;
  const auto *step = exchange != nullptr && window.received < exchange->size()
                         ? &exchange->step(window.received)
                         : nullptr;
  if (offset >= window.link.limit) {
    if (step == nullptr || offset != step->complete) { return false; }
    const auto words =
        exchange->receive({.receiver = owner, .index = window.received}, worker().peer_wait());
    if (!words) { return false; }
    event.kind = Kind::completion;
    event.buffered = {.peer = *words,
                      .host = owner == 1 ? std::optional{step->host} : std::nullopt};
    ++window.received;
    ++work.progress.exchanged;
    window.link = {.limit = window.received < exchange->size()
                                ? exchange->step(window.received).complete
                                : exchange->limit(),
                   .following_transmit = step->next_launch,
                   .stereo_completion = window.link.stereo_completion,
                   .stereo_start = window.link.stereo_start};
  }
  application_.process_local_dma(event, owner);
  // Only outstanding stereo publications can bound a later word in this exchange.
  if (event.stereo_start) { window.link.stereo_start.reset(); }
  if (event.stereo) { window.link.stereo_completion.reset(); }
  if (step == nullptr) { return true; }
  if (event.kind == Kind::transmit && offset == step->launch) {
    publish_transmit(window, application_, owner);
  } else if (offset > step->launch && offset < step->complete && !window.published &&
             window.received + 1 < exchange->size()) {
    // DMA can fill the next slot while this one is still in flight.
    // The peer consumes the immutable pair at its own receive deadline.
    window.published = application_.following_words();
    if (window.published) { exchange->send(owner, *window.published, window.received + 1); }
  }
  return true;
}

std::uint32_t SharcExecution::buffered_limit(const DmaWindow &window,
                                             std::uint32_t launch,
                                             std::uint32_t next_dma) {
  const auto &link = window.link;
  if (!window.published || window.exchange == nullptr ||
      window.received >= window.exchange->size() ||
      window.exchange->step(window.received).launch != launch || next_dma <= launch) {
    return launch;
  }
  // Starting a buffered word consumes no SRAM. A newly selected refill
  // can first access its word after the arbiter's launch delay.
  const auto refill = launch + std::min(next_dma - launch, SharcDmaTransfer::launch_delay);
  const auto stereo =
      std::min(link.stereo_start.value_or(refill), link.stereo_completion.value_or(refill));
  return std::max(launch, std::min({refill, stereo, link.limit, link.completion.value_or(refill)}));
}

std::uint32_t SharcExecution::native_limit(const Work &work, const PendingDma &pending) const {
  if (!pending || pending->kind != SharcApplicationIo::LocalEvent::Kind::transmit ||
      pending->stereo || pending->stereo_start) {
    return 0;
  }
  if (!work.interval.dma || !work.interval.dma->published || !cadence_) { return 0; }
  const auto &window = *work.interval.dma;
  const auto limit =
      buffered_limit(window, pending->offset, application_.next_local_dma(window.link.limit));
  if (limit == pending->offset) { return 0; }
  auto serial = window.cadence;
  const auto timestamp = window.cursor + serial.advance(limit);
  const auto through = 1 + cadence_->cycles_fitting(timestamp - window.start);
  const auto end = std::min({through, work.admitted, std::uint64_t{window.clocks}});
  return end > work.progress.elapsed ? static_cast<std::uint32_t>(end - work.progress.elapsed) : 0;
}

std::uint32_t SharcExecution::dma_deadline(const DmaWindow &window, std::uint32_t offset) const {
  auto serial = window.cadence;
  const auto timestamp = window.cursor + serial.advance(offset);
  if (timestamp < window.start) { throw std::logic_error("Late private DMA publication"); }
  if (!cadence_) { throw std::logic_error("Missing SHARC DMA cadence"); }
  const auto through = 1 + cadence_->cycles_fitting(timestamp - window.start);
  return static_cast<std::uint32_t>(std::min(through, std::uint64_t{window.clocks}));
}

bool SharcExecution::new_dma_irq(unsigned transport, SharcStartup::InterruptSample latched) const {
  // Admission has already latched these masked levels. A new request
  // needs an interrupt check before the next packet can issue.
  return spi_.state().interrupt_pending || (!latched.dai && application_.dai_low_p2_pending()) ||
         (!latched.sport && application_.sport_frame_pending(transport));
}

std::uint32_t SharcExecution::deliver_native_dma(void *opaque,
                                                 SharcStartup::LocalDmaBoundary boundary) {
  auto &context = *static_cast<NativeDmaContext *>(opaque);
  auto &work = context.work;
  auto &owner = work.owner;
  if (!work.interval.dma) { throw std::logic_error("Missing native SHARC DMA interval"); }
  auto &window = *work.interval.dma;
  const auto elapsed = work.progress.elapsed + boundary.settled;
  const auto transport = work.interval.transport;
  if (work.progress.elapsed + boundary.deadline != context.deadline || !context.pending ||
      context.pending->offset > window.link.limit ||
      owner.new_dma_irq(transport, context.latched)) {
    return 0;
  }

  // A refill can retire beyond several clocks. Retain the original
  // deadline of every word and recheck SRAM, interrupts and peer input
  // after each one before issuing the next native packet.
  for (;;) {
    const auto grant = owner.application_.local_grant();
    if (!grant || (grant->word && !owner.startup_.local_dma_preserves_code(grant->word->access,
                                                                           grant->word->kind))) {
      return 0;
    }
    if (!owner.deliver_word(work, context.pending)) { return 0; }
    if (!owner.application_.can_continue_dma() || owner.new_dma_irq(transport, context.latched)) {
      context.deadline = elapsed;
      return 0;
    }
    const auto next = owner.application_.next_local_event(window.link);
    const auto through = owner.dma_deadline(window, next.offset);
    context.deadline = through;
    if (through < window.clocks) { context.pending = next; }
    const auto limit = std::min(std::uint64_t{through}, work.admitted);
    if (limit > elapsed) { return static_cast<std::uint32_t>(limit - work.progress.elapsed); }
    if (elapsed >= window.clocks || elapsed >= work.admitted || !context.pending ||
        next.offset >= window.link.limit) {
      return 0;
    }
  }
}

bool SharcExecution::deliver_word(Work &work, PendingDma &pending) {
  // A closed or absent peer leaves the word pending for ordinary issue.
  if (!pending) { throw std::logic_error("Missing pending SHARC DMA word"); }
  auto &event = *pending;
  if (!transfer_word(work, event)) { return false; }
  using Kind = SharcApplicationIo::LocalEvent::Kind;
  work.progress.transmits += static_cast<unsigned>(event.kind == Kind::transmit);
  work.progress.completions += static_cast<unsigned>(event.kind == Kind::completion);
  pending.reset();
  ++work.progress.dma_events;
  if (spi_.state().interrupt_pending) { application_.mark_dma_interrupt(); }
  return true;
}

std::uint32_t SharcExecution::continue_dma(Work &work, PendingDma &pending) {
  if (!work.interval.dma || !cadence_) { throw std::logic_error("Missing SHARC DMA interval"); }
  auto &window = *work.interval.dma;
  const auto elapsed = work.progress.elapsed;
  while (elapsed < window.clocks && application_.can_continue_dma()) {
    // Both callers resume at or beyond the returned deadline. Only the
    // schedule survives native SRAM execution. Read the actual words here,
    // after the core commits its packet, including on an exact tie.
    if (!pending) {
      auto event = application_.next_local_event(window.link);
      const auto through = dma_deadline(window, event.offset);
      if (through >= window.clocks) { return window.clocks; }
      pending = event;
      if (elapsed < through) { return through; }
    }
    if (!deliver_word(work, pending) || spi_.state().interrupt_pending) { break; }
  }
  return 0;
}

void SharcExecution::execute(void *context) {
  auto &work = *static_cast<Work *>(context);
  const auto &dma = work.interval.dma;
  auto *exchange = dma ? dma->exchange : nullptr;
  try {
    if (work.interval.release) {
      // Finish the parked prefix with the old input. The new input
      // is visible from this issue, including a new certified wait.
      work.owner.retire_wait(work.interval.core);
      sample_release(work.interval.core, *work.interval.release);
    }
    // A certified wait still owns its DMA stream. Both peers must be able
    // to publish and receive words while their branch retirement is deferred.
    if (!work.owner.park(work)) { execute_interval(work); }
  } catch (...) {
    if (exchange != nullptr) { exchange->close(work.interval.transport); }
    throw;
  }
  if (exchange != nullptr) { exchange->close(work.interval.transport); }
}

SharcStartup::ApplicationProgress SharcExecution::run_interval_packet(NativeDmaContext context,
                                                                      SharcStartup::Window grant) {
  auto &work = context.work;
  const auto &pending = context.pending;
  const auto available = work.admitted - std::min(work.admitted, work.progress.elapsed);
  const SharcStartup::LocalDmaFence fence{.context = &context,
                                          .limit = static_cast<std::uint32_t>(available),
                                          .deliver = deliver_native_dma};
  if (pending && work.interval.dma && grant.native_limit == 0 && !grant.control_pending) {
    if (!grant.resume_requests) {
      grant.resume_requests =
          work.owner.startup_.native_resume_requests(work.interval.core, work.interval.transport);
    }
    if (grant.resume_requests) {
      context.latched = *grant.resume_requests;
      grant.local_dma = &fence;
    }
  }
  return work.owner.startup_.execute_private_interval(work.interval.core, grant);
}

std::optional<SharcStartup::InterruptSample>
SharcExecution::native_resume_requests(const Work &work, bool preserves_dma_schedule) const {
  // DMA can assert a request here. A device access requires new admission
  // even if the core returns to the same PC.
  if (!preserves_dma_schedule || work.progress.elapsed >= work.admitted) { return std::nullopt; }
  return startup_.native_resume_requests(work.interval.core, work.interval.transport);
}

void SharcExecution::execute_interval(Work &work) {
  auto &owner = work.owner;
  auto &interval = work.interval;
  auto &core = interval.core;
  owner.retire_wait(core);
  auto &elapsed = work.progress.elapsed;
  const auto flags = core.flag_outputs();
  PendingDma pending;
  bool control_pending{};
  std::optional<SharcStartup::InterruptSample> resume_requests;
  std::uint32_t extended{};
  auto deadline = elapsed + interval.clocks;
  while (interval.clocks != 0) {
    if (!resume_requests && owner.application_.waiting_read_at(core.state().registers.pc) &&
        !owner.application_.local_dma_read(core.state().registers.pc)) {
      owner.startup_.age_application_foreground(interval.clocks);
      elapsed += interval.clocks;
      return;
    }
    const auto progress =
        run_interval_packet({.work = work, .pending = pending, .deadline = deadline},
                            {.transport = interval.transport,
                             .cycles = interval.clocks,
                             .control_pending = control_pending,
                             .resume_requests = resume_requests,
                             .native_limit = extended});
    control_pending = progress.control_pending;
    // Progress by the other DSP cannot clear this owner boundary.
    owner.needs_effect_ = progress.needs_effect;
    if (progress.clocks == 0) { return; }
    if (!progress.preserves_dma_schedule) { pending.reset(); }
    elapsed += progress.clocks;
    if (owner.needs_effect_ || core.flag_outputs() != flags) { return; }
    if (elapsed >= deadline) {
      if (!interval.dma || elapsed >= interval.dma->clocks) { return; }
      deadline = owner.continue_dma(work, pending);
      if (elapsed >= deadline) { return; }
    }
    const auto remaining = static_cast<std::uint32_t>(deadline - elapsed);
    resume_requests = owner.native_resume_requests(work, progress.preserves_dma_schedule);
    extended = 0;
    if (resume_requests) {
      extended = owner.native_limit(work, pending);
      interval.clocks = std::min(remaining, static_cast<std::uint32_t>(work.admitted - elapsed));
      continue;
    }
    interval.clocks =
        interval.dma ? static_cast<std::uint32_t>(interval.dma->clocks - elapsed) : remaining;
    const auto admitted = owner.local_limit(interval);
    work.admitted = elapsed + admitted;
    interval.clocks = std::min(remaining, admitted);
  }
}

}
