// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/sharc_playback.hpp"

#include "vi/board/board_trace.hpp"
#include "vi/board/mcu_startup_io.hpp"
#include "vi/dsp/board/sharc_stream_link.hpp"
#include "vi/dsp/board/sharc_wait.hpp"
#include "vi/dsp/memory/sharc_dma_arbiter.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <armv5/memory.hpp>
#include <array>
#include <cstdint>
#include <exception>
#include <ios>
#include <optional>
#include <sstream>
#include <stdexcept>

namespace lead_a1 {
namespace {
constexpr unsigned flag1_output_high = (1U << 2) | (1U << 3);

template <typename T> T &required(std::optional<T> &value) {
  if (!value) { throw std::logic_error("Playback before DSP clocks and transports settled"); }
  return *value;
}

// A dependent owner can wake first. Report the originating exception after
// collecting both jobs, even in that case.
class PeerStopped final : public std::runtime_error {
public:
  PeerStopped() : std::runtime_error("Playback lost its peer") {}
};
}

SharcPlayback::Clock SharcPlayback::Raster::at(Clock index) const {
  auto phase = cadence;
  return epoch + phase.advance(index);
}

SharcPlayback::Clock SharcPlayback::Raster::past(Clock tick) const {
  return tick < epoch ? 0 : 1 + cadence.cycles_fitting(tick - epoch);
}

SharcPlayback::Lane::Lane(SharcPlayback &pair, McuStartupIo &board, unsigned index)
    : stream(pair),
      owner(board.dsp_devices_.at(index)),
      core(board.dsps_->at(index)),
      io(owner.application()),
      agenda(required(io.serial_dma_)),
      id(index) {}

void SharcPlayback::Lane::attach(SharcStreamSlot position) {
  if (owner.wait_clocks_ != 0 || owner.needs_effect_ || !owner.startup().sport_installed() ||
      io.dma_count_ != 0 || io.dma_ahead_ != 0 || io.completed_slot_ || io.outgoing_ ||
      io.completed_stereo_ || io.staged_stereo_phase_ || io.tdm_word_route_dirty_ ||
      owner.spi().state().interrupt_pending) {
    throw std::logic_error("Unsettled SHARC playback entry");
  }
  tdm = position;
  // A word launched before the handoff already has a latched peer value.
  inherited = io.incoming_.has_value();
  if (inherited != tdm.launched) {
    throw std::logic_error("Playback TDM phase disagrees with receivers");
  }
  tracing = stream.board_.board_trace_.observe != nullptr;
  constexpr unsigned traced_capacity = 2048;
  constexpr unsigned plain_capacity = 32;
  pending.resize(tracing ? traced_capacity : plain_capacity);
  ready = (core.flag_outputs() & flag1_output_high) == flag1_output_high;
}

void SharcPlayback::Lane::attach_trace() {
  if (!tracing) { return; }
  trace = stream.board_.dsp_dma_trace_[id];
  trace.sink = {.owner = this, .observe = [](void *raw, const BoardTraceEvent &event) noexcept {
                  static_cast<Lane *>(raw)->observe({.event = event});
                }};
  required(io.serial_dma_).memory_bus().trace_completions(trace.completions());
}

SharcPlayback::SharcPlayback(McuStartupIo &board)
    : lanes_{Lane(*this, board, 0), Lane(*this, board, 1)},
      board_(board),
      link_{.epoch = required(board.word_serial_cursor_),
            .cadence = required(board.serial_cadence_)},
      cpu_{.epoch = required(board.dsp_issue_[0]),
           .cadence = required(board.dsp_devices_[0].cadence())},
      through_(board.arm_cycles_) {
  auto &left = lanes_[0].io;
  if (!left.settled_word_link(lanes_[1].io) || !left.paired_tdm_frame_ || !left.dac_half_plan_) {
    throw std::logic_error("Playback requires settled TDM and stereo routes");
  }
  const auto right_issue = required(board.dsp_issue_[1]);
  if (right_issue < cpu_.epoch) {
    cpu_ = {.epoch = right_issue, .cadence = required(lanes_[1].owner.cadence())};
  }
  if (cpu_.epoch > link_.epoch ||
      !cpu_.cadence.precedes_within_cycle(link_.cadence, link_.epoch - cpu_.epoch)) {
    throw std::logic_error("SHARC and link phases disagree at playback entry");
  }
  const auto &frame = *left.paired_tdm_frame_;
  const auto &dac = *left.dac_half_plan_;
  using Slot = SharcStreamSlot;
  static_assert(Slot::slots == SharcApplicationIo::PairedTdmFrame::slots);
  if (frame.next_frame != Slot::slots * Slot::word || dac.next_half != half ||
      dac.boundary.complete != half - stereo_edge || dac.boundary.receive_start != stereo_edge ||
      dac.clock > dac.boundary.complete) {
    throw std::runtime_error("Unsupported DAC period or playback phase");
  }
  for (unsigned index = 0; index < Slot::slots; ++index) {
    const auto &point = frame.boundaries[index];
    if (point.transmit_start != Slot::word * index ||
        point.receive_start != (Slot::word * index) + Slot::sample ||
        point.complete != (Slot::word * (index + 1)) - Slot::sample) {
      throw std::runtime_error("Unsupported TDM period");
    }
  }
  const auto &current = frame.boundaries.at(frame.slot);
  if (frame.clock > current.complete) { throw std::logic_error("Late TDM handoff"); }
  const Slot position{.completion = current.complete - frame.clock,
                      .slot = frame.slot,
                      .launched = frame.clock > current.transmit_start};
  for (auto &lane : lanes_) {
    const auto elapsed = required(board.dsp_issue_[lane.id]) - cpu_.epoch;
    lane.issued = cpu_.cadence.issue_offset(required(lane.owner.cadence()), elapsed);
    lane.attach(position);
  }
  lanes_[1].host = frame.dsp_to_mcasp;
  lanes_[0].stereo = {.edge = dac.boundary.complete - dac.clock, .high = dac.high};
  if (dac.clock <= stereo_edge) { lanes_[0].stereo.receive = stereo_edge - dac.clock; }
  if (board_.mcasp1_.serial_fifo_service_pending()) { lanes_[1].fifo = 0; }
  project();
  for (auto &lane : lanes_) { lane.attach_trace(); }
}

void SharcPlayback::Lane::observe(const Record &record) noexcept {
  if (recorded == pending.size()) {
    overflow = true;
    return;
  }
  pending[recorded++] = record;
}

unsigned SharcPlayback::Record::priority() const {
  if (event.kind == BoardTraceKind::flag) { return event.transport; }
  if (event.kind == BoardTraceKind::dac_delivery) { return 2; }
  return 3U + event.transport;
}

bool SharcPlayback::Record::precedes(const Record &other) const {
  return event.tick != other.event.tick ? event.tick < other.event.tick
                                        : priority() <= other.priority();
}

void SharcPlayback::post(const Record &notice) {
  const auto &event = notice.event;
  if (event.kind == BoardTraceKind::flag && event.address == 1) {
    board_.publish_sharc_ready({.transport = event.transport, .cycles = event.tick},
                               event.value != 0);
  } else if (event.kind == BoardTraceKind::dac_delivery) {
    McuStartupIo::observe_dac_word(&board_, notice.dac, event.tick);
  } else {
    board_.board_trace_.emit(event);
  }
}

void SharcPlayback::retire() {
  const auto left = lanes_[0].records();
  const auto right = lanes_[1].records();
  auto first = left.begin();
  auto second = right.begin();
  while (first != left.end() && second != right.end()) {
    if (first->precedes(*second)) {
      post(*first++);
    } else {
      post(*second++);
    }
  }
  while (first != left.end()) { post(*first++); }
  while (second != right.end()) { post(*second++); }
}

void SharcPlayback::Lane::prepare(Clock end, bool probe) {
  first_issue = issued;
  core_end = stream.cpu_.past(end);
  serial_end = stream.link_.past(end);
  release = stream.board_.sharc_release_level(id);
  probing = probe;
}

void SharcPlayback::Lane::invoke(void *context) {
  auto &lane = *static_cast<Lane *>(context);
  try {
    lane.run(lane.owner.worker().peer_wait());
  } catch (...) {
    lane.stream.wire_[lane.id].close();
    throw;
  }
}

void SharcPlayback::concurrent(Clock end) {
  unsigned count = 0;
  std::exception_ptr failure;
  for (auto &lane : lanes_) {
    try {
      lane.prepare(end, false);
      lane.owner.worker().submit({.context = &lane, .execute = Lane::invoke});
      ++count;
    } catch (...) {
      wire_[lane.id].close();
      failure = std::current_exception();
      break;
    }
  }
  std::exception_ptr cancelled;
  for (unsigned index = 0; index < count; ++index) {
    try {
      lanes_[index].owner.worker().complete();
    } catch (const PeerStopped &) { cancelled = std::current_exception(); } catch (...) {
      if (!failure) { failure = std::current_exception(); }
    }
  }
  if (failure) { std::rethrow_exception(failure); }
  if (cancelled) { std::rethrow_exception(cancelled); }
}

void SharcPlayback::run(Clock end) {
  // Until the first receive, neither owner can need another publication.
  // Both workers are idle. Execute these short grants on the caller.
  const bool workers = link_.past(end) > lanes_[0].tdm.completion;
  if (!workers) {
    for (auto &lane : lanes_) {
      lane.prepare(end, false);
      lane.run(nullptr);
    }
  } else {
    concurrent(end);
  }
  complete(end, workers);
}

void SharcPlayback::complete(Clock end, bool workers) {
  through_ = end;
  for (const auto &lane : lanes_) {
    board_.dsp_issue_[lane.id] = cpu_.at(lane.issued);
    const auto elapsed = lane.issued - lane.first_issue;
    auto &total = board_.handoffs_;
    if (workers) {
      ++total.native;
      total.clocks += elapsed;
      total.single += static_cast<unsigned>(elapsed == 1);
      total.empty += static_cast<unsigned>(elapsed == 0);
    } else {
      ++total.caller;
      total.caller_clocks += elapsed;
    }
    board_.longest_native_interval_ = std::max(board_.longest_native_interval_, elapsed);
  }
  board_.word_serial_cursor_ = link_.at(link_.past(end));
  retire();
  auto &port = board_.mcasp1_;
  if (board_.mcasp_service_due_ || port.dma_requested(false) || port.dma_requested(true) ||
      board_.mcasp_irq_ != port.interrupt_pending()) {
    board_.service_mcasp();
  }
  project();
}

void SharcPlayback::project() {
  const auto &lane = lanes_[1];
  const auto &port = board_.mcasp1_;
  if (port.serial_control_wait() || !port.tdm_released()) {
    std::ostringstream message;
    message << "Playback McASP route change at board cycle " << through_ << " base 0x" << std::hex
            << McuStartupIo::mcasp1_base;
    if (board_.mcu_ != nullptr) {
      message << " ARM PC 0x" << board_.mcu_->state().registers.r.back();
    }
    throw std::runtime_error(message.str());
  }
  auto next = lane.tdm.deadline(port.private_tdm_words());
  if (port.serial_fifo_service_pending() || board_.mcasp_service_due_) { next = lane.serial; }
  cutoff_ = link_.at(next);
  // At a committed ARM boundary settle the corresponding refill too, but
  // never cross a separate word or the next possible sample of that word.
  const auto following = lane.tdm.next() > next ? lane.tdm.next() : never;
  last_safe_ = link_.at(std::min(following, next + SharcStreamSlot::sample)) - 1;
  if (cutoff_ <= through_) { throw std::logic_error("Late playback boundary"); }
}

void SharcPlayback::through(Clock end) {
  while (end > through_) { run(std::min(last_safe_, end)); }
}

armv5::WaitingPrefix
SharcPlayback::prefix(armv5::BitPoll request, Clock first, std::uint16_t sample) {
  // Stop before the first unbuffered receive. Only the selected readiness
  // input can end the wait. Catch the other DSP up to that exact boundary.
  const auto &reads = request.reads;
  const unsigned index = request.bit / 2;
  auto &leader = lanes_[index];
  auto &peer = lanes_[1 - index];
  const auto last = first + ((reads.turns - 1) * reads.turn_cycles);
  const auto need = leader.tdm.completion + (leader.tdm.launched ? SharcStreamSlot::word : 0);
  const auto limit = std::min({last, link_.at(need) - 1, deadline() - 1});
  if (limit < first || first <= through_) { return {}; }
  const auto cap = first + (((limit - first) / reads.turn_cycles) * reads.turn_cycles);
  leader.prepare(cap, true);
  leader.run(nullptr);
  const auto stop = std::min(cap, cpu_.at(leader.issued) - 1);
  if (stop < through_) { throw std::logic_error("Playback GPIO time went backwards"); }
  peer.prepare(stop, false);
  peer.run(nullptr);
  const Clock turns = stop < first ? 0 : 1 + ((stop - first) / reads.turn_cycles);
  const auto when = turns == 0 ? stop : first + ((turns - 1) * reads.turn_cycles);
  for (const auto &record : peer.records()) {
    const auto &event = record.event;
    if (event.tick <= when && event.kind == BoardTraceKind::flag && event.address == 1) {
      const auto mask = 1U << ((2 * peer.id) + 1);
      sample = static_cast<std::uint16_t>((sample & ~mask) | (event.value != 0 ? mask : 0U));
    }
  }
  complete(stop, false);
  if (turns == 0) { return {}; }
  board_.arm_cycles_ = when;
  board_.completed_ += turns;
  ++board_.handoffs_.gpio_batches;
  board_.handoffs_.gpio_turns += turns;
  return {.turns = static_cast<std::uint32_t>(turns), .last = sample};
}

void SharcPlayback::Lane::publish_ready() {
  const bool value = (core.flag_outputs() & flag1_output_high) == flag1_output_high;
  if (ready == value) { return; }
  ready = value;
  observe({.event = {.tick = stream.cpu_.at(issued),
                     .value = static_cast<Clock>(ready),
                     .address = 1,
                     .kind = BoardTraceKind::flag,
                     .transport = static_cast<std::uint8_t>(id)}});
}

void SharcPlayback::Lane::sample_release() {
  if (issued >= core_end || ((core.state().registers.flags & 1U) != 0) == release) { return; }
  auto registers = core.registers();
  registers.flags = (registers.flags & ~1U) | static_cast<unsigned>(release);
  core.set_registers(registers);
  if (tracing) {
    observe({.event = {.tick = stream.cpu_.at(issued),
                       .value = static_cast<Clock>(release),
                       .address = 0,
                       .kind = BoardTraceKind::flag,
                       .transport = static_cast<std::uint8_t>(id)}});
  }
}

void SharcPlayback::Lane::handoff() {
  auto &port = stream.board_.mcasp1_;
  if (serial + 1 < serial_end) {
    port.service_serial_fifos();
  } else if (port.serial_fifo_service_pending()) {
    fifo = serial + 1;
  }
}

void SharcPlayback::Lane::launch_word() {
  const auto outgoing = io.load_transmit(tdm.slot == 0, id == 1);
  agenda.port(0);
  ++sequence;
  auto &wire = stream.wire_[id];
  if (sequence == advertised) {
    if (!wire.matches(sequence, outgoing.peer)) {
      throw std::logic_error("Buffered SPORT transmit changed before launch");
    }
  } else {
    wire.send(sequence, outgoing.peer);
    advertised = sequence;
  }
  tdm.launched = true;
  io.incoming_ = {.peer = {}, .starts_frame = tdm.slot == 0};
  if (id == 1) {
    agenda.port(2);
    host = outgoing.host;
    io.incoming_->host = stream.board_.mcasp1_.begin_tdm_word(tdm.slot == 0).value_or(0);
    handoff();
  }
}

void SharcPlayback::Lane::complete_word() {
  if (!inherited) {
    const auto words = stream.wire_[1 - id].receive(sequence, waits);
    if (!words) { throw PeerStopped(); }
    required(io.incoming_).peer = *words;
  }
  inherited = false;
  // The receive shifter has no readable intermediate value. The device
  // starts it if needed and retires the complete word in one transaction.
  io.retire_word();
  agenda.port(1);
  if (id == 1) {
    agenda.port(3);
    stream.board_.mcasp1_.complete_tdm_word(host);
    handoff();
  } else {
    ++io.scheduled_sport_slots_;
  }
  tdm.retire();
}

void SharcPlayback::Lane::stereo_word() {
  auto &sport = io.sports_[SharcApplicationIo::dac_sport];
  const auto output = sport.advance_stereo32(stereo.high, stereo.start);
  ++io.scheduled_dac_boundaries_;
  if (stereo.start) {
    agenda.port(2);
    stereo.receive = serial + stereo_edge;
    stereo.edge += half - stereo_edge;
  } else {
    observe({.event = {.tick = stream.link_.at(serial),
                       .value = 0,
                       .address = 0,
                       .kind = BoardTraceKind::dac_delivery},
             .dac = output});
    stereo.high = !stereo.high;
    stereo.edge += stereo_edge;
  }
  stereo.start = !stereo.start;
}

void SharcPlayback::Lane::service() {
  if (serial == fifo) {
    stream.board_.mcasp1_.service_serial_fifos();
    fifo = never;
  }
  if (serial == stereo.edge) { stereo_word(); }
  if (serial == stereo.receive) {
    ++io.scheduled_dac_boundaries_;
    observe({.event = {.tick = stream.link_.at(serial),
                       .value = 0,
                       .address = 0,
                       .kind = BoardTraceKind::dac_delivery},
             .dac = {.stage = SharcStereoWordEvent::Stage::start, .high = stereo.high}});
    stereo.receive = never;
  }
  if (serial == tdm.next()) {
    if (tdm.launched) {
      complete_word();
    } else {
      launch_word();
    }
  }
  if (tracing) { trace.tick = stream.link_.at(serial); }
  grants += static_cast<unsigned>(agenda.access_at(serial) != nullptr);
  agenda.advance(serial);
  // A buffered shift register can be published before its launch. The
  // transmitter checks that the exact same data is still there at issue.
  if (advertised == sequence && (tdm.slot != SharcStreamSlot::slots - 1 || !tdm.launched)) {
    if (const auto next = io.following_words(tdm.launched)) {
      advertised = sequence + 1;
      stream.wire_[id].send(advertised, *next);
    }
  }
  ++serial;
}

void SharcPlayback::Lane::plan() {
  next_event =
      std::min({serial_end, tdm.next(), stereo.edge, fifo, stereo.receive, agenda.deadline()});
  if (serial > next_event) { throw std::logic_error("Missed playback serial event"); }
}

SharcPlayback::Clock SharcPlayback::Lane::collision() const {
  // CPU issue wins a same-clock tie. A serial start may only cause a new
  // request after the launch delay. A transmit interrupt can occur at retire.
  constexpr auto delay = SharcDmaTransfer::launch_delay;
  const auto tdm_access = tdm.next() + (tdm.launched ? 0 : delay);
  const auto stereo_access = stereo.edge + (stereo.start ? delay : 0);
  const auto access = std::min({tdm_access, stereo_access, agenda.deadline()});
  return access < serial_end ? std::min(core_end, access + 1) : core_end;
}

void SharcPlayback::Lane::skip(Clock end) {
  if (end < serial || end > agenda.deadline()) {
    throw std::logic_error("Playback grant crossed a DMA access");
  }
  serial = end;
}

void SharcPlayback::Lane::drain(Clock until) {
  while (next_event < until && next_event < serial_end) {
    skip(next_event);
    service();
    plan();
  }
}

bool SharcPlayback::Lane::in_native(Clock until) {
  const auto &startup = owner.startup();
  while (next_event < serial_end && next_event < until) {
    const auto *access = agenda.access_at(next_event);
    if (access != nullptr && !startup.local_dma_preserves_code(access->access, access->kind)) {
      return false;
    }
    skip(next_event);
    service();
    plan();
    if (owner.new_dma_irq(id, latched)) { return false; }
  }
  return true;
}

std::uint32_t SharcPlayback::Lane::on_fence(void *context, SharcStartup::LocalDmaBoundary point) {
  auto &lane = *static_cast<Lane *>(context);
  const auto retired = lane.run_begin + point.settled;
  if (!lane.in_native(retired)) { return 0; }
  const auto before = std::min(lane.irq_point, lane.collision());
  return before > retired ? static_cast<std::uint32_t>(before - lane.run_begin) : 0;
}

void SharcPlayback::Lane::run_core() {
  bool control = false;
  auto &startup = owner.startup();
  while (issued < core_end) {
    if (probing && ready != ((core.flag_outputs() & flag1_output_high) == flag1_output_high)) {
      core_end = issued;
      serial_end = std::min(serial_end, issued);
      return;
    }
    publish_ready();
    const auto distance = static_cast<std::uint32_t>(core_end - issued);
    const auto allowed = startup.owner_window_limit(core, {.transport = id, .cycles = distance});
    irq_point = issued + allowed;
    const auto event = collision();
    if (event <= issued) { throw std::logic_error("Outstanding DMA at playback issue"); }
    const auto count = std::min(irq_point, event) - issued;
    SharcStartup::Window window{.transport = id, .cycles = count, .control_pending = control};
    const SharcStartup::LocalDmaFence fence{.context = this, .limit = allowed, .deliver = on_fence};
    run_begin = issued;
    if (allowed > count && !control) {
      window.resume_requests = startup.native_resume_requests(core, id);
      if (window.resume_requests) {
        latched = *window.resume_requests;
        window.local_dma = &fence;
      }
    }
    SharcStartup::ApplicationProgress done{};
    if (count != 0) {
      const auto pc = core.state().registers.pc;
      if (io.waiting_read_at(pc) && !io.local_dma_read(pc)) {
        startup.age_application_foreground(static_cast<std::uint32_t>(count));
        done.clocks = static_cast<std::uint32_t>(count);
      } else {
        done = startup.execute_private_interval(core, window);
      }
    }
    if (done.clocks == 0) {
      done.clocks = static_cast<std::uint32_t>(
          startup.advance(core, {.transport = id, .cycles = event - issued}));
    }
    if (done.clocks == 0) { throw std::logic_error("SHARC playback made no progress"); }
    control = done.control_pending;
    issued += done.clocks;
    if (!done.preserves_dma_schedule) {
      agenda.external(serial);
      plan();
    }
    drain(issued);
  }
}

void SharcPlayback::Lane::run(SharcWait *delay) try {
  waits = delay;
  recorded = 0;
  agenda.external(serial);
  plan();
  drain(issued);
  sample_release();
  run_core();
  drain(serial_end);
  skip(serial_end);
  if (overflow) { throw std::overflow_error("SHARC publication capacity exceeded"); }
  if (io.tdm_word_route_dirty_ || owner.spi().state().interrupt_pending) {
    throw std::runtime_error("Unsupported SHARC SPORT route or SPI request during playback");
  }
} catch (const PeerStopped &) { throw; } catch (const std::exception &error) {
  std::ostringstream message;
  message << "Playback DSP" << id << " at CCLK " << issued << " serial " << serial << " PC 0x"
          << std::hex << core.state().registers.pc;
  if (const auto *grant = agenda.access_at(serial)) {
    message << (grant->kind == AccessKind::read ? " DMA read 0x" : " DMA write 0x")
            << grant->access.address;
  }
  message << " (" << error.what() << ")";
  std::throw_with_nested(std::runtime_error(message.str()));
}

}
