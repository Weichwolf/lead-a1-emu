// SPDX-License-Identifier: GPL-3.0-only
#include "mcasp_pin_reference.hpp"
#include "pcm_pin_reference.hpp"
#include "vi/board/board_trace.hpp"
#include "vi/board/pcm_output.hpp"
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/board/sharc_source_clock.hpp"
#include "vi/dsp/board/sharc_word_exchange.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_boot.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_pcg.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"
#include "vi/dsp/peripherals/sharc_spi_port.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"
#include "vi/mcu/mcasp.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <optional>
#include <ratio>
#include <sharc/core.hpp>
#include <span>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {

constexpr std::uint32_t iop_writer_pc = 0x80000;
constexpr std::uint32_t boot_upload_end = 0x92180;
constexpr std::array<std::uint32_t, 2> stereo_words{0x93ce53b2U, 0x690da590U};
constexpr std::uint64_t clocks = 160000;
constexpr std::uint64_t expected_frames = 155;
constexpr std::uint64_t route_write_at = 2052;

void require(bool value, const char *message) {
  if (!value) { throw std::runtime_error(message); }
}

constexpr std::uint32_t pin_routes(std::array<unsigned int, 4> sources) {
  constexpr unsigned int field_bits = 7;
  return sources[0] | (sources[1] << field_bits) | (sources[2] << (2U * field_bits)) |
         (sources[3] << (3U * field_bits));
}

constexpr std::uint32_t enable_routes(std::array<unsigned int, 5> sources) {
  constexpr unsigned int bits_per_pin = 6;
  std::uint32_t value{};
  for (unsigned int pin = 0; pin < sources.size(); ++pin) {
    value |= sources[pin] << (pin * bits_per_pin);
  }
  return value;
}

struct Transport {
  lead_a1::SharcMemory memory;
  lead_a1::SharcControl control{true};
  lead_a1::SharcSpi spi{lead_a1::SharcBootState{.clock = true, .next_word = boot_upload_end}};
  lead_a1::SharcSpiPort spi_port{spi};
  lead_a1::SharcApplicationIo application{memory, spi_port};

  explicit Transport(lead_a1::SharcClockRatio ratio = {.numerator = 4, .denominator = 1}) {
    application.bind_source_clock(ratio);
  }

  void post(std::uint32_t address, std::uint32_t value) {
    const std::array accesses{
        sharc::AbsoluteDataAccess{.pc = iop_writer_pc, .address = address, .write = true}};
    application.bind_accesses(accesses);
    memory.set_pc(iop_writer_pc);
    require(application.before_instruction(iop_writer_pc) ==
                lead_a1::SharcApplicationIo::Cycle::instruction,
            "Pending IOP write before a delivered register update");
    memory.begin_instruction();
    try {
      memory.write({.address = address}, value);
      memory.commit_instruction();
    } catch (...) {
      memory.abort_instruction();
      throw;
    }
  }

  void store(std::uint32_t address, std::uint32_t value) {
    post(address, value);
    application.advance(12);
  }
};

struct StereoDmaSource {
  std::uint32_t sport_base = 0xc00;
  std::uint32_t ram = 0x80000;
  bool vary_samples{};
};

void configure_stereo_transmitter(Transport &dsp, StereoDmaSource layout = {}) {
  constexpr unsigned int words = 512;
  constexpr std::uint32_t lane_a_index = 0x40;
  constexpr std::uint32_t stereo_32_tx_ab_dma = 0x031609f1;
  constexpr std::uint32_t bank_base = 0x80000;
  const auto first_halfword = (layout.ram - bank_base) * 2;
  dsp.memory.map({.bank = 0,
                  .first_halfword = first_halfword,
                  .halfwords = words * 4,
                  .name = "Owned stereo source"});
  for (unsigned int lane = 0; lane < stereo_words.size(); ++lane) {
    const auto source = layout.ram + (lane * words);
    const auto index = layout.sport_base + lane_a_index + (lane * 4U);
    for (unsigned int word = 0; word < words; ++word) {
      dsp.memory.write({.address = source + word},
                       stereo_words[lane] ^ (layout.vary_samples ? word : 0U));
    }
    dsp.store(index, source);
    dsp.store(index + 1U, 1);
    dsp.store(index + 2U, words);
  }
  dsp.store(layout.sport_base, stereo_32_tx_ab_dma);
}

void configure_links(Transport &source,
                     Transport &peer,
                     lead_a1::SharcMemoryBus::CompletionTrace dma_trace = {},
                     bool dac_uses_sport2 = false,
                     unsigned int dac_phase = 0) {
  constexpr unsigned int low = 126;
  constexpr unsigned int high = 127;
  constexpr unsigned int clock_b = 57;
  constexpr unsigned int frame_b = 59;
  constexpr unsigned int sport0a = 20;
  constexpr unsigned int sport0b = 21;
  constexpr unsigned int sport2a = 24;
  constexpr unsigned int sport2b = 25;
  constexpr unsigned int clock_a = 56;
  constexpr unsigned int frame_a = 58;
  constexpr std::uint32_t dai_pin_first = 0x2460;
  constexpr std::uint32_t dai_enable_first = 0x2478;
  constexpr unsigned int enable_sport0a = 10;
  constexpr unsigned int enable_sport0b = 11;
  constexpr unsigned int enable_sport2a = 18;
  constexpr unsigned int enable_sport2b = 19;
  source.store(dai_pin_first, pin_routes({low, low, clock_b, frame_b}));
  source.store(dai_pin_first + 1U,
               dac_uses_sport2 ? pin_routes({sport2a, sport2b, clock_a, frame_a})
                               : pin_routes({sport0a, sport0b, clock_b, frame_b}));
  // Drive the linked clock/frame pins and the DAC clock/frame pins. The
  // SPORT transmit enable controls whether the two DAC data pins drive.
  source.store(dai_enable_first,
               enable_routes({0, 0, 1, 1, dac_uses_sport2 ? enable_sport2a : enable_sport0a}));
  source.store(dai_enable_first + 1U,
               enable_routes({dac_uses_sport2 ? enable_sport2b : enable_sport0b, 1, 1, 0, 0}));
  source.store(dai_enable_first + 2U, 0);
  source.store(dai_enable_first + 3U, 0);
  peer.store(dai_pin_first + 1U, pin_routes({high, low, low, low}));
  peer.store(dai_enable_first, enable_routes({0, 0, 0, 0, 1}));
  peer.store(dai_enable_first + 1U, 0);
  peer.store(dai_enable_first + 2U, 0);
  peer.store(dai_enable_first + 3U, 0);

  constexpr std::uint32_t sport2_control = 0x400;
  const auto layout = dac_uses_sport2
                          ? StereoDmaSource{.sport_base = sport2_control, .vary_samples = true}
                          : StereoDmaSource{};
  configure_stereo_transmitter(source, layout);
  constexpr std::uint32_t pcg_a_frame_control = 0x24c0;
  constexpr std::uint32_t pcg_a_clock_control = 0x24c1;
  constexpr std::uint32_t pcg_b_frame_control = 0x24c2;
  constexpr std::uint32_t pcg_b_clock_control = 0x24c3;
  constexpr std::uint32_t pcg_frame_widths = 0x24c4;
  constexpr std::uint32_t enable_clock_and_frame = 0xc0000000U;
  source.store(pcg_b_clock_control, dac_uses_sport2 ? 8U : 4U);
  source.store(pcg_frame_widths, (128U << 16U) | (dac_uses_sport2 ? 128U : 0U));
  source.store(pcg_b_frame_control, enable_clock_and_frame | 256U);
  if (dac_uses_sport2) {
    constexpr std::uint32_t clock_routes = 0x2430;
    constexpr std::uint32_t frame_routes = 0x2450;
    constexpr unsigned int timing_shift = 10;
    constexpr std::uint32_t timing_mask = 31U << timing_shift;
    constexpr std::uint32_t pcg_a_timing = 28U << timing_shift;
    constexpr std::uint32_t reset_clock_routes = 0x252630c2;
    constexpr std::uint32_t reset_frame_routes = 0x2736b4e3;
    source.store(clock_routes, (reset_clock_routes & ~timing_mask) | pcg_a_timing);
    source.store(frame_routes, (reset_frame_routes & ~timing_mask) | pcg_a_timing);
    constexpr unsigned int phase_shift = 20;
    source.store(pcg_a_clock_control, (dac_phase << phase_shift) | 4U);
    source.store(pcg_a_frame_control, enable_clock_and_frame | 256U);
  }
  source.application.advance(4096);
  require(source.application.serial_clock_running(), "No PCG B wire clock");
  source.application.start_serial_dma(source.control, source.spi, {}, dma_trace);
  peer.application.start_serial_dma(peer.control, peer.spi, {});
}

void check_route_delivery() {
  Transport source;
  Transport peer;
  configure_links(source, peer);
  auto &io = peer.application;
  constexpr std::uint32_t pin_register = 0x2461;
  constexpr unsigned low = 126;
  constexpr unsigned before_delivery = 4;
  constexpr unsigned route_delay = 6;
  require(io.advance_quiet_application(1), "Initial stable route rejected");
  peer.post(pin_register, pin_routes({low, low, low, low}));
  require(io.advance_quiet_application(before_delivery) && !io.advance_quiet_application(1),
          "A stable interval crossed the posted register delivery");
  io.advance(1);
  require(!io.advance_quiet_application(1), "A delivered route retained the old binding");
  io.advance(route_delay - 1);
  require(!io.advance_quiet_application(1), "A route became stable before its deadline");
  io.advance(1);
  require(io.advance_quiet_application(1), "The delivered route did not settle");
}

struct Capture {
  lead_a1::PcmPinReference decoder;
  std::uint64_t events{};
  std::uint64_t peer_events{};
  std::uint64_t peer_edges{};
  std::optional<bool> peer_clock;
  std::optional<bool> peer_data;
  std::uint64_t peer_data_change{};
  std::uint64_t board_clock{};
  std::uint64_t frames{};
  std::uint64_t last_complete{};
  bool wrong_frame{};
  bool fixed_input{};
  bool trace_overflow{};
  bool wrong_dma{};
  std::uint64_t dma_words{};
  std::vector<lead_a1::BoardTraceEvent> trace;
  std::size_t trace_size{};

  static void record(void *owner, const lead_a1::BoardTraceEvent &event) noexcept {
    auto &capture = *static_cast<Capture *>(owner);
    if (capture.trace_size == capture.trace.size()) {
      capture.trace_overflow = true;
      return;
    }
    capture.trace[capture.trace_size++] = event;
  }

  static void dma(void *owner,
                  lead_a1::SharcMemoryMaster master,
                  const lead_a1::SharcMemoryRequest &request,
                  std::uint64_t value) noexcept {
    auto &capture = *static_cast<Capture *>(owner);
    capture.wrong_dma |= master != lead_a1::SharcMemoryMaster::io0 ||
                         request.kind != lead_a1::AccessKind::read ||
                         request.access.width != lead_a1::SharcWidth::normal32 ||
                         (value != stereo_words[0] && value != stereo_words[1]);
    ++capture.dma_words;
    record(owner,
           {.tick = capture.board_clock,
            .value = value,
            .address = request.access.address,
            .kind = lead_a1::BoardTraceKind::application_dma,
            .width = static_cast<std::uint8_t>(request.access.width)});
  }

  static std::optional<bool> observe(void *owner, lead_a1::SharcSportLines lines) noexcept {
    auto &capture = *static_cast<Capture *>(owner);
    ++capture.peer_events;
    if (capture.peer_clock == false && lines.clock == true) { ++capture.peer_edges; }
    capture.peer_clock = lines.clock;
    if (capture.peer_data != lines.data.front()) {
      capture.peer_data = lines.data.front();
      capture.peer_data_change = capture.board_clock;
    }
    if (capture.fixed_input) { return false; }
    constexpr unsigned int input_period = 127;
    constexpr unsigned int input_high_clocks = 61;
    return (capture.peer_events % input_period) < input_high_clocks;
  }

  static void sample(void *owner, lead_a1::PcmReferencePins pins, std::uint64_t clock) noexcept {
    auto &capture = *static_cast<Capture *>(owner);
    ++capture.events;
    const auto frame = capture.decoder.sample(pins, clock);
    if (!frame) { return; }
    // 16 core clocks per serial bit, 32 bits per half frame.
    constexpr auto half_frame = std::uint64_t{16} * 32U;
    capture.wrong_frame |=
        frame->high.words != stereo_words || frame->low.words != stereo_words ||
        frame->low.completed_at - frame->high.completed_at != half_frame ||
        (capture.frames != 0 && clock - capture.last_complete != 2U * half_frame);
    capture.last_complete = clock;
    ++capture.frames;
  }

  static std::optional<lead_a1::SharcApplicationIo::HeldSerialInput>
  hold(const void *owner, lead_a1::SharcSportLines lines, lead_a1::PcmReferencePins pins) noexcept {
    const auto &capture = *static_cast<const Capture *>(owner);
    if (!capture.fixed_input || capture.peer_clock != lines.clock ||
        capture.peer_data != lines.data.front() || !capture.decoder.can_repeat_sample(pins)) {
      return {};
    }
    return lead_a1::SharcApplicationIo::HeldSerialInput{.data = false};
  }

  lead_a1::SharcApplicationIo::SerialPeer endpoint() {
    return {.owner = this,
            .observe = observe,
            .observe_dac = sample,
            .held_input = hold,
            .trace = {.owner = this, .observe = trace.empty() ? nullptr : record}};
  }
};

void reject_active_instruction(Transport &source, Transport &peer, Capture &capture) {
  peer.memory.begin_instruction();
  require(source.application.advance_quiet_serial_with(peer.application, capture.endpoint(), 8) ==
              0,
          "A quiet exchange admitted an active instruction");
  try {
    source.application.advance_serial_with(peer.application, capture.endpoint(), 0);
  } catch (const std::logic_error &error) {
    peer.memory.abort_instruction();
    require(std::string_view(error.what()).find("active memory transaction") !=
                    std::string_view::npos &&
                capture.events == 0 && capture.peer_events == 0,
            "A serial exchange published data during an active instruction");
    return;
  } catch (...) {
    peer.memory.abort_instruction();
    throw;
  }
  peer.memory.abort_instruction();
  throw std::runtime_error("A serial exchange accepted an active instruction");
}

struct SerialReplay {
  Capture capture;
  std::uint64_t grouped{};
};

SerialReplay replay_at_owner_deadlines(bool batch) {
  Transport source;
  Transport peer;
  configure_links(source, peer);
  SerialReplay result;
  result.capture.fixed_input = true;
  constexpr std::uint64_t owner_period = 19;
  for (std::uint64_t clock = 0; clock < clocks;) {
    if (clock % owner_period == 0) {
      source.application.advance(1);
      peer.application.advance(1);
    }
    const auto left = std::min(clocks - clock, owner_period - (clock % owner_period));
    std::uint32_t held = 0;
    if (batch) {
      const auto limit = static_cast<std::uint32_t>(left);
      const auto quiet = source.application.quiet_serial_clocks(
          peer.application, result.capture.endpoint(), limit);
      if (quiet < limit) {
        require(!source.application.advance_exact_quiet_serial_with(
                    peer.application, result.capture.endpoint(), limit) &&
                    source.application.quiet_serial_clocks(
                        peer.application, result.capture.endpoint(), limit) == quiet,
                "Refusing an exact interval consumed a quiet prefix");
      }
      if (quiet != 0) {
        require(source.application.advance_exact_quiet_serial_with(
                    peer.application, result.capture.endpoint(), quiet),
                "The complete certified quiet interval was refused");
        held = quiet;
      }
    }
    if (held != 0) {
      result.grouped += held;
      clock += held;
    } else {
      result.capture.board_clock = clock;
      source.application.advance_serial_with(peer.application, result.capture.endpoint(), clock);
      ++clock;
    }
  }
  return result;
}

void check_quiet_windows() {
  const auto scalar = replay_at_owner_deadlines(false);
  const auto batch = replay_at_owner_deadlines(true);
  require(batch.grouped > clocks / 4 && batch.capture.events + batch.grouped == clocks &&
              batch.capture.peer_events == batch.capture.events,
          "The shared replay did not group the expected quiet serial clocks");
  require(!scalar.capture.wrong_frame && !batch.capture.wrong_frame &&
              scalar.capture.frames == expected_frames && batch.capture.frames == expected_frames &&
              scalar.capture.last_complete == batch.capture.last_complete &&
              scalar.capture.peer_edges == batch.capture.peer_edges,
          "The quiet windows changed PCM words or serial edges at an owner deadline");
  std::cout << "Grouped " << batch.grouped << " of " << clocks << " serial clocks\n";
}

enum class ApplicationClockRun : std::uint8_t { scalar, serial_grouped, application_grouped };

std::uint32_t advance_application(Transport &source,
                                  Transport &peer,
                                  Capture &capture,
                                  std::uint32_t limit,
                                  ApplicationClockRun mode) {
  if (mode == ApplicationClockRun::application_grouped) {
    return source.application.advance_quiet_application_with(
        peer.application, capture.endpoint(), limit);
  }
  if (mode == ApplicationClockRun::scalar) { return 0; }
  const auto held =
      source.application.advance_quiet_serial_with(peer.application, capture.endpoint(), limit);
  source.application.advance(held);
  peer.application.advance(held);
  return held;
}

SerialReplay replay_with_posted_route(ApplicationClockRun mode) {
  Transport source;
  Transport peer;
  SerialReplay result;
  result.capture.fixed_input = true;
  result.capture.trace.resize(clocks);
  configure_links(source, peer, {.owner = &result.capture, .observe = Capture::dma});
  constexpr std::uint32_t pin_register = 0x2461;
  constexpr unsigned int low = 126;
  constexpr std::uint64_t offer = 12;
  for (std::uint64_t clock = 0; clock < clocks;) {
    if (clock == route_write_at) {
      peer.post(pin_register, pin_routes({low, low, low, low}));
      require(!peer.application.instruction_pending() &&
                  !peer.application.can_age_with_quiet_serial(offer),
              "A posted IOP write escaped the application clock deadline");
    }
    const auto next = clock < route_write_at ? route_write_at : clocks;
    const auto left = std::min(offer, next - clock);
    const auto held =
        advance_application(source, peer, result.capture, static_cast<std::uint32_t>(left), mode);
    if (held != 0) {
      result.grouped += held;
      clock += held;
    } else {
      source.application.advance(1);
      peer.application.advance(1);
      result.capture.board_clock = clock;
      source.application.advance_serial_with(peer.application, result.capture.endpoint(), clock);
      ++clock;
    }
  }
  result.capture.trace.resize(result.capture.trace_size);
  return result;
}

void check_paired_application_clocks() {
  const auto scalar = replay_with_posted_route(ApplicationClockRun::scalar);
  require(!scalar.capture.wrong_frame && scalar.capture.frames == expected_frames &&
              scalar.capture.peer_data == false && scalar.capture.peer_data_change > route_write_at,
          "The scalar replay did not deliver the authored samples and posted route");
  std::optional<std::uint64_t> previous_grouping;
  for (const auto mode :
       {ApplicationClockRun::serial_grouped, ApplicationClockRun::application_grouped}) {
    const auto started = std::chrono::steady_clock::now();
    const auto grouped = replay_with_posted_route(mode);
    const std::chrono::duration<double, std::milli> elapsed =
        std::chrono::steady_clock::now() - started;
    require(grouped.grouped > clocks / 4 && grouped.capture.events + grouped.grouped == clocks &&
                grouped.grouped == previous_grouping.value_or(grouped.grouped),
            "The application replay did not group the same quiet serial clocks");
    previous_grouping = grouped.grouped;
    require(!grouped.capture.wrong_frame && grouped.capture.frames == expected_frames &&
                scalar.capture.last_complete == grouped.capture.last_complete &&
                scalar.capture.peer_edges == grouped.capture.peer_edges &&
                grouped.capture.peer_data == false &&
                scalar.capture.peer_data_change == grouped.capture.peer_data_change,
            "The grouped DSP clocks changed serial handoffs");
    require(!scalar.capture.trace_overflow && !grouped.capture.trace_overflow &&
                !scalar.capture.wrong_dma && !grouped.capture.wrong_dma &&
                scalar.capture.dma_words != 0 &&
                scalar.capture.dma_words == grouped.capture.dma_words &&
                scalar.capture.trace == grouped.capture.trace,
            "The grouped interval changed a DMA grant or a linked SPORT pin transition");
    const std::string_view owner = mode == ApplicationClockRun::serial_grouped
                                       ? "scalar DSP clock aging"
                                       : "grouped DSP clock aging";
    std::cout << owner << ": " << elapsed.count() << " ms, " << grouped.grouped
              << " quiet clocks, posted route at " << grouped.capture.peer_data_change << '\n';
  }
}

struct DacComparison {
  lead_a1::PcmPinReference pin_decoder;
  lead_a1::PcmFrameAssembler word_decoder;
  std::optional<lead_a1::PcmOutputFrame> pin_frame;
  std::optional<lead_a1::PcmOutputFrame> word_frame;

  static std::optional<bool> peer(void * /*owner*/, lead_a1::SharcSportLines /*lines*/) noexcept {
    return false;
  }

  static std::optional<lead_a1::SharcApplicationIo::HeldSerialInput>
  held(const void * /*owner*/,
       lead_a1::SharcSportLines /*lines*/,
       lead_a1::PcmReferencePins /*pins*/) noexcept {
    return lead_a1::SharcApplicationIo::HeldSerialInput{.data = false};
  }

  static void bits(void *owner, lead_a1::PcmReferencePins pins, std::uint64_t clock) noexcept {
    auto &capture = *static_cast<DacComparison *>(owner);
    capture.pin_frame = capture.pin_decoder.sample(pins, clock);
  }

  static void
  words(void *owner, const lead_a1::SharcStereoWordEvent &event, std::uint64_t clock) noexcept {
    auto &capture = *static_cast<DacComparison *>(owner);
    switch (event.stage) {
      case lead_a1::SharcStereoWordEvent::Stage::synchronize:
        capture.word_decoder.synchronize_half(event.high);
        break;
      case lead_a1::SharcStereoWordEvent::Stage::start:
        capture.word_frame = capture.word_decoder.begin_half(event.high);
        break;
      case lead_a1::SharcStereoWordEvent::Stage::complete:
        capture.word_decoder.complete_half(event.high,
                                           {.words = event.words, .completed_at = clock});
        break;
      default: std::terminate();
    }
  }
};

void reject_dac_route_change(Transport &source,
                             Transport &peer,
                             DacComparison &capture,
                             std::uint64_t final_clock) {
  constexpr std::uint32_t clock_routes = 0x2430;
  constexpr std::uint32_t reset_clock_routes = 0x252630c2;
  constexpr unsigned int timing_shift = 10;
  constexpr std::uint32_t timing_mask = 31U << timing_shift;
  constexpr std::uint32_t disabled_timing = 30U << timing_shift;
  source.post(clock_routes, (reset_clock_routes & ~timing_mask) | disabled_timing);
  // The write arrives on the fifth CCLK. The new selector can take effect
  // four half-PCLK periods later, which is the ninth serial dispatch.
  const auto first_affected = final_clock + 8;
  for (auto clock = final_clock; clock <= first_affected; ++clock) {
    source.application.advance(1);
    peer.application.advance(1);
    bool refused = false;
    try {
      source.application.advance_serial_with(peer.application,
                                             {.owner = &capture,
                                              .observe = DacComparison::peer,
                                              .observe_dac_word = DacComparison::words},
                                             clock);
    } catch (const std::runtime_error &error) {
      refused = std::string_view(error.what()) ==
                "Unsupported DAC word route from transport 0 SPORT2 and PCG A";
    }
    require(refused == (clock == first_affected),
            "The direct DAC path missed a timed route change");
  }
}

struct SerialDmaCapture {
  struct Completion {
    std::uint64_t tick{};
    lead_a1::SharcMemoryMaster master{};
    lead_a1::SharcMemoryRequest request{};
    std::uint64_t value{};
    bool operator==(const Completion &) const = default;
  };

  std::array<Completion, 512> records{};
  std::uint64_t tick{};
  std::size_t count{};

  lead_a1::SharcMemoryBus::CompletionTrace sink() noexcept {
    return {.owner = this,
            .observe = [](void *owner,
                          lead_a1::SharcMemoryMaster master,
                          const lead_a1::SharcMemoryRequest &request,
                          std::uint64_t value) noexcept {
              auto &capture = *static_cast<SerialDmaCapture *>(owner);
              if (capture.count == capture.records.size()) { std::terminate(); }
              capture.records[capture.count++] = {
                  .tick = capture.tick, .master = master, .request = request, .value = value};
            }};
  }
};

void step_dac_serial(Transport &source,
                     Transport &peer,
                     lead_a1::SharcApplicationIo::SerialPeer sink,
                     std::uint64_t clock) {
  source.application.advance(1);
  peer.application.advance(1);
  source.application.advance_serial_with(peer.application, sink, clock);
}

struct DacAttachment {
  std::uint64_t clock;
  unsigned int phase;
};

void compare_dac_word_delivery(DacAttachment attachment) {
  Transport source;
  Transport peer;
  Transport reference;
  Transport reference_peer;
  SerialDmaCapture dma;
  SerialDmaCapture reference_dma;
  configure_links(source, peer, dma.sink(), true, attachment.phase);
  configure_links(reference, reference_peer, reference_dma.sink(), true, attachment.phase);
  DacComparison capture;
  constexpr std::uint64_t final_clock = 6'400;
  constexpr std::uint32_t max_batch = 32;
  constexpr unsigned int dac_bit_half_period = 8;
  std::uint64_t frames{};
  bool crossed_bit{};
  for (std::uint64_t clock = 0; clock < final_clock;) {
    const bool attached = clock >= attachment.clock;
    const lead_a1::SharcApplicationIo::SerialPeer words{
        .owner = &capture,
        .observe = DacComparison::peer,
        .observe_dac_word = attached ? DacComparison::words : nullptr,
        .held_input = DacComparison::held};
    const lead_a1::SharcApplicationIo::SerialPeer pins{.owner = &capture,
                                                       .observe = DacComparison::peer,
                                                       .observe_dac = attached ? DacComparison::bits
                                                                               : nullptr};
    capture.word_frame.reset();
    dma.tick = clock;
    const auto skipped = attached ? source.application.advance_quiet_application_with(
                                        peer.application,
                                        words,
                                        static_cast<std::uint32_t>(std::min<std::uint64_t>(
                                            max_batch, final_clock - clock)))
                                  : 0U;
    if (skipped == 0) { step_dac_serial(source, peer, words, clock); }
    crossed_bit |=
        skipped > dac_bit_half_period && source.application.scheduled_dac_boundaries() != 0;
    for (auto index = 0U; index < std::max(skipped, 1U); ++index) {
      capture.pin_frame.reset();
      reference_dma.tick = clock + index;
      step_dac_serial(reference, reference_peer, pins, clock + index);
      require(capture.pin_frame == capture.word_frame,
              "Scheduled DAC delivery changed sample bytes or publication time");
      if (capture.word_frame) {
        require(capture.word_frame->high.words != capture.word_frame->low.words,
                "The fixture did not distinguish successive halves");
        ++frames;
      }
    }
    clock += std::max(skipped, 1U);
  }
  require(frames >= 3, "The DAC route did not deliver the authored PCM");
  require(source.application.scheduled_dac_boundaries() > frames,
          "The DAC route did not enter the word calendar");
  require(crossed_bit, "The DAC word calendar did not cross an internal bit deadline");
  require(dma.count != 0 && dma.count == reference_dma.count &&
              std::ranges::equal(std::span(dma.records).first(dma.count),
                                 std::span(reference_dma.records).first(reference_dma.count)),
          "Direct DAC scheduling changed SPORT DMA completions");
  reject_dac_route_change(source, peer, capture, final_clock);
}

constexpr unsigned int tdm_test_count = 64;
constexpr std::uint32_t tdm_test_ram = 0x80000;

struct TdmTestSample {
  unsigned int lane;
  unsigned int slot;
};

std::uint32_t tdm_test_word(bool first, TdmTestSample sample) {
  const auto pattern = first ? stereo_words[sample.lane] : ~stereo_words[sample.lane];
  return pattern ^ sample.slot;
}

void configure_tdm_ports(Transport &transport, bool first) {
  constexpr std::uint32_t sport = 0xc00;
  constexpr std::uint32_t indices = sport + 0x40;
  constexpr std::uint32_t tx_dma32 = 0x021401f0;
  constexpr std::uint32_t rx_dma32 = 0x001401f0;
  constexpr std::uint32_t tdm_ab_12 = 0x800161;
  constexpr auto tx_secondary = sport + 0x1a;
  constexpr auto rx_secondary = sport + 0x1b;
  constexpr auto rx_multichannel = sport + 0x17;
  constexpr unsigned int frame_edge = 4;
  constexpr std::uint32_t slots = 0xfff;
  constexpr unsigned int channels = 4;
  constexpr unsigned int lanes = 2;
  transport.memory.map({.bank = 0,
                        .halfwords = tdm_test_count * channels * 2,
                        .name = "Owned bidirectional TDM RAM"});
  for (auto channel = 0U; channel < channels; ++channel) {
    const auto memory_base = tdm_test_ram + (channel * tdm_test_count);
    const auto index_register = indices + (channel * 4U);
    transport.store(index_register, memory_base);
    transport.store(index_register + 1U, 1);
    transport.store(index_register + 2U, tdm_test_count);
    if (channel >= lanes) { continue; }
    for (auto slot = 0U; slot < tdm_test_count; ++slot) {
      transport.memory.write({.address = memory_base + slot},
                             tdm_test_word(first, {.lane = channel, .slot = slot}));
    }
  }
  transport.store(tx_secondary, frame_edge);
  transport.store(rx_secondary, frame_edge);
  transport.store(sport + 5U, slots);
  transport.store(sport + 9U, slots);
  transport.store(sport + 4U, tdm_ab_12);
  transport.store(rx_multichannel, tdm_ab_12);
  transport.store(sport, tx_dma32);
  transport.store(sport + 1U, rx_dma32);
}

void configure_tdm_route(Transport &transport, bool first) {
  constexpr unsigned int low = 126;
  constexpr unsigned int clock_b = 57;
  constexpr unsigned int frame_b = 59;
  constexpr unsigned int tx_a = 20;
  constexpr unsigned int tx_b = 21;
  constexpr unsigned int data_low = 62;
  constexpr std::uint32_t pin = 0x2460;
  constexpr std::uint32_t enable = 0x2478;
  constexpr std::uint32_t data = 0x2440;
  constexpr std::uint32_t clock_register = 0x2430;
  constexpr std::uint32_t frame_register = 0x2450;
  constexpr std::uint32_t clock_routes = 0x252630c2;
  constexpr std::uint32_t frame_routes = 0x2736b4e3;
  constexpr unsigned int timing_bits = 5;
  constexpr unsigned int data_bits = 6;
  constexpr auto timing_mask = (1U << (2 * timing_bits)) - 1;
  const auto clock = first ? 29U : 2U;
  const auto frame = first ? 29U : 3U;
  const auto input_a = first ? 0U : 8U;
  const auto input_b = input_a + 1U;
  transport.store(
      pin, first ? pin_routes({low, low, clock_b, frame_b}) : pin_routes({tx_a, tx_b, low, low}));
  transport.store(pin + 1U, pin_routes({low, low, low, low}));
  transport.store(pin + 2U,
                  first ? pin_routes({tx_a, tx_b, low, low}) : pin_routes({low, low, low, low}));
  transport.store(enable, first ? enable_routes({0, 0, 1, 1, 0}) : enable_routes({1, 1, 0, 0, 0}));
  transport.store(enable + 1U, first ? enable_routes({0, 0, 0, 1, 1}) : 0U);
  transport.store(enable + 2U, 0);
  transport.store(enable + 3U, 0);
  transport.store(clock_register, (clock_routes & ~timing_mask) | clock | (clock << timing_bits));
  transport.store(frame_register, (frame_routes & ~timing_mask) | frame | (frame << timing_bits));
  // The firmware also selects these pads as data inputs to transmitting or
  // inactive ports. Only SPORT1 reads them in this configuration.
  transport.store(data,
                  (1U << data_bits) | (input_a << (2 * data_bits)) | (input_b << (3 * data_bits)) |
                      (8U << (4 * data_bits)));
  transport.store(data + 1U, 9U | (data_low << data_bits) | (data_low << (2 * data_bits)));
  configure_tdm_ports(transport, first);
}

unsigned int configure_tdm_clock(Transport &source) {
  constexpr auto pcg_b_frame = 0x24c2U;
  constexpr auto pcg_b_clock = 0x24c3U;
  constexpr auto pulse_widths = 0x24c4U;
  constexpr auto synchronizers = 0x24c5U;
  constexpr auto enable_both = 0xc0000000U;
  constexpr auto b_pulse = 1U << 16;
  constexpr auto b_clock_pclk = 4U << 16;
  // Deliver the enable on CCLK 45, after both source levels have advanced.
  // The third PCLK and CLKIN rises then differ by four B bit periods.
  source.store(pcg_b_clock, lead_a1::SharcTdmDividerPhase::pclk_cycles_per_bit);
  source.store(pulse_widths, b_pulse);
  source.store(synchronizers, b_clock_pclk);
  constexpr auto alignment_clocks = 4U;
  constexpr auto four_posted_stores = 48U;
  source.application.advance(alignment_clocks);
  source.store(pcg_b_frame, enable_both | lead_a1::SharcTdmDividerPhase::clkin_cycles_per_frame);
  return four_posted_stores + alignment_clocks;
}

struct TdmPair {
  static constexpr lead_a1::SharcClockRatio ratio{.numerator = 18, .denominator = 1};
  Transport first{ratio};
  Transport second{ratio};
  SerialDmaCapture first_dma;
  SerialDmaCapture second_dma;

  TdmPair() {
    second.application.advance(configure_tdm_clock(first));
    configure_tdm_route(first, true);
    configure_tdm_route(second, false);
    first.application.start_serial_dma(first.control, first.spi, {}, first_dma.sink());
    second.application.start_serial_dma(second.control, second.spi, {}, second_dma.sink());
  }

  void step(lead_a1::SharcApplicationIo::SerialPeer sink, std::uint64_t clock) {
    first_dma.tick = clock;
    second_dma.tick = clock;
    step_dac_serial(first, second, sink, clock);
  }
};

void compare_tdm_word_links() {
  TdmPair candidate;
  TdmPair reference;
  const lead_a1::SharcApplicationIo::SerialPeer words{.owner = nullptr,
                                                      .observe = DacComparison::peer};
  const lead_a1::SharcApplicationIo::SerialPeer pins{
      .owner = nullptr,
      .observe = DacComparison::peer,
      .trace = {.observe = [](void *, const lead_a1::BoardTraceEvent &) noexcept {}}};
  constexpr auto scenario_clocks = 4U * lead_a1::SharcTdmClockPhase::clocks_per_frame;
  constexpr auto slots = 36U;
  for (auto clock = 0U; clock < scenario_clocks; ++clock) {
    candidate.step(words, clock);
    reference.step(pins, clock);
  }
  require(candidate.first.application.scheduled_sport_slots() >= slots &&
              reference.first.application.scheduled_sport_slots() == 0,
          "TDM links did not switch from the pin route on a frame deadline");
  require(candidate.first_dma.records == reference.first_dma.records &&
              candidate.first_dma.count == reference.first_dma.count &&
              candidate.second_dma.records == reference.second_dma.records &&
              candidate.second_dma.count == reference.second_dma.count,
          "TDM word delivery changed ordered and timestamped SRAM DMA effects");
  constexpr auto lanes = 2U;
  for (auto lane = 0U; lane < lanes; ++lane) {
    const auto address = tdm_test_ram + ((lanes + lane) * tdm_test_count);
    for (auto slot = 0U; slot < slots; ++slot) {
      require(candidate.first.memory.read({.address = address + slot}) ==
                      tdm_test_word(false, {.lane = lane, .slot = slot}) &&
                  candidate.second.memory.read({.address = address + slot}) ==
                      tdm_test_word(true, {.lane = lane, .slot = slot}),
              "Incorrect bidirectional TDM words in canonical SHARC SRAM");
    }
  }
  constexpr auto dai_data_register = 0x2440U;
  constexpr auto disconnect_inputs = 0x3efbefbeU;
  candidate.second.post(dai_data_register, disconnect_inputs);
  constexpr auto first_effect = scenario_clocks + 8;
  for (auto clock = scenario_clocks; clock <= first_effect; ++clock) {
    bool refused = false;
    try {
      candidate.step(words, clock);
    } catch (const std::runtime_error &error) {
      refused = std::string_view(error.what()) == "Unsupported SHARC TDM word link";
    }
    require(refused == (clock == first_effect),
            "The TDM word link missed the first effect of a receiver-route change");
  }
}

constexpr std::uint32_t sport01_base = 0xc00;
constexpr std::uint32_t dai_clock_base = 0x2430;
constexpr std::uint32_t dai_frame_base = 0x2450;
constexpr std::uint32_t dai_data_base = 0x2440;
constexpr std::uint32_t dai_pin_base = 0x2460;
constexpr std::uint32_t dai_enable_base = 0x2478;

constexpr std::uint32_t timing_routes(unsigned int source) {
  constexpr unsigned int width = 5;
  constexpr unsigned int low = 30;
  return source | (source << width) | (source << (2 * width)) | (source << (3 * width)) |
         (low << (4 * width)) | (low << (5 * width));
}

void setup_paired_tdm_route(Transport &first, Transport &peer) {
  constexpr unsigned int low = 126;
  constexpr unsigned int clock_b = 57;
  constexpr unsigned int frame_b = 59;
  constexpr unsigned int sport0a = 20;
  constexpr unsigned int sport0b = 21;
  constexpr unsigned int sport0a_enable = 10;
  constexpr unsigned int sport0b_enable = 11;
  first.store(dai_pin_base, pin_routes({low, low, clock_b, frame_b}));
  first.store(dai_pin_base + 2, pin_routes({sport0a, sport0b, low, low}));
  first.store(dai_enable_base, enable_routes({0, 0, 1, 1, 0}));
  first.store(dai_enable_base + 1, enable_routes({0, 0, 0, sport0a_enable, sport0b_enable}));
  peer.store(dai_pin_base, pin_routes({sport0a, sport0b, low, low}));
  peer.store(dai_enable_base, enable_routes({sport0a_enable, sport0b_enable, 0, 0, 0}));
  peer.store(dai_enable_base + 1, 0);
  first.store(dai_data_base, enable_routes({0, 0, 0, 1, 0}));
  peer.store(dai_data_base, enable_routes({0, 0, 8, 9, 0}));
  constexpr unsigned int pcg_b = 29;
  constexpr unsigned int pb03 = 2;
  constexpr unsigned int pb04 = 3;
  first.store(dai_clock_base, timing_routes(pcg_b));
  first.store(dai_frame_base, timing_routes(pcg_b));
  peer.store(dai_clock_base, timing_routes(pb03));
  peer.store(dai_frame_base, timing_routes(pb04));
}

void configure_paired_tdm(Transport &transport, bool dma, std::uint32_t slots) {
  constexpr std::uint32_t control_32 = 31U << 4;
  constexpr std::uint32_t transmit = 1U << 25;
  constexpr std::uint32_t multi_dual = 0x800001;
  constexpr unsigned int slot_count_shift = 5;
  const auto configuration = multi_dual | ((slots - 1) << slot_count_shift);
  constexpr std::uint32_t tdm_edge_frame = 4;
  constexpr std::uint32_t first_multi = sport01_base + 4;
  constexpr std::uint32_t second_multi = sport01_base + 0x17;
  constexpr std::uint32_t first_slots = sport01_base + 5;
  constexpr std::uint32_t second_slots = sport01_base + 9;
  constexpr std::uint32_t first_secondary = sport01_base + 0x1a;
  constexpr std::uint32_t second_secondary = sport01_base + 0x1b;
  constexpr std::uint32_t enable_lane_dma = (1U << 18) | (1U << 20);
  const auto dma_control = dma ? enable_lane_dma : 0U;
  transport.store(sport01_base, control_32 | transmit | dma_control);
  transport.store(sport01_base + 1, control_32 | dma_control);
  for (const auto reg : {first_multi, second_multi}) { transport.store(reg, configuration); }
  for (const auto reg : {first_slots, second_slots}) { transport.store(reg, 1); }
  for (const auto reg : {first_secondary, second_secondary}) {
    transport.store(reg, tdm_edge_frame);
  }
}

struct TdmDmaCapture {
  struct Grant {
    std::uint32_t address{};
    std::uint32_t value{};
    std::uint32_t tick{};
    bool operator==(const Grant &) const = default;
  };

  std::array<Grant, 64> writes{};
  std::array<Grant, 64> reads{};
  std::size_t count{};
  std::size_t read_count{};
  std::uint32_t now{};
  bool invalid{};

  [[nodiscard]] lead_a1::SharcMemoryBus::CompletionTrace completions() {
    return {.owner = this,
            .observe = [](void *context,
                          lead_a1::SharcMemoryMaster master,
                          const lead_a1::SharcMemoryRequest &access,
                          std::uint64_t value) noexcept {
              auto &capture = *static_cast<TdmDmaCapture *>(context);
              const Grant grant{.address = access.access.address,
                                .value = static_cast<std::uint32_t>(value),
                                .tick = capture.now};
              if (master == lead_a1::SharcMemoryMaster::io0) {
                if (access.kind == lead_a1::AccessKind::write &&
                    capture.count < capture.writes.size()) {
                  capture.writes[capture.count++] = grant;
                  return;
                }
                if (access.kind == lead_a1::AccessKind::read &&
                    capture.read_count < capture.reads.size()) {
                  capture.reads[capture.read_count++] = grant;
                  return;
                }
              }
              capture.invalid = true;
            }};
  }
};

constexpr std::array tx_dma_address{0x80010U, 0x80018U};
constexpr std::array rx_dma_address{0x80020U, 0x80028U};
constexpr std::array tx_dma_index{sport01_base + 0x40, sport01_base + 0x44};
constexpr std::array rx_dma_index{sport01_base + 0x48, sport01_base + 0x4c};
constexpr std::array tx_first_dma{0x56792abbU, 0xd3456879U};
constexpr std::array tx_peer_dma{0xd63c8190U, 0x9dd0f518U};

void arm_paired_dma(Transport &transport, std::array<std::uint32_t, 2> words) {
  constexpr std::uint32_t slots = 12;
  constexpr std::uint32_t frames = 8;
  configure_paired_tdm(transport, true, slots);
  constexpr unsigned int halfwords = 100;
  transport.memory.map({.bank = 0, .halfwords = halfwords, .name = "Owned paired DMA words"});
  for (std::size_t lane = 0; lane < words.size(); ++lane) {
    for (std::uint32_t frame = 0; frame < frames; ++frame) {
      transport.memory.write({.address = tx_dma_address[lane] + frame}, words[lane]);
      transport.memory.write({.address = rx_dma_address[lane] + frame}, 0);
    }
    transport.store(tx_dma_index[lane], tx_dma_address[lane]);
    transport.store(rx_dma_index[lane], rx_dma_address[lane]);
    for (const auto index : {tx_dma_index[lane], rx_dma_index[lane]}) {
      transport.store(index + 1, 1);
      transport.store(index + 2, frames);
    }
  }
}

enum class TdmProbeMode : std::uint8_t { wire, direct_windows, buffered };

struct DacCalendarCapture {
  struct Sample {
    lead_a1::PcmOutputFrame frame;
    std::uint64_t tick;
    bool operator==(const Sample &) const = default;
  };

  lead_a1::PcmFrameAssembler dac;
  std::array<Sample, 8> records{};
  std::size_t count{};
  unsigned int direct_halves{};
  bool overflow{};

  [[nodiscard]] std::span<const Sample> samples() const noexcept {
    return std::span(records).first(count);
  }

  void append(std::optional<lead_a1::PcmOutputFrame> frame, std::uint64_t tick) noexcept {
    if (!frame) { return; }
    if (count == records.size()) {
      overflow = true;
      return;
    }
    records[count++] = {.frame = *frame, .tick = tick};
  }
};

void setup_combined_route(Transport &first, Transport &peer) {
  setup_paired_tdm_route(first, peer);
  constexpr unsigned int sport2a = 24;
  constexpr unsigned int sport2b = 25;
  constexpr unsigned int clock_a = 56;
  constexpr unsigned int frame_a = 58;
  constexpr unsigned int pcg_a = 28;
  constexpr unsigned int pcg_b = 29;
  constexpr unsigned int field = 5;
  const auto timing = (timing_routes(pcg_b) & ~(31U << (2 * field))) | (pcg_a << (2 * field));
  first.store(dai_pin_base + 1, pin_routes({sport2a, sport2b, clock_a, frame_a}));
  first.store(dai_enable_base, enable_routes({0, 0, 1, 1, 1}));
  // Both OS transports hold their inter-DSP output buffers enabled.
  first.store(dai_enable_base + 1, enable_routes({1, 1, 1, 1, 1}));
  first.store(dai_clock_base, timing);
  first.store(dai_frame_base, timing);
}

void program_combined_clock(Transport &first, unsigned int dac_phase) {
  constexpr std::uint32_t pcg_a_frame = 0x24c0;
  constexpr std::uint32_t pcg_a_clock = 0x24c1;
  constexpr std::uint32_t pcg_b_frame = 0x24c2;
  constexpr std::uint32_t pcg_b_clock = 0x24c3;
  constexpr std::uint32_t pcg_pulses = 0x24c4;
  constexpr std::uint32_t pcg_sync = 0x24c5;
  constexpr std::uint32_t frames = 0xc0000100U;
  constexpr std::uint32_t tdm_pclk = 0x00040000U;
  constexpr std::uint32_t tdm_frame_pulse = 1U << 16;
  constexpr unsigned int phase_shift = 20;
  first.store(pcg_a_clock, (dac_phase << phase_shift) | 4U);
  first.store(pcg_b_clock, 6U);
  first.store(pcg_pulses, tdm_frame_pulse);
  first.store(pcg_sync, tdm_pclk);
  first.store(pcg_a_frame, frames);
  first.store(pcg_b_frame, frames);
}

void compare_dma_grants(const TdmDmaCapture &wire, const TdmDmaCapture &direct) {
  require(!wire.invalid && !direct.invalid && wire.read_count == direct.read_count &&
              wire.reads == direct.reads && wire.count == direct.count &&
              wire.writes == direct.writes,
          "Combined serial calendar changed an ordered DMA read or write");
}

void configure_mcasp_endpoint(lead_a1::Mcasp &device) {
  constexpr unsigned int size = 4;
  constexpr std::array<std::uint32_t, 6> format{0xffffffff, 0x80f0, 0x600, 0, 0, 0xff};
  constexpr std::array<std::uint32_t, 2> format_bases{0x64, 0xa4};
  for (auto address : format_bases) {
    for (const auto field : format) {
      device.write({.address = address, .size = size}, field);
      address += size;
    }
  }
  constexpr std::uint32_t transmit_pin = 1U << 11;
  constexpr lead_a1::MemoryAccess pin_direction{.address = 0x14, .size = size};
  constexpr lead_a1::MemoryAccess receive_serializer{.address = 0x1a8, .size = size};
  constexpr lead_a1::MemoryAccess transmit_serializer{.address = 0x1ac, .size = size};
  device.write(pin_direction, transmit_pin);
  device.write(receive_serializer, 2);
  device.write(transmit_serializer, 9);
  constexpr std::array<std::uint32_t, 2> fifos{0x1010, 0x1018};
  constexpr std::uint32_t fifo_config = 0x2001;
  constexpr std::uint32_t enable = 1U << 16;
  for (const auto address : fifos) {
    device.write({.address = address, .size = size}, fifo_config);
    device.write({.address = address, .size = size}, fifo_config | enable);
  }
}

constexpr std::uint32_t host_payload = 0xa3456780;
constexpr std::uint32_t dsp_payload = 0x32bb10c0;

struct McaspCalendarCapture {
  lead_a1::Mcasp mcasp;
  lead_a1::McaspPinReference reference;
  std::uint32_t word_starts{};
  std::uint32_t word_ends{};
  std::uint32_t clock_callbacks{};
  std::optional<bool> last_wire_clock;
  bool armed{};

  McaspCalendarCapture() {
    configure_mcasp_endpoint(mcasp);
    std::array<std::uint32_t, 32> words{};
    for (std::uint32_t index = 0; index < words.size(); ++index) {
      words[index] = host_payload + index;
    }
    mcasp.dma_write(words);
  }

  [[nodiscard]] std::optional<bool> wire(lead_a1::SharcSportLines pins) {
    last_wire_clock = pins.clock;
    const auto output = reference.observe(
        mcasp, {.clock = pins.clock, .frame = pins.frame, .receive = pins.data.front()});
    if (pins.clock && pins.frame) { arm(); }
    return output;
  }

  void arm() {
    if (armed) { return; }

    constexpr lead_a1::MemoryAccess rx_control{.address = 0x60, .size = 4};
    constexpr lead_a1::MemoryAccess tx_control{.address = 0xa0, .size = 4};
    constexpr std::uint32_t release_rx = 0x1f;
    constexpr std::uint32_t release_tx = 0x1f00;
    mcasp.write(rx_control, release_rx);
    mcasp.write(tx_control, release_tx);
    armed = true;
  }

  void clock(bool level, bool rising, bool frame_known) {
    require(!armed || mcasp.serial_control_wait().has_value() ||
                mcasp.serial_fifo_service_pending(),
            "The direct McASP endpoint sampled settled ACLKX");
    ++clock_callbacks;
    if (mcasp.serial_fifo_service_pending()) { mcasp.service_serial_fifos(); }
    lead_a1::Mcasp::SerialControlWait elapsed{};
    if (const auto wait = mcasp.serial_control_wait()) {
      if (wait->rising_edges != 0) {
        elapsed.rising_edges = static_cast<unsigned int>(rising);
      } else {
        elapsed.following_samples = 1;
      }
    }
    mcasp.advance_serial_controls(level, elapsed);
    if (frame_known) { arm(); }
  }
};

void setup_mcasp_route(Transport &peer) {
  constexpr unsigned int sport2a = 24;
  constexpr unsigned int low = 126;
  peer.store(dai_pin_base + 1, pin_routes({sport2a, low, low, low}));
  peer.store(dai_enable_base, enable_routes({1, 1, 0, 0, 1}));
  peer.store(dai_data_base + 1, enable_routes({0, 5, 0, 0, 0}));
  constexpr std::uint32_t sport23 = 0x400;
  constexpr std::uint32_t control_32 = 31U << 4;
  constexpr std::uint32_t transmit = 1U << 25;
  constexpr std::uint32_t dma_a = 1U << 18;
  constexpr std::uint32_t tdm_12 = 0x161;
  constexpr std::uint32_t slots = 0xfff;
  constexpr std::uint32_t frame_edge = 4;
  peer.store(sport23, control_32 | dma_a | transmit);
  peer.store(sport23 + 1, control_32 | dma_a);
  constexpr std::array multi{sport23 + 4, sport23 + 0x17};
  constexpr std::array select{sport23 + 5, sport23 + 9};
  constexpr std::array secondary{sport23 + 0x1a, sport23 + 0x1b};
  for (const auto reg : multi) { peer.store(reg, tdm_12); }
  for (const auto reg : select) { peer.store(reg, slots); }
  for (const auto reg : secondary) { peer.store(reg, frame_edge); }

  constexpr std::uint32_t tx_base = 0x80900;
  constexpr std::uint32_t rx_base = 0x80980;
  constexpr std::uint32_t memory_cell = 0x1200;
  constexpr std::uint32_t memory_size = 512;
  constexpr std::uint32_t words = 128;
  peer.memory.map({.bank = 0,
                   .first_halfword = memory_cell,
                   .halfwords = memory_size,
                   .name = "Owned DSP1 McASP words"});
  for (std::uint32_t pos = 0; pos < words; ++pos) {
    peer.memory.write({.address = tx_base + pos}, dsp_payload + pos);
    peer.memory.write({.address = rx_base + pos}, 0);
  }
  constexpr std::uint32_t tx_index = sport23 + 0x40;
  constexpr std::uint32_t rx_index = sport23 + 0x48;
  peer.store(tx_index, tx_base);
  peer.store(rx_index, rx_base);
  for (const auto index : {tx_index, rx_index}) {
    peer.store(index + 1, 1);
    peer.store(index + 2, words);
  }
}

struct FullSerialEndpoints {
  DacCalendarCapture dac;
  lead_a1::PcmPinReference pin_decoder;
  McaspCalendarCapture host;
  bool dac_attached{true};
  bool dac_phase_known{};
  std::uint64_t pad_trace_events{};

  void synchronize_dac(bool high) noexcept {
    dac.dac.synchronize_half(high);
    dac_phase_known = true;
  }

  void attach_dac(const lead_a1::SharcApplicationIo &first, bool direct) {
    if (direct) {
      if (const auto phase = first.dac_partial_phase()) { synchronize_dac(*phase); }
    }
    dac_attached = true;
  }

  static void
  word_dac(void *owner, const lead_a1::SharcStereoWordEvent &event, std::uint64_t tick) noexcept {
    using Stage = lead_a1::SharcStereoWordEvent::Stage;
    auto &endpoint = *static_cast<FullSerialEndpoints *>(owner);
    if (!endpoint.dac_attached) { return; }
    switch (event.stage) {
      case Stage::synchronize: endpoint.synchronize_dac(event.high); break;
      case Stage::start:
        if (endpoint.dac_phase_known) {
          endpoint.dac.append(endpoint.dac.dac.begin_half(event.high), tick);
        } else {
          endpoint.synchronize_dac(event.high);
        }
        break;
      case Stage::complete:
        endpoint.dac.dac.complete_half(event.high, {.words = event.words, .completed_at = tick});
        ++endpoint.dac.direct_halves;
        break;
      default: std::terminate();
    }
  }

  [[nodiscard]] lead_a1::SharcApplicationIo::SerialPeer callbacks(TdmProbeMode mode) {
    const bool direct = mode != TdmProbeMode::wire;
    const auto observe_pins = [](void *owner, const lead_a1::BoardTraceEvent &event) noexcept {
      if (event.kind == lead_a1::BoardTraceKind::sport_pad) {
        ++static_cast<FullSerialEndpoints *>(owner)->pad_trace_events;
      }
    };
    return {.owner = this,
            .observe =
                [](void *owner, lead_a1::SharcSportLines pins) {
                  return static_cast<FullSerialEndpoints *>(owner)->host.wire(pins);
                },
            .observe_dac =
                [](void *owner, lead_a1::PcmReferencePins pins, std::uint64_t tick) noexcept {
                  auto &endpoint = *static_cast<FullSerialEndpoints *>(owner);
                  if (endpoint.dac_attached) {
                    endpoint.dac.append(endpoint.pin_decoder.sample(pins, tick), tick);
                  }
                },
            .observe_dac_word = direct ? word_dac : nullptr,
            .trace = {.owner = this, .observe = observe_pins},
            .word_transport = direct,
            .mcasp_clock =
                [](void *owner, bool level, bool rising, bool frame_known) {
                  static_cast<FullSerialEndpoints *>(owner)->host.clock(level, rising, frame_known);
                },
            .mcasp_word_start =
                [](void *owner, bool first, bool /*frame*/) {
                  auto &host = static_cast<FullSerialEndpoints *>(owner)->host;
                  ++host.word_starts;
                  return host.mcasp.begin_tdm_word(first);
                },
            .mcasp_word_finish =
                [](void *owner, bool /*frame*/, std::optional<std::uint32_t> word) {
                  auto &host = static_cast<FullSerialEndpoints *>(owner)->host;
                  host.mcasp.complete_tdm_word(word);
                  ++host.word_ends;
                },
            .mcasp_quiet =
                [](const void *owner) {
                  const auto &host = static_cast<const FullSerialEndpoints *>(owner)->host;
                  return host.armed && !host.mcasp.serial_control_wait() &&
                         !host.mcasp.serial_fifo_service_pending();
                }};
  }
};

constexpr std::array mcasp_clock_observations{9000U, 9001U, 9005U, 9006U, 9011U, 9012U};

struct FullSerialResult {
  DacCalendarCapture stereo;
  TdmDmaCapture first;
  TdmDmaCapture peer;
  std::vector<std::uint32_t> host_fifo;
  std::uint64_t paired_words{};
  std::uint32_t mcasp_words{};
  std::uint32_t mcasp_clock_callbacks{};
  std::uint32_t mcasp_pin_input{};
  std::array<std::optional<bool>, mcasp_clock_observations.size()> published_clock;
  std::uint32_t second_word_end{};
  unsigned local_transmits{};
  unsigned local_completions{};
  std::array<unsigned, 2> buffered_completions{};
  std::array<unsigned, 2> following_launches{};
  unsigned private_stereo_words{};
  unsigned stereo_starts{};
  bool stereo_inside_exchange{};
  std::array<unsigned, 2> frame_starts{};
  unsigned resumed_slots{};
  bool independent_stereo_deadline{};
  std::uint32_t longest_start{};
  std::uint32_t longest_slice{};
  std::uint32_t quiet_clocks{};
  std::uint32_t single_clock_gaps{};
  std::uint64_t pin_dispatches{};
  std::uint64_t pad_trace_events{};
  bool serial_independent_of_posted_write{};
};

struct SerialSlice {
  std::uint32_t start;
  std::uint32_t length;
};

void record_slice(FullSerialResult &result, SerialSlice slice) {
  const auto [tick, grouped] = slice;
  if (grouped > result.longest_slice) {
    result.longest_start = tick;
    result.longest_slice = grouped;
  }
  result.quiet_clocks += grouped;
  result.single_clock_gaps += static_cast<unsigned int>(grouped == 1);
}

void record_pin_word(FullSerialResult &result,
                     const McaspCalendarCapture &host,
                     std::uint32_t tick) {
  if (host.reference.completed_words() == 2 && result.second_word_end == 0) {
    result.second_word_end = tick;
  }
}

bool staged_launch(const lead_a1::SharcApplicationIo::OwnerSpan &span) {
  return ((span.buffered || span.starts_frame) && span.transmit == 0) ||
         span.stereo_completion == 0 || span.stereo_start == 0;
}

void stage_buffered(Transport &first,
                    Transport &peer,
                    const lead_a1::SharcApplicationIo::SerialPeer &callbacks,
                    FullSerialResult &result,
                    std::uint32_t limit) {
  using Io = lead_a1::SharcApplicationIo;
  const Io::WordPeer host{.owner = callbacks.owner,
                          .mcasp_clock = callbacks.mcasp_clock,
                          .mcasp_quiet = callbacks.mcasp_quiet};
  const auto &mcasp = static_cast<FullSerialEndpoints *>(callbacks.owner)->host.mcasp;
  const auto project = [&] {
    return first.application.owner_spans(peer.application, host, limit, mcasp.buffered_tdm_word());
  };
  if (!result.stereo_inside_exchange) {
    auto buffered = host;
    buffered.buffered_host = [](const void *context, unsigned ahead) {
      return static_cast<const FullSerialEndpoints *>(context)->host.mcasp.buffered_tdm_word(ahead);
    };
    lead_a1::SharcWordExchange exchange;
    const auto plan = first.application.owner_spans(
        peer.application, buffered, limit, mcasp.buffered_tdm_word(), &exchange);
    const auto later = [&](std::optional<std::uint32_t> deadline) {
      return deadline && *deadline >= plan.front().limit && *deadline < exchange.limit();
    };
    result.stereo_inside_exchange =
        later(plan.front().stereo_completion) || later(plan.front().stereo_start);
    require(!plan.back().stereo_start && !plan.back().stereo_completion,
            "The peer cannot publish DSP0 stereo data");
  }
  const auto spans = project();
  for (unsigned int owner = 0; owner < spans.size(); ++owner) {
    auto span = spans[owner];
    if (!staged_launch(span)) { continue; }
    auto &io = owner == 0 ? first.application : peer.application;
    while (io.can_continue_dma()) {
      const auto event = io.next_local_event(span);
      if (event.offset >= span.limit) { break; }
      io.process_local_dma(event, owner);
      result.frame_starts[owner] += static_cast<unsigned>(event.starts_frame);
      result.stereo_starts += static_cast<unsigned>(event.stereo_start);
      result.private_stereo_words += static_cast<unsigned>(event.stereo);
      if (span.buffered && event.kind == Io::LocalEvent::Kind::transmit && event.offset == 0) {
        // Resume after the sender has staged its word, before shared publication.
        span = project()[owner];
        require(span.buffered.has_value(), "The staged launch lost its buffered input");
        ++result.resumed_slots;
      }
      result.buffered_completions[owner] += static_cast<unsigned>(event.buffered.has_value());
      if (event.kind == Io::LocalEvent::Kind::transmit && span.following_transmit == event.offset) {
        ++result.following_launches[owner];
      }
    }
  }
}

void stage_word(Transport &first,
                Transport &peer,
                const lead_a1::SharcApplicationIo::SerialPeer &callbacks,
                FullSerialResult &result) {
  if (!callbacks.word_transport) { return; }
  const lead_a1::SharcApplicationIo::WordPeer host{.owner = callbacks.owner,
                                                   .mcasp_clock = callbacks.mcasp_clock,
                                                   .mcasp_quiet = callbacks.mcasp_quiet};
  const auto spans = first.application.owner_spans(peer.application, host, 1);
  require(spans.front().limit <= spans.back().limit, "Only the first DSP feeds the stereo sink");
  require(!spans.back().stereo_start && !spans.back().stereo_completion,
          "The second owner received a stereo event");
  result.independent_stereo_deadline |= spans.front().stereo_start.has_value();
  const auto &span = spans.front();
  if (span.transmit != 0 && span.completion != 0) { return; }
  // Alternate which owner acts before the shared publication.
  auto &count = span.completion == 0 ? result.local_completions : result.local_transmits;
  const unsigned owner = count % 2;
  auto &io = owner == 0 ? first.application : peer.application;
  const auto event = io.next_local_event(spans[owner]);
  using Kind = lead_a1::SharcApplicationIo::LocalEvent::Kind;
  const auto expected = span.completion == 0 ? Kind::completion : Kind::transmit;
  require(event.offset == 0 && event.kind == expected, "The owner lost its TDM deadline");
  io.process_local_dma(event, owner);
  require(io.transmit_pending() == (expected == Kind::transmit) &&
              io.next_local_event(spans[owner]).offset == spans[owner].limit,
          "The TDM effect must retire once before publication");
  ++count;
}

void publish_slot(Transport &first,
                  Transport &peer,
                  const lead_a1::SharcApplicationIo::SerialPeer &callbacks,
                  FullSerialResult &result,
                  TdmProbeMode mode,
                  SerialSlice slice) {
  if (mode == TdmProbeMode::buffered) {
    stage_buffered(first, peer, callbacks, result, slice.length);
  } else {
    stage_word(first, peer, callbacks, result);
  }
  first.application.advance_serial_with(peer.application, callbacks, slice.start);
  if (mode != TdmProbeMode::buffered) {
    require(!first.application.transmit_pending() && !peer.application.transmit_pending(),
            "TDM publication must consume the staged words exactly once");
  }
}

void advance_full_serial(Transport &first,
                         Transport &peer,
                         FullSerialEndpoints &endpoints,
                         TdmProbeMode mode,
                         FullSerialResult &result,
                         std::optional<std::uint32_t> attach) {
  constexpr std::uint32_t continuous_stop = 18'000;
  constexpr std::uint32_t late_attach_stop = 36'000;
  const auto stop = attach ? late_attach_stop : continuous_stop;
  const auto callbacks = endpoints.callbacks(mode);
  std::size_t observation{};
  for (std::uint32_t tick = 0; tick < stop;) {
    if (attach == tick) { endpoints.attach_dac(first.application, callbacks.word_transport); }
    auto next = attach && *attach > tick ? *attach : stop;
    if (observation < mcasp_clock_observations.size() &&
        tick == mcasp_clock_observations[observation]) {
      result.published_clock[observation++] = callbacks.word_transport
                                                  ? first.application.published_mcasp_clock()
                                                  : endpoints.host.last_wire_clock;
    }
    if (observation < mcasp_clock_observations.size()) {
      next = std::min(next, mcasp_clock_observations[observation]);
    }
    constexpr std::uint32_t past_iop_delivery = 32;
    if (callbacks.word_transport && !result.serial_independent_of_posted_write &&
        next - tick >= past_iop_delivery &&
        first.application.quiet_serial_clocks(peer.application, callbacks, past_iop_delivery) ==
            past_iop_delivery) {
      constexpr std::uint32_t dpi_enable_first_word = 0x1c20;
      peer.post(dpi_enable_first_word, 0);
      require(!peer.application.can_age_with_quiet_serial(past_iop_delivery),
              "The DSP owner did not retain the posted IOP write");
      require(first.application.quiet_serial_clocks(
                  peer.application, callbacks, past_iop_delivery) == past_iop_delivery,
              "The serial owner treated a posted DSP write as a serial deadline");
      result.serial_independent_of_posted_write = true;
    }
    const auto grouped = mode == TdmProbeMode::direct_windows
                             ? first.application.advance_quiet_application_with(
                                   peer.application, callbacks, next - tick)
                             : 0U;
    if (grouped != 0) {
      record_slice(result, {.start = tick, .length = grouped});
      tick += grouped;
      continue;
    }
    result.first.now = result.peer.now = tick;
    first.application.advance(1);
    peer.application.advance(1);
    publish_slot(first, peer, callbacks, result, mode, {.start = tick, .length = stop - tick});
    record_pin_word(result, endpoints.host, tick);
    ++tick;
  }
}

void start_combined_serial(Transport &first,
                           Transport &peer,
                           FullSerialResult &result,
                           unsigned int dac_phase) {
  setup_combined_route(first, peer);
  arm_paired_dma(first, tx_first_dma);
  arm_paired_dma(peer, tx_peer_dma);
  setup_mcasp_route(peer);

  constexpr std::uint32_t sport2_base = 0x400;
  constexpr std::uint32_t first_dac_word = 0x80100;
  configure_stereo_transmitter(first, {.sport_base = sport2_base, .ram = first_dac_word});
  program_combined_clock(first, dac_phase);
  first.application.start_serial_dma(first.control, first.spi, {}, result.first.completions());
  peer.application.start_serial_dma(peer.control, peer.spi, {}, result.peer.completions());
}

void check_live_route_write(bool change_peer) {
  constexpr lead_a1::SharcClockRatio ratio{.numerator = 18};
  Transport first(ratio);
  Transport peer(ratio);
  FullSerialResult result;
  FullSerialEndpoints endpoints;
  start_combined_serial(first, peer, result, 0);
  const auto callbacks = endpoints.callbacks(TdmProbeMode::direct_windows);
  constexpr std::uint32_t stop = 18'000;
  constexpr std::uint32_t interval = 32;
  const auto quiet = [&] {
    return first.application.quiet_serial_clocks(peer.application, callbacks, interval);
  };
  for (std::uint32_t tick = 0; tick < stop; ++tick) {
    first.application.advance(1);
    peer.application.advance(1);
    first.application.advance_serial_with(peer.application, callbacks, tick);
    if (first.application.scheduled_sport_slots() == 0 || quiet() != interval) { continue; }

    // Disrupt either endpoint after the old path has already delivered words.
    constexpr unsigned int low = 126;
    (change_peer ? peer : first).post(dai_pin_base + 1, pin_routes({low, low, low, low}));
    require(quiet() == 0, "The word interval crossed a posted routing change");
    constexpr unsigned int delivery = 12;
    first.application.advance(delivery);
    peer.application.advance(delivery);
    require(quiet() == 0, "Invalid route admitted as a stable word interval");
    try {
      first.application.advance_serial_with(peer.application, callbacks, tick + 1);
    } catch (const std::runtime_error &error) {
      const std::string_view message(error.what());
      require(
          message.contains(change_peer ? "route to McASP changed" : "Unsupported DAC word route"),
          "The invalid word route failed at a different boundary");
      return;
    }
    throw std::runtime_error("An active word route survived a change of source");
  }
  throw std::runtime_error("The word fixture never reached a stable interval");
}

FullSerialResult replay_full_serial(TdmProbeMode mode,
                                    std::optional<std::uint32_t> attach = {},
                                    unsigned int dac_phase = 0) {
  constexpr lead_a1::SharcClockRatio clock_ratio{.numerator = 18};
  Transport first(clock_ratio);
  Transport peer(clock_ratio);
  FullSerialResult result;
  FullSerialEndpoints endpoints;
  endpoints.dac_attached = !attach.has_value();
  start_combined_serial(first, peer, result, dac_phase);
  advance_full_serial(first, peer, endpoints, mode, result, attach);
  require(!endpoints.dac.overflow, "The DAC fixture exceeded its capture limit");
  result.stereo = endpoints.dac;
  result.paired_words = first.application.scheduled_sport_slots();
  result.pin_dispatches = first.application.reference_serial_dispatches();
  result.pad_trace_events = endpoints.pad_trace_events;
  result.mcasp_words = endpoints.host.word_ends;
  result.mcasp_clock_callbacks = endpoints.host.clock_callbacks;
  constexpr lead_a1::MemoryAccess receive_level{.address = 0x101c, .size = 4};
  result.host_fifo.resize(static_cast<std::size_t>(endpoints.host.mcasp.read(receive_level)));
  endpoints.host.mcasp.dma_read(result.host_fifo);
  constexpr lead_a1::MemoryAccess pin_function{.address = 0x10, .size = 4};
  constexpr lead_a1::MemoryAccess pin_direction{.address = 0x14, .size = 4};
  constexpr lead_a1::MemoryAccess pin_input{.address = 0x1c, .size = 4};
  constexpr std::uint32_t aclkx = 1U << 26;
  endpoints.host.mcasp.write(pin_function, aclkx);
  endpoints.host.mcasp.write(pin_direction, 0);
  if (mode != TdmProbeMode::wire) {
    const auto clock = first.application.published_mcasp_clock();
    if (!clock) { throw std::runtime_error("Missing direct ACLKX phase at the ARM read"); }
    endpoints.host.mcasp.publish_aclkx_level(*clock);
  }
  result.mcasp_pin_input = static_cast<std::uint32_t>(endpoints.host.mcasp.read(pin_input));
  return result;
}

void check_full_serial(unsigned int dac_phase) {
  const auto wire = replay_full_serial(TdmProbeMode::wire, {}, dac_phase);
  const auto words = replay_full_serial(TdmProbeMode::direct_windows, {}, dac_phase);
  const auto buffered = replay_full_serial(TdmProbeMode::buffered, {}, dac_phase);
  require(buffered.stereo_inside_exchange, "Direct TDM exchange ended before the stereo event");
  require(buffered.stereo_starts != 0 && buffered.frame_starts[0] != 0 &&
              buffered.frame_starts[1] != 0,
          "Owners must stage both frame launches and the stereo transfer");
  require(buffered.private_stereo_words != 0 && buffered.resumed_slots != 0,
          "The SHARC owners did not retire stereo or resume staged TDM transfers");
  for (unsigned owner = 0; owner < 2; ++owner) {
    require(buffered.buffered_completions[owner] != 0 && buffered.following_launches[owner] != 0,
            "Both owners must process buffered inputs and launch the following slot");
  }
  compare_dma_grants(wire.first, buffered.first);
  compare_dma_grants(wire.peer, buffered.peer);
  require(wire.host_fifo == buffered.host_fifo &&
              std::ranges::equal(wire.stereo.samples(), buffered.stereo.samples()) &&
              wire.published_clock == buffered.published_clock &&
              wire.mcasp_pin_input == buffered.mcasp_pin_input,
          "Buffered TDM delivery changed the host FIFO, stereo output or clock observations");
  // The partial receive is local from the last TX refill through the
  // sample immediately preceding the second complete word.
  constexpr std::uint32_t refill = 5042;
  constexpr std::uint32_t completion = 5417;
  require(std::ranges::contains(wire.peer.reads, refill, &TdmDmaCapture::Grant::tick) &&
              wire.second_word_end == completion && words.longest_start == refill + 1 &&
              words.longest_start + words.longest_slice == completion,
          "The grouped interval must span the private part of the second word");
  constexpr std::uint32_t minimum_grouped_clocks = 12'900;
  require(wire.pin_dispatches != 0 && wire.pad_trace_events != 0 && words.pin_dispatches == 0 &&
              words.pad_trace_events == 0 && words.paired_words != 0 && words.mcasp_words != 0 &&
              words.stereo.direct_halves != 0 && !wire.stereo.samples().empty() &&
              !wire.host_fifo.empty(),
          "The full serial test did not dispatch direct words and longer windows");
  require(words.independent_stereo_deadline, "Stereo output stalled both DSP owners");
  require(words.local_transmits >= 2 && wire.local_transmits == 0,
          "Both SHARC transmit owners must participate in the direct comparison");
  require(words.local_completions >= 2 && wire.local_completions == 0,
          "Both SHARCs must commit received words during direct comparison");
  require(words.quiet_clocks >= minimum_grouped_clocks,
          "Direct serial repeated sample work in a gap between scheduled words");
  require(words.single_clock_gaps != 0,
          "Direct serial did not project any single-clock gaps between owner effects");
  require(words.serial_independent_of_posted_write,
          "The direct fixture did not exercise separate serial and IOP deadlines");
  require(wire.host_fifo == words.host_fifo &&
              std::ranges::equal(wire.stereo.samples(), words.stereo.samples()),
          "The full serial calendar changed the McASP FIFO or timestamped PCM");
  compare_dma_grants(wire.first, words.first);
  compare_dma_grants(wire.peer, words.peer);
  require(wire.mcasp_pin_input == words.mcasp_pin_input &&
              wire.published_clock == words.published_clock &&
              std::ranges::contains(wire.published_clock, std::optional{false}) &&
              std::ranges::contains(wire.published_clock, std::optional{true}),
          "The direct serial phase changed the ARM ACLKX pin read");
  require(words.mcasp_clock_callbacks != 0, "The fixture did not exercise McASP control timing");
  std::cout << "McASP control and FIFO callbacks " << words.mcasp_clock_callbacks << '\n';
  std::cout << "DAC phase " << dac_phase << ", full serial TDM words " << words.paired_words
            << ", McASP words " << words.mcasp_words << ", DAC halves "
            << words.stereo.direct_halves << ", longest slice " << words.longest_slice << " CCLK"
            << ", grouped clocks " << words.quiet_clocks << '\n';
}

void check_dac_attachment() {
  const auto continuous = replay_full_serial(TdmProbeMode::wire).stereo;
  require(!continuous.samples().empty(), "The wire reference did not generate a starter DAC frame");
  const auto &first = continuous.samples().front().frame;
  constexpr std::uint64_t interior_offset = 96;
  const std::array cases{first.high.completed_at - interior_offset,
                         first.low.completed_at - interior_offset,
                         first.low.completed_at,
                         first.low.completed_at + 1,
                         continuous.samples().front().tick};
  for (const auto timestamp : cases) {
    const auto attach = static_cast<std::uint32_t>(timestamp);
    const auto wire = replay_full_serial(TdmProbeMode::wire, attach);
    const auto direct = replay_full_serial(TdmProbeMode::direct_windows, attach);
    require(!wire.stereo.samples().empty() &&
                std::ranges::equal(wire.stereo.samples(), direct.stereo.samples()) &&
                direct.pin_dispatches == 0,
            "Attaching the DAC changed a complete frame or its timestamp");
  }
}

} // namespace

int main() try {
  check_route_delivery();
  check_live_route_write(false);
  check_live_route_write(true);
  for (const auto phase : {0U, 2U}) { check_full_serial(phase); }
  check_dac_attachment();
  Transport source;
  Transport peer;
  configure_links(source, peer);
  Capture capture;
  reject_active_instruction(source, peer, capture);
  for (std::uint64_t clock = 0; clock < clocks; ++clock) {
    source.application.advance(1);
    peer.application.advance(1);
    source.application.advance_serial_with(peer.application, capture.endpoint(), clock);
  }
  // A clock already high at the first callback contributes no rising edge.
  constexpr auto full_peer_edges = clocks / 16U;
  require(capture.peer_edges == full_peer_edges || capture.peer_edges + 1U == full_peer_edges,
          "The linked SPORT lost or added a clock edge");
  require(capture.events == clocks && capture.peer_events == clocks &&
              capture.frames == expected_frames && !capture.wrong_frame,
          "The serial link changed the board clocks or PCM words");
  check_quiet_windows();
  check_paired_application_clocks();
  for (const auto phase : {0U, 2U}) {
    for (const auto attach : {1'027U, 1'031U, 1'079U, 1'253U}) {
      compare_dac_word_delivery({.clock = attach, .phase = phase});
    }
  }
  compare_tdm_word_links();
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
