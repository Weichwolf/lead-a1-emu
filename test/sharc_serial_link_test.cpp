// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/board_trace.hpp"
#include "vi/board/dac_serial.hpp"
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/board/sharc_source_clock.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_boot.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_pcg.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"
#include "vi/dsp/peripherals/sharc_spi_port.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"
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

void configure_stereo_transmitter(Transport &dsp, bool dac_uses_sport2) {
  constexpr unsigned int words = 512;
  constexpr std::uint32_t ram = 0x80000;
  constexpr std::uint32_t sport0a_index = 0xc40;
  constexpr std::uint32_t sport0_control = 0xc00;
  constexpr std::uint32_t sport2_control = 0x400;
  const auto control = dac_uses_sport2 ? sport2_control : sport0_control;
  constexpr std::uint32_t stereo_32_tx_ab_dma = 0x031609f1;
  dsp.memory.map({.bank = 0, .halfwords = words * 4, .name = "Owned stereo source"});
  for (unsigned int lane = 0; lane < stereo_words.size(); ++lane) {
    const auto source = ram + (lane * words);
    const auto index = control + (sport0a_index - sport0_control) + (lane * 4U);
    for (unsigned int word = 0; word < words; ++word) {
      dsp.memory.write({.address = source + word},
                       stereo_words[lane] ^ (dac_uses_sport2 ? word : 0U));
    }
    dsp.store(index, source);
    dsp.store(index + 1U, 1);
    dsp.store(index + 2U, words);
  }
  dsp.store(control, stereo_32_tx_ab_dma);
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

  configure_stereo_transmitter(source, dac_uses_sport2);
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

struct Capture {
  lead_a1::DacSerial decoder;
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

  static void sample(void *owner, lead_a1::DacSerialPins pins, std::uint64_t clock) noexcept {
    auto &capture = *static_cast<Capture *>(owner);
    ++capture.events;
    const auto frame = capture.decoder.sample(pins, clock);
    if (!frame) { return; }
    // 16 core clocks per serial bit, 32 bits per half frame.
    constexpr auto half_frame = std::uint64_t{16} * 32U;
    capture.wrong_frame |=
        frame->high.words != stereo_words || frame->low.words != stereo_words ||
        frame->low.last_edge - frame->high.last_edge != half_frame ||
        (capture.frames != 0 && clock - capture.last_complete != 2U * half_frame);
    capture.last_complete = clock;
    ++capture.frames;
  }

  static std::optional<lead_a1::SharcApplicationIo::HeldSerialInput>
  hold(const void *owner, lead_a1::SharcSportLines lines, lead_a1::DacSerialPins pins) noexcept {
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
  if (mode == ApplicationClockRun::scalar || !source.application.can_age_with_quiet_serial(limit) ||
      !peer.application.can_age_with_quiet_serial(limit)) {
    return 0;
  }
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
  lead_a1::DacSerial pin_decoder;
  lead_a1::DacSerial word_decoder;
  std::optional<lead_a1::DacSerialFrame> pin_frame;
  std::optional<lead_a1::DacSerialFrame> word_frame;

  static std::optional<bool> peer(void * /*owner*/, lead_a1::SharcSportLines /*lines*/) noexcept {
    return false;
  }

  static std::optional<lead_a1::SharcApplicationIo::HeldSerialInput>
  held(const void * /*owner*/,
       lead_a1::SharcSportLines /*lines*/,
       lead_a1::DacSerialPins /*pins*/) noexcept {
    return lead_a1::SharcApplicationIo::HeldSerialInput{.data = false};
  }

  static void bits(void *owner, lead_a1::DacSerialPins pins, std::uint64_t clock) noexcept {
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
        capture.word_decoder.complete_half(event.high, {.words = event.words, .last_edge = clock});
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

} // namespace

int main() try {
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
