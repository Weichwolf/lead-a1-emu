// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/dac_serial.hpp"
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/peripherals/sharc_boot.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"
#include "vi/dsp/peripherals/sharc_spi_port.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <exception>
#include <iostream>
#include <optional>
#include <sharc/core.hpp>
#include <stdexcept>
#include <string_view>

namespace {

constexpr std::uint32_t iop_writer_pc = 0x80000;
constexpr std::uint32_t boot_upload_end = 0x92180;
constexpr std::array<std::uint32_t, 2> stereo_words{0x93ce53b2U, 0x690da590U};
constexpr std::uint64_t clocks = 160000;
constexpr std::uint64_t expected_frames = 155;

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

  Transport() { application.bind_source_clock({.numerator = 4, .denominator = 1}); }

  void store(std::uint32_t address, std::uint32_t value) {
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
    application.advance(12);
  }
};

void configure_stereo_transmitter(Transport &dsp) {
  constexpr unsigned int words = 512;
  constexpr std::uint32_t ram = 0x80000;
  constexpr std::uint32_t sport0a_index = 0xc40;
  constexpr std::uint32_t sport0_control = 0xc00;
  constexpr std::uint32_t stereo_32_tx_ab_dma = 0x031609f1;
  dsp.memory.map({.bank = 0, .halfwords = words * 4, .name = "Owned stereo source"});
  for (unsigned int lane = 0; lane < stereo_words.size(); ++lane) {
    const auto source = ram + (lane * words);
    const auto index = sport0a_index + (lane * 4U);
    for (unsigned int word = 0; word < words; ++word) {
      dsp.memory.write({.address = source + word}, stereo_words[lane]);
    }
    dsp.store(index, source);
    dsp.store(index + 1U, 1);
    dsp.store(index + 2U, words);
  }
  dsp.store(sport0_control, stereo_32_tx_ab_dma);
}

void configure_links(Transport &source, Transport &peer) {
  constexpr unsigned int low = 126;
  constexpr unsigned int high = 127;
  constexpr unsigned int clock_b = 57;
  constexpr unsigned int frame_b = 59;
  constexpr unsigned int sport0a = 20;
  constexpr unsigned int sport0b = 21;
  constexpr std::uint32_t dai_pin_first = 0x2460;
  constexpr std::uint32_t dai_enable_first = 0x2478;
  constexpr unsigned int enable_sport0a = 10;
  constexpr unsigned int enable_sport0b = 11;
  source.store(dai_pin_first, pin_routes({low, low, clock_b, frame_b}));
  source.store(dai_pin_first + 1U, pin_routes({sport0a, sport0b, clock_b, frame_b}));
  // Drive the linked clock/frame pins and the DAC clock/frame pins. The
  // SPORT transmit enable controls whether the two DAC data pins drive.
  source.store(dai_enable_first, enable_routes({0, 0, 1, 1, enable_sport0a}));
  source.store(dai_enable_first + 1U, enable_routes({enable_sport0b, 1, 1, 0, 0}));
  source.store(dai_enable_first + 2U, 0);
  source.store(dai_enable_first + 3U, 0);
  peer.store(dai_pin_first + 1U, pin_routes({high, low, low, low}));
  peer.store(dai_enable_first, enable_routes({0, 0, 0, 0, 1}));
  peer.store(dai_enable_first + 1U, 0);
  peer.store(dai_enable_first + 2U, 0);
  peer.store(dai_enable_first + 3U, 0);

  configure_stereo_transmitter(source);
  constexpr std::uint32_t pcg_b_frame_control = 0x24c2;
  constexpr std::uint32_t pcg_b_clock_control = 0x24c3;
  constexpr std::uint32_t pcg_frame_widths = 0x24c4;
  constexpr std::uint32_t enable_clock_and_frame = 0xc0000000U;
  source.store(pcg_b_clock_control, 4);
  source.store(pcg_frame_widths, 128U << 16U);
  source.store(pcg_b_frame_control, enable_clock_and_frame | 256U);
  source.application.advance(4096);
  require(source.application.serial_clock_running(), "No PCG B wire clock");
  source.application.start_serial_dma(source.control, source.spi, {});
  peer.application.start_serial_dma(peer.control, peer.spi, {});
}

struct Capture {
  lead_a1::DacSerial decoder;
  std::uint64_t events{};
  std::uint64_t peer_events{};
  std::uint64_t peer_edges{};
  std::optional<bool> peer_clock;
  std::uint64_t frames{};
  std::uint64_t last_complete{};
  bool wrong_frame{};
  bool fixed_input{};

  static std::optional<bool> observe(void *owner, lead_a1::SharcSportLines lines) noexcept {
    auto &capture = *static_cast<Capture *>(owner);
    ++capture.peer_events;
    if (capture.peer_clock == false && lines.clock == true) { ++capture.peer_edges; }
    capture.peer_clock = lines.clock;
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
        !capture.decoder.can_repeat_sample(pins)) {
      return {};
    }
    return lead_a1::SharcApplicationIo::HeldSerialInput{.data = false};
  }

  lead_a1::SharcApplicationIo::SerialPeer endpoint() {
    return {.owner = this, .observe = observe, .observe_dac = sample, .held_input = hold};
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
    const auto held =
        batch ? source.application.advance_quiet_serial_with(
                    peer.application, result.capture.endpoint(), static_cast<std::uint32_t>(left))
              : 0;
    if (held != 0) {
      result.grouped += held;
      clock += held;
    } else {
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
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
