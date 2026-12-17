// SPDX-License-Identifier: GPL-3.0-only
#include "host/linux/jack/dac_pcm.hpp"
#include "host/linux/jack/endpoint.hpp"
#include "host/linux/jack/midi_output.hpp"
#include "host/linux/jack/midi_timing.hpp"
#include "host/linux/jack/pcm_prefill.hpp"
#include "host/linux/jack/spsc_ring.hpp"
#include "vi/board/audio_clock.hpp"
#include "vi/board/dac_serial.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <span>
#include <stdexcept>

namespace {

void check_output_words() {
  constexpr lead_a1::DacSerialFrame frame{.high = {.words = {0x400000ff, 0x20000000}},
                                          .low = {.words = {0xc000001a, 0x80000000}}};
  constexpr lead_a1::JackPcmFrame expected{0.5F, -0.5F, 0.25F, -1.0F};
  if (lead_a1::dac_pcm(frame) != expected) {
    throw std::runtime_error("DAC channel order or scale");
  }
}

void check_midi_clock() {
  constexpr lead_a1::MidiClockAnchor anchor{.jack_frame = 1'000,
                                            .arm_cycle = 500,
                                            .sample_rate = 48'000,
                                            .arm_cycles_per_second = 456'000'000};
  constexpr std::uint64_t expected_start = 29'000;
  constexpr std::uint64_t expected_byte_cycles = 145'920;
  const auto within_period = lead_a1::midi_timing(anchor, anchor.jack_frame + 3);
  if (!within_period || within_period->start != expected_start ||
      within_period->cycles_per_byte != expected_byte_cycles ||
      lead_a1::midi_timing(anchor, anchor.jack_frame - 1)) {
    throw std::runtime_error("JACK event offset or serial byte cycle differs");
  }
}

void check_midi_output_framing() {
  constexpr std::uint8_t note_on = 0x90;
  constexpr std::uint8_t timing_clock = 0xf8;
  constexpr std::uint8_t sysex_start = 0xf0;
  constexpr std::uint8_t sysex_end = 0xf7;
  constexpr std::array first_note{note_on, std::uint8_t{64}, std::uint8_t{112}};
  constexpr std::array next_note{note_on, std::uint8_t{67}, std::uint8_t{111}};
  constexpr std::array realtime{timing_clock};
  constexpr std::array exclusive{sysex_start, std::uint8_t{17}, sysex_end};
  lead_a1::MidiOutput output;
  const auto send = [&](std::uint8_t byte, std::span<const std::uint8_t> expected = {}) {
    const auto message = output.push(byte);
    if (message.malformed || !std::ranges::equal(message.bytes, expected)) {
      throw std::runtime_error("JACK MIDI output changed packet framing or bytes");
    }
  };
  send(first_note[0]);
  send(first_note[1]);
  send(timing_clock, realtime);
  send(first_note[2], first_note);
  send(next_note[1]);
  send(next_note[2], next_note);
  send(exclusive[0]);
  send(exclusive[1]);
  send(timing_clock, realtime);
  send(exclusive[2], exclusive);
  if (!output.push(next_note[1]).malformed) {
    throw std::runtime_error("System exclusive did not clear running status");
  }
  send(sysex_start);
  for (auto size = 1U; size < lead_a1::jack_midi_packet_capacity; ++size) { send(1); }
  if (!output.push(sysex_end).malformed) {
    throw std::runtime_error("JACK MIDI output accepted an oversized SysEx event");
  }
}

void check_ring_read_space() {
  lead_a1::SpscRing<unsigned int> window(3);
  constexpr std::array first{1U, 2U};
  constexpr std::array second{3U, 4U, 5U};
  unsigned int value{};
  if (window.read_space() != 0 || window.send(first) != first.size() || window.read_space() != 2 ||
      !window.receive(value) || value != 1 || window.send(second) != 2 ||
      window.read_space() != 3 || window.write_space() != 0) {
    throw std::runtime_error("JACK queue reserve differs across wrap");
  }
  constexpr std::array remaining{2U, 3U, 4U};
  for (const auto expected : remaining) {
    if (!window.receive(value) || value != expected) {
      throw std::runtime_error("JACK queue changed a sample after checking reserve");
    }
  }
  if (window.read_space() != 0 || window.receive(value)) {
    throw std::runtime_error("JACK queue reserve retained consumed samples");
  }
}

void check_pcm_prefill() {
  constexpr std::size_t target = 8;
  lead_a1::PcmPrefill start(target);
  if (start.ready(0) || start.ready(target - 1) || !start.ready(target) || !start.ready(0)) {
    throw std::runtime_error("JACK prefill did not retain its playback boundary");
  }
}

void check_fractional_clock() {
  constexpr std::uint64_t clocks_per_frame = 4'608;
  constexpr std::uint64_t first_frame_cycles = 10'340;
  constexpr std::uint64_t frames = 147;
  constexpr std::uint64_t expected_cycles = 1'520'000;
  constexpr std::uint32_t sample_rate = 44'100;
  lead_a1::DspCadence cadence(lead_a1::application_clock(sample_rate));
  std::uint64_t elapsed{};
  for (std::uint64_t frame = 0; frame < frames; ++frame) {
    const auto interval = cadence.advance(clocks_per_frame);
    if (interval < first_frame_cycles || interval > first_frame_cycles + 1) {
      throw std::runtime_error("Invalid 44.1 kHz frame interval");
    }
    elapsed += interval;
  }
  if (elapsed != expected_cycles) { throw std::runtime_error("Fractional board clock drift"); }
}

}

int main() try {
  check_output_words();
  check_midi_clock();
  check_midi_output_framing();
  check_fractional_clock();
  check_ring_read_space();
  check_pcm_prefill();
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
