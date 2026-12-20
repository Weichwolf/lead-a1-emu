// SPDX-License-Identifier: GPL-3.0-only
#include "offline_midi_workload.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>

namespace lead_a1 {
namespace {

constexpr std::uint8_t note_on = 0x90;
constexpr std::uint8_t note_off = 0x80;
constexpr std::uint8_t control_change = 0xb0;
constexpr std::uint8_t pitch_bend = 0xe0;
constexpr std::uint8_t slot_enable = 115;
constexpr std::uint8_t sustain = 64;
constexpr std::uint8_t modulation = 1;
constexpr std::uint8_t slot_a = 8;
constexpr std::uint8_t full = 127;
constexpr std::uint8_t velocity = 111;
constexpr std::uint64_t slot_frame = 2'048;
constexpr std::uint64_t first_note = slot_frame + 128;
constexpr std::uint64_t short_capture = 8'192;

void add_note(OfflineMidiWorkload &workload,
              std::uint64_t start,
              std::uint64_t end,
              std::uint8_t pitch,
              std::uint8_t channel = 0) {
  workload.messages.push_back(
      {.frame = start, .bytes = {static_cast<std::uint8_t>(note_on | channel), pitch, velocity}});
  workload.messages.push_back(
      {.frame = end, .bytes = {static_cast<std::uint8_t>(note_off | channel), pitch, 0}});
}

OfflineMidiWorkload single_slot(std::string_view name, std::uint64_t frames) {
  return {.name = name,
          .frames = frames,
          .messages = {{.frame = slot_frame, .bytes = {control_change, slot_enable, slot_a}}}};
}

OfflineMidiWorkload four_note() {
  auto workload = single_slot("four-note", short_capture);
  constexpr std::array<std::uint8_t, 4> pitches{60, 64, 67, 72};
  constexpr auto release = first_note + 2'560;
  for (auto pitch : pitches) { add_note(workload, first_note, release, pitch); }
  return workload;
}

OfflineMidiWorkload idle() {
  return {.name = "idle", .frames = short_capture, .messages = {}};
}

OfflineMidiWorkload single() {
  auto workload = single_slot("single", short_capture);
  constexpr std::array<std::uint8_t, 3> pitches{60, 67, 64};
  constexpr std::uint64_t period = 1'792;
  constexpr std::uint64_t held = 1'024;
  auto start = first_note;
  for (auto pitch : pitches) {
    add_note(workload, start, start + held, pitch);
    start += period;
  }
  return workload;
}

OfflineMidiWorkload chords_pedal() {
  constexpr std::uint64_t capture = 12'288;
  constexpr std::uint64_t release = 5'120;
  constexpr std::uint64_t pedal_up = 6'656;
  auto workload = single_slot("chords-pedal", capture);
  workload.messages.push_back({.frame = first_note, .bytes = {control_change, sustain, full}});
  constexpr std::array<std::uint8_t, 6> pitches{48, 52, 55, 60, 64, 67};
  for (auto pitch : pitches) { add_note(workload, first_note, release, pitch); }
  workload.messages.push_back({.frame = pedal_up, .bytes = {control_change, sustain, 0}});
  return workload;
}

void add_multi_notes(OfflineMidiWorkload &workload, std::uint64_t release) {
  // The supplied EEPROM must map the four slots individually to MIDI channels 1–4.
  constexpr std::array<std::uint8_t, 6> pitches{48, 52, 55, 60, 64, 67};
  for (std::uint8_t channel = 0; channel < 4; ++channel) {
    for (auto pitch : pitches) {
      add_note(workload, first_note, release, static_cast<std::uint8_t>(pitch + channel), channel);
    }
  }
}

OfflineMidiWorkload multi_four() {
  constexpr std::uint64_t capture = 12'288;
  constexpr std::uint64_t release = 6'144;
  OfflineMidiWorkload workload{.name = "multi-four", .frames = capture, .messages = {}};
  add_multi_notes(workload, release);
  return workload;
}

OfflineMidiWorkload voice_pressure() {
  constexpr std::uint64_t capture = 12'288;
  constexpr std::uint64_t release = 6'144;
  constexpr std::uint8_t first_pitch = 40;
  constexpr std::uint8_t end_pitch = first_pitch + 32;
  auto workload = single_slot("voice-pressure", capture);
  for (auto pitch = first_pitch; pitch < end_pitch; ++pitch) {
    add_note(workload, first_note, release, pitch);
  }
  return workload;
}

OfflineMidiWorkload midi_stress(bool multi) {
  constexpr std::uint64_t capture = 49'152;
  constexpr std::uint64_t controls_begin = 4'096;
  constexpr std::uint64_t controls_end = 20'480;
  constexpr std::uint64_t release = 22'528;
  constexpr std::uint64_t retrigger = 40'960;
  constexpr std::uint64_t retrigger_end = 45'056;
  constexpr std::uint64_t messages_per_second = 512;
  constexpr std::uint8_t low_pitch = 48;
  constexpr std::uint8_t high_pitch = 60;
  constexpr std::uint8_t middle_bend = 64;
  constexpr std::uint8_t channels = 4;
  auto workload =
      multi ? OfflineMidiWorkload{.name = "multi-midi-stress", .frames = capture, .messages = {}}
            : single_slot("midi-stress", capture);
  if (multi) {
    add_multi_notes(workload, release);
  } else {
    for (auto pitch = low_pitch; pitch < high_pitch; ++pitch) {
      add_note(workload, first_note, release, pitch);
    }
  }
  for (std::uint64_t index = 0;; ++index) {
    const auto at = controls_begin + (index * offline_pcm_rate / messages_per_second);
    if (at >= controls_end) { break; }
    const auto value = static_cast<std::uint8_t>((index * 7) & full);
    const auto channel = static_cast<std::uint8_t>(multi ? (index / 2) % channels : 0);
    if (index % 2 == 0) {
      const auto status = static_cast<std::uint8_t>(control_change | channel);
      workload.messages.push_back({.frame = at, .bytes = {status, modulation, value}});
    } else {
      const auto status = static_cast<std::uint8_t>(pitch_bend | channel);
      workload.messages.push_back({.frame = at, .bytes = {status, value, middle_bend}});
    }
  }
  workload.messages.push_back({.frame = release, .bytes = {pitch_bend, 0, middle_bend}});
  add_note(workload, retrigger, retrigger_end, high_pitch);
  return workload;
}

}

OfflineMidiWorkload offline_midi_workload(std::string_view name) {
  struct Profile {
    std::string_view name;
    OfflineMidiWorkload (*build)();
  };

  constexpr std::array profiles{
      Profile{.name = "idle", .build = idle},
      Profile{.name = "four-note", .build = four_note},
      Profile{.name = "single", .build = single},
      Profile{.name = "chords-pedal", .build = chords_pedal},
      Profile{.name = "multi-four", .build = multi_four},
      Profile{.name = "voice-pressure", .build = voice_pressure},
      Profile{.name = "midi-stress", .build = [] { return midi_stress(false); }},
      Profile{.name = "multi-midi-stress", .build = [] { return midi_stress(true); }}};
  const auto *const profile = std::ranges::find(profiles, name, &Profile::name);
  if (profile == profiles.end()) {
    throw std::invalid_argument("Unknown MIDI workload: " + std::string(name));
  }
  auto workload = profile->build();
  std::ranges::stable_sort(workload.messages, {}, &OfflineMidiMessage::frame);
  return workload;
}

}
