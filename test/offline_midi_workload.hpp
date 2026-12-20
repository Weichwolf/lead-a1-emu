// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace lead_a1 {

inline constexpr std::uint32_t offline_pcm_rate = 48'000;

struct OfflineMidiMessage {
  std::uint64_t frame;
  std::array<std::uint8_t, 3> bytes;
};

struct OfflineMidiWorkload {
  std::string_view name;
  std::uint64_t frames;
  std::vector<OfflineMidiMessage> messages;
};

[[nodiscard]] OfflineMidiWorkload offline_midi_workload(std::string_view name);

}
