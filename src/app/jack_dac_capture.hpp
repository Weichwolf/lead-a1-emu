// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <vector>

namespace lead_a1 {

struct PcmOutputFrame;

class JackDacCapture {
public:
  struct Capacity {
    std::size_t frames;
    std::size_t midi_bytes;
  };

  explicit JackDacCapture(const std::filesystem::path &path, Capacity capacity = live_capacity);
  void receive(const PcmOutputFrame &frame) noexcept;
  void receive_midi(std::uint8_t byte) noexcept;
  void flush();

  [[nodiscard]] std::uint64_t frames_written() const noexcept { return frames_written_; }

private:
  static constexpr Capacity live_capacity{.frames = 64, .midi_bytes = 32};

  // Little-endian records contain the last DAC edge and four words in output order.
  struct Record {
    std::uint64_t completed_at;
    std::array<std::uint32_t, 4> words;
  };

  static_assert(sizeof(Record) == sizeof(Record::completed_at) + sizeof(Record::words));

  std::ofstream stream_;
  std::vector<Record> records_;
  std::size_t size_{};
  std::uint64_t frames_written_{};
  std::vector<std::uint8_t> midi_;
  std::size_t midi_size_{};
  bool overflow_{};
};

}
