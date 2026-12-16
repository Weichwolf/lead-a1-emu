// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>

namespace lead_a1 {

struct DacSerialFrame;

class JackDacCapture {
public:
  explicit JackDacCapture(const std::filesystem::path &path);
  void receive(const DacSerialFrame &frame) noexcept;
  void receive_midi(std::uint8_t byte) noexcept;
  void flush();

  [[nodiscard]] std::uint64_t frames_written() const noexcept { return frames_written_; }

private:
  // Little-endian records contain the last DAC edge and four words in output order.
  struct Record {
    std::uint64_t last_edge;
    std::array<std::uint32_t, 4> words;
  };

  static_assert(sizeof(Record) == sizeof(Record::last_edge) + sizeof(Record::words));

  std::ofstream stream_;
  std::array<Record, 64> records_{};
  std::size_t size_{};
  std::uint64_t frames_written_{};
  std::array<std::uint8_t, 32> midi_{};
  std::size_t midi_size_{};
  bool overflow_{};
};

}
