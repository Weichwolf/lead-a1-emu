// SPDX-License-Identifier: GPL-3.0-only
#include "pcm_pin_reference.hpp"
#include "vi/board/pcm_output.hpp"

#include <array>
#include <cstdint>
#include <exception>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <vector>

namespace {
using lead_a1::PcmOutputFrame;
using lead_a1::PcmPinReference;
constexpr unsigned int word_bits = 32;

class Wire {
public:
  void cycles(bool phase, std::array<std::uint32_t, 2> words, unsigned int count = word_bits) {
    for (unsigned int bit = 0; bit < count; ++bit) {
      const auto mask = 0x80000000U >> (bit % word_bits);
      const auto output =
          std::array{std::optional{(words[0] & mask) != 0}, std::optional{(words[1] & mask) != 0}};
      if (device_.sample({.clock = false, .frame = phase, .data = {}}, ++tick_)) {
        throw std::runtime_error("DAC sampled a falling edge");
      }
      if (auto frame = device_.sample({.clock = true, .frame = phase, .data = output}, ++tick_)) {
        frames_.push_back(*frame);
      }
    }
  }

  void disconnect() {
    if (device_.sample({.clock = {}, .frame = {}, .data = {}}, ++tick_)) {
      throw std::runtime_error("DAC closed a frame without a clock");
    }
  }

  [[nodiscard]] const std::vector<PcmOutputFrame> &frames() const noexcept { return frames_; }

private:
  std::vector<PcmOutputFrame> frames_;
  PcmPinReference device_;
  std::uint64_t tick_{};
};

void exact_frame() {
  Wire wire;
  constexpr std::array high{0x80000121U, 0x02ab0004U};
  constexpr std::array low{0x76543210U, 0xfe000080U};
  wire.cycles(false, {}, 4);
  wire.cycles(true, high);
  wire.cycles(false, low);
  wire.cycles(true, {}, 1);
  const PcmOutputFrame expected{.high = {.words = high, .completed_at = 72},
                                .low = {.words = low, .completed_at = 136}};
  if (wire.frames() != std::vector{expected}) {
    throw std::runtime_error("DAC wire frame differed");
  }
}

void reject_incomplete_frame() {
  Wire wire;
  const auto require_empty = [&] {
    if (!wire.frames().empty()) { throw std::runtime_error("DAC accepted a partial frame"); }
  };
  wire.cycles(false, {}, 1);
  wire.cycles(true, {}, word_bits - 1);
  wire.cycles(false, {});
  wire.cycles(true, {}, word_bits + 1);
  wire.cycles(false, {});
  require_empty();
  wire.cycles(true, {});
  wire.disconnect();
  wire.cycles(false, {});
  wire.cycles(true, {});
  wire.cycles(false, {});
  require_empty();
  wire.cycles(true, {}, 1);
  if (wire.frames().size() != 1) { throw std::runtime_error("DAC did not resynchronize"); }
}

}

int main() try {
  exact_frame();
  reject_incomplete_frame();
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
