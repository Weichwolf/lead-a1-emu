// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/mcu/mcasp.hpp"

#include <cstdint>
#include <optional>
#include <stdexcept>

namespace lead_a1 {

struct McaspSerialLines {
  std::optional<bool> clock;
  std::optional<bool> frame;
  std::optional<bool> receive;
};

// Test adapter for comparing the independent pin source with direct word transfers.
struct McaspPinReference {
  [[nodiscard]] unsigned completed_words() const noexcept { return completed_words_; }

  struct StableOutput {
    std::optional<bool> data;
  };

  [[nodiscard]] std::optional<StableOutput>
  stable_serial_output(const Mcasp &device, McaspSerialLines lines) const noexcept {
    if (device.pending_ || lines.clock != device.clock_ || lines.frame != frame_ ||
        device.serial_control_wait() || (lines.clock && device.serial_fifo_service_pending())) {
      return {};
    }
    if (device.tdm_released() && (!lines.clock || !lines.frame)) { return {}; }
    return StableOutput{.data = output(device)};
  }

  static void sample_aclkx(Mcasp &device, bool level) {
    if (device.serial_fifo_service_pending()) { device.service_serial_fifos(); }
    Mcasp::SerialControlWait elapsed{};
    if (const auto wait = device.serial_control_wait()) {
      if (wait->rising_edges != 0) {
        elapsed.rising_edges = static_cast<unsigned>(device.clock_ == false && level);
      } else {
        elapsed.following_samples = 1;
      }
    }
    device.advance_serial_controls(level, elapsed);
  }

  [[nodiscard]] std::optional<bool> observe(Mcasp &device, McaspSerialLines lines) {
    const auto previous = device.clock_;
    if (lines.clock) {
      sample_aclkx(device, *lines.clock);
    } else {
      device.clock_.reset();
    }
    const bool start = frame_ == false && lines.frame == true;
    frame_ = lines.frame;
    if (!device.tdm_released()) {
      bit_ = 0;
      output_ = false;
      return {};
    }
    if (!lines.clock || !lines.frame) {
      throw std::runtime_error("Unresolved McASP TDM timing pins");
    }
    const bool rising = previous == false && *lines.clock;
    if (start || (device.tdm_.active && rising && bit_ == 0 && !device.tdm_.word_started)) {
      static_cast<void>(device.begin_tdm_word(start));
      received_ = 0;
    }
    constexpr unsigned word_bits = 32;
    if (device.tdm_.active && previous == true && !*lines.clock) {
      if (device.receives_current_slot()) {
        if (!lines.receive) { throw std::runtime_error("Unresolved McASP TDM receive bit"); }
        received_ = (received_ << 1) | static_cast<std::uint32_t>(*lines.receive);
      }
      if (++bit_ == word_bits) {
        device.complete_tdm_word(received_);
        ++completed_words_;
        bit_ = 0;
        if (!device.tdm_.active) { output_ = false; }
      }
    } else if (device.tdm_.active && rising) {
      output_ = ((device.tdm_.transmit_word >> (word_bits - 1 - bit_)) & 1U) != 0;
    }
    return output(device);
  }

private:
  [[nodiscard]] std::optional<bool> output(const Mcasp &device) const noexcept {
    constexpr unsigned transmit_frame = 0x1000;
    return (device.latched_control_ & transmit_frame) != 0 ? std::optional{output_} : std::nullopt;
  }

  std::optional<bool> frame_;
  std::uint32_t received_{};
  unsigned bit_{};
  unsigned completed_words_{};
  bool output_{};
};
}
