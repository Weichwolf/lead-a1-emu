// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/mcu/i2c.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace lead_a1 {

// External-clock, unipolar MAX11604/05-compatible conversions.
class PanelAdc {
public:
  using Inputs = std::array<std::uint32_t, 11>;

  PanelAdc(std::uint32_t reference_mv, Inputs channels_mv)
      : reference_mv_(reference_mv), channels_mv_(channels_mv) {
    constexpr std::uint32_t minimum_reference_mv = 1000;
    if (reference_mv < minimum_reference_mv) {
      throw std::invalid_argument("Panel ADC reference is too low");
    }
  }

  [[nodiscard]] I2cResponse respond(I2cTransfer request) {
    constexpr std::uint8_t address = 0x65;
    if (request.address != address) { return {}; }
    switch (request.phase) {
      case I2cPhase::stop: break;
      case I2cPhase::address:
        if (request.remaining != 1 || (!request.writing && !channel_)) {
          throw std::runtime_error("Unsupported panel ADC transfer length or sequence");
        }
        break;
      case I2cPhase::data:
        if (!request.writing) {
          if (!channel_) { throw std::runtime_error("Panel ADC read has no channel"); }
          return {.accepted = true, .data = convert(*channel_)};
        }
        if (!request.data) { throw std::logic_error("Panel ADC write has no data"); }
        write(*request.data);
        break;
      default: throw std::logic_error("Unknown I2C phase");
    }
    return {.accepted = true, .data = {}};
  }

private:
  void write(std::uint8_t command) {
    constexpr std::uint8_t setup_mask = 0xfe;
    constexpr std::uint8_t external_reference = 0xa8;
    constexpr std::uint8_t channel_mask = 0x1e;
    constexpr std::uint8_t configuration_mask = 0xe1;
    constexpr std::uint8_t single_ended_channel = 0x61;
    if ((command & setup_mask) == external_reference) {
      channel_ = 0;
      return;
    }
    const auto channel = static_cast<std::size_t>((command & channel_mask) >> 1);
    if (!channel_ || (command & configuration_mask) != single_ended_channel ||
        channel >= channels_mv_.size()) {
      throw std::runtime_error("Unsupported panel ADC setup or channel configuration");
    }
    channel_ = channel;
  }

  [[nodiscard]] std::uint8_t convert(std::size_t channel) const {
    constexpr std::uint64_t levels = 256;
    const auto voltage = std::uint64_t{channels_mv_.at(channel)};
    const auto rounded = (voltage * levels + reference_mv_ / 2) / reference_mv_;
    return static_cast<std::uint8_t>(std::min(rounded, levels - 1));
  }

  std::uint32_t reference_mv_;
  Inputs channels_mv_;
  std::optional<std::size_t> channel_;
};

}
