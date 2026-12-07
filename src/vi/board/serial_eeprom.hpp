// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/mcu/i2c.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>

namespace lead_a1 {

// AT24CM02-compatible read path for the candidate I2C1 wiring, with A2 low.
class SerialEeprom {
public:
  static constexpr std::size_t size = std::size_t{256} * 1024;

  explicit SerialEeprom(std::span<const std::byte, size> bytes) : bytes_(bytes) {}

  [[nodiscard]] I2cResponse respond(const I2cTransfer &request) {
    if (request.address < first_address || request.address > last_address) {
      phase_ = Phase::idle;
      return {};
    }
    switch (request.phase) {
      case I2cPhase::address: begin_address(request); break;
      case I2cPhase::data: return transfer_data(request);
      case I2cPhase::stop: phase_ = Phase::idle; break;
      default: throw std::logic_error("Unknown EEPROM transfer phase");
    }
    return {.accepted = true, .data = {}};
  }

private:
  enum class Phase : std::uint8_t { idle, high_address, low_address, read };
  static constexpr std::uint8_t first_address = 0x50;
  static constexpr std::uint8_t last_address = 0x53;

  void begin_address(const I2cTransfer &request) {
    if (request.writing) {
      if (request.remaining != 2) { throw std::runtime_error("Unsupported EEPROM write"); }
      phase_ = Phase::high_address;
    } else {
      if (!pointer_) { throw std::runtime_error("EEPROM read before word-address selection"); }
      phase_ = Phase::read;
    }
    address_ = request.address;
  }

  [[nodiscard]] I2cResponse transfer_data(const I2cTransfer &request) {
    if (request.address != address_) { throw std::logic_error("Unexpected EEPROM data address"); }
    if (phase_ == Phase::read && !request.writing && pointer_) {
      const auto value = std::to_integer<std::uint8_t>(bytes_[*pointer_]);
      pointer_ = (*pointer_ + 1) % size;
      return {.accepted = true, .data = value};
    }
    if (!request.writing || !request.data) { throw std::logic_error("Unexpected EEPROM data"); }
    select_word_address(*request.data);
    return {.accepted = true, .data = {}};
  }

  void select_word_address(std::uint8_t byte) {
    if (phase_ == Phase::high_address) {
      address_high_ = byte;
      phase_ = Phase::low_address;
      return;
    }
    if (phase_ != Phase::low_address) { throw std::runtime_error("Unsupported EEPROM write"); }
    constexpr unsigned int bank_shift = 16;
    constexpr unsigned int byte_shift = 8;
    const auto bank = static_cast<std::size_t>(address_ - first_address);
    pointer_ = (bank << bank_shift) | (std::size_t{address_high_} << byte_shift) | byte;
    phase_ = Phase::idle;
  }

  std::span<const std::byte, size> bytes_;
  std::optional<std::size_t> pointer_;
  Phase phase_{Phase::idle};
  std::uint8_t address_{};
  std::uint8_t address_high_{};
};

}
