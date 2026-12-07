// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/mcu/i2c.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <vector>

namespace lead_a1 {

// AT24CM02-compatible candidate with A2 and write-protect low.
class SerialEeprom {
public:
  static constexpr std::size_t size = std::size_t{256} * 1024;

  SerialEeprom(std::span<const std::byte, size> bytes, std::uint64_t write_cycles)
      : bytes_(bytes.begin(), bytes.end()), write_cycles_(write_cycles) {}

  [[nodiscard]] I2cResponse respond(const I2cTransfer &request, std::uint64_t cycle) {
    commit_ready_page(cycle);
    if (request.address < first_address || request.address > last_address) { return {}; }
    if (page_ && page_->stop_cycle && request.phase == I2cPhase::address) { return {}; }
    switch (request.phase) {
      case I2cPhase::address: begin_address(request); break;
      case I2cPhase::data: return transfer_data(request);
      case I2cPhase::stop:
        if (page_ && !page_->stop_cycle) { page_->stop_cycle = cycle; }
        phase_ = Phase::idle;
        break;
      default: throw std::logic_error("Unknown EEPROM transfer phase");
    }
    return {.accepted = true, .data = {}};
  }

private:
  enum class Phase : std::uint8_t { idle, high_address, low_address, read, write };
  static constexpr std::uint8_t first_address = 0x50;
  static constexpr std::uint8_t last_address = 0x53;
  static constexpr std::size_t page_size = 256;
  static constexpr std::size_t page_mask = page_size - 1;

  struct Page {
    std::size_t start;
    std::array<std::byte, page_size> data{};
    std::optional<std::uint64_t> stop_cycle;
  };

  void commit_ready_page(std::uint64_t cycle) {
    if (!page_ || !page_->stop_cycle || cycle < *page_->stop_cycle ||
        cycle - *page_->stop_cycle < write_cycles_) {
      return;
    }
    std::ranges::copy(page_->data, std::span(bytes_).subspan(page_->start, page_size).begin());
    page_.reset();
  }

  void begin_address(const I2cTransfer &request) {
    if (page_) { throw std::runtime_error("EEPROM write lacks a STOP"); }
    if (request.writing) {
      constexpr std::uint16_t address_bytes = 2;
      if (request.remaining == 0) {
        phase_ = Phase::idle;
      } else {
        if (request.remaining < address_bytes || request.remaining > address_bytes + page_size) {
          throw std::runtime_error("Unsupported EEPROM write length");
        }
        phase_ = Phase::high_address;
      }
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
    write_byte(*request.data);
    return {.accepted = true, .data = {}};
  }

  void write_byte(std::uint8_t byte) {
    if (phase_ == Phase::high_address) {
      address_high_ = byte;
      phase_ = Phase::low_address;
      return;
    }
    if (phase_ == Phase::low_address) {
      constexpr unsigned int bank_shift = 16;
      constexpr unsigned int byte_shift = 8;
      const auto bank = static_cast<std::size_t>(address_ - first_address);
      pointer_ = (bank << bank_shift) | (std::size_t{address_high_} << byte_shift) | byte;
      phase_ = Phase::write;
      return;
    }
    if (phase_ != Phase::write || !pointer_) {
      throw std::runtime_error("Unexpected EEPROM write");
    }
    if (!page_) {
      page_.emplace(Page{.start = *pointer_ & ~page_mask, .data = {}, .stop_cycle = {}});
      std::ranges::copy(std::span(bytes_).subspan(page_->start, page_size), page_->data.begin());
    }
    page_->data[*pointer_ & page_mask] = std::byte{byte};
    pointer_ = page_->start | ((*pointer_ + 1) & page_mask);
  }

  std::vector<std::byte> bytes_;
  std::uint64_t write_cycles_;
  std::optional<std::size_t> pointer_;
  std::optional<Page> page_;
  Phase phase_{Phase::idle};
  std::uint8_t address_{};
  std::uint8_t address_high_{};
};

}
