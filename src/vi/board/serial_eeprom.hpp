// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/mcu/i2c.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <vector>

namespace lead_a1 {

struct EepromInput {
  // The board owner publishes completed pages outside real-time callbacks.
  struct Publication {
    void *owner{};
    void (*write)(void *, std::span<const std::byte>){};
  };

  std::span<const std::byte> bytes;
  Publication publication{};
};

// AT24CM02-compatible candidate with A2 and write-protect low.
class SerialEeprom {
public:
  static constexpr std::size_t size = std::size_t{256} * 1024;

  SerialEeprom(std::span<const std::byte, size> bytes, std::uint64_t write_cycles)
      : bytes_(bytes.begin(), bytes.end()), write_cycles_(write_cycles) {}

  [[nodiscard]] I2cResponse respond(const I2cTransfer &request, std::uint64_t cycle) {
    if (request.address < first_address || request.address > last_address) { return {}; }
    if (write_completion() && request.phase == I2cPhase::address) { return {}; }
    switch (request.phase) {
      case I2cPhase::address: begin_address(request); break;
      case I2cPhase::data: return transfer_data(request);
      case I2cPhase::stop:
        if (page_ && !page_->completion) {
          if (cycle > std::numeric_limits<std::uint64_t>::max() - write_cycles_) {
            throw std::overflow_error("EEPROM write completion exceeds the board time range");
          }
          page_->completion = cycle + write_cycles_;
        }
        phase_ = Phase::idle;
        break;
      default: throw std::logic_error("Unknown EEPROM transfer phase");
    }
    return {.accepted = true, .data = {}};
  }

  [[nodiscard]] std::optional<std::uint64_t> write_completion() const noexcept {
    return page_ ? page_->completion : std::nullopt;
  }

  void complete_write(std::uint64_t cycle) {
    if (!page_ || page_->completion != cycle) {
      throw std::logic_error("EEPROM completion requires its scheduled page write");
    }
    std::ranges::copy(page_->data, std::span(bytes_).subspan(page_->start, page_size).begin());
    page_.reset();
  }

  [[nodiscard]] std::span<const std::byte> image() const noexcept { return bytes_; }

private:
  enum class Phase : std::uint8_t { idle, high_address, low_address, read, write };
  static constexpr std::uint8_t first_address = 0x50;
  static constexpr std::uint8_t last_address = 0x53;
  static constexpr std::size_t page_size = 256;
  static constexpr std::size_t page_mask = page_size - 1;

  struct Page {
    std::size_t start;
    std::array<std::byte, page_size> data{};
    std::optional<std::uint64_t> completion;
  };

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
      page_.emplace(Page{.start = *pointer_ & ~page_mask, .data = {}, .completion = {}});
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
