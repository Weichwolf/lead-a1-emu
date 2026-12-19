// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/mcu/spi.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace lead_a1 {

// N25Q032 extended SPI on the TI master's functional CS0, SCLK and data pads.
// The board supplies the attachment, idle CS level, array range and identification bytes.
class SpiNorLink final {
public:
  static constexpr std::size_t capacity = std::size_t{4} * 1024 * 1024;

  SpiNorLink(Spi &master,
             std::span<const std::byte> image,
             std::optional<bool> select_pull,
             std::span<const std::byte> identification = {},
             std::size_t image_address = 0);

  [[nodiscard]] bool selected() const { return state_.selected; }

  [[nodiscard]] bool uses(const Spi &master) const { return &master_ == &master; }

  [[nodiscard]] bool chip_selected() const;
  void select_character_endpoint();
  [[nodiscard]] std::uint16_t exchange_character(SpiCharacter character);
  void check_observe() const;
  void observe();
  [[nodiscard]] SpiInput input() const;

private:
  struct State {
    bool selected{};
    bool clock{};
    unsigned int header_bits{};
    unsigned int output_bit{};
    std::uint32_t header{};
    std::size_t address{};
    std::optional<bool> miso;
  };

  [[nodiscard]] State next_state() const;
  [[nodiscard]] static bool identifying(const State &state);
  [[nodiscard]] static bool data_phase(const State &state);
  void receive_bit(State &next, std::optional<bool> mosi) const;
  void accept_header(State &next) const;
  [[nodiscard]] std::uint8_t exchange_byte(State &next, std::uint8_t outgoing) const;
  void drive_bit(State &next) const;

  Spi &master_;
  std::span<const std::byte> image_;
  std::size_t image_address_;
  std::span<const std::byte> identification_;
  std::optional<bool> select_pull_;
  State state_;
};

}
