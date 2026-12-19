// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/spi_nor_link.hpp"

#include "vi/mcu/spi.hpp"

#include <cstddef>
#include <cstdint>
#include <ios>
#include <limits>
#include <optional>
#include <span>
#include <sstream>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint16_t cs0 = 1;
constexpr std::uint16_t sclk = 0x200;
constexpr std::uint16_t dq0 = 0x400;
constexpr unsigned int byte_bits = 8;
constexpr unsigned int header_length = 32;
constexpr unsigned int read_command = 0x03;
constexpr unsigned int read_id_command = 0x9f;
constexpr std::size_t max_id_bytes = 20;
constexpr std::uint32_t address_mask = 0xffffff;

std::optional<bool> level(SpiPins pins, std::uint16_t mask) {
  if ((pins.enabled & mask) == 0) { return {}; }
  return (pins.high & mask) != 0;
}

}

SpiNorLink::SpiNorLink(Spi &master,
                       std::span<const std::byte> image,
                       std::optional<bool> select_pull,
                       std::span<const std::byte> identification,
                       std::size_t image_address)
    : master_(master),
      image_(image),
      image_address_(image_address),
      identification_(identification),
      select_pull_(select_pull) {
  if ((master.state().chip_selects & cs0) == 0) {
    throw std::invalid_argument("N25Q032 needs SPI CS0");
  }
  if (image_address >= capacity || image.size() > capacity - image_address) {
    throw std::invalid_argument("N25Q032 image lies outside the 4 MiB array");
  }
  if (identification.size() > max_id_bytes) {
    throw std::invalid_argument("N25Q032 READ ID accepts at most 20 identification bytes");
  }
}

bool SpiNorLink::identifying(const State &state) {
  return state.header_bits == byte_bits && state.header == read_id_command;
}

bool SpiNorLink::data_phase(const State &state) {
  return state.header_bits == header_length || identifying(state);
}

void SpiNorLink::receive_bit(State &next, std::optional<bool> mosi) const {
  if (!mosi) { throw std::runtime_error("Unknown N25Q032 command/address input on DQ0"); }
  next.header = (next.header << 1) | static_cast<std::uint32_t>(*mosi);
  ++next.header_bits;
  accept_header(next);
}

void SpiNorLink::accept_header(State &next) const {
  if (identifying(next) && identification_.empty()) {
    throw std::runtime_error("N25Q032 READ ID requires explicit identification bytes");
  }
  if (next.header_bits == byte_bits && next.header == read_command && image_.empty()) {
    throw std::runtime_error("N25Q032 READ requires a flash image");
  }
  if (next.header_bits == byte_bits && next.header != read_command && !identifying(next)) {
    std::ostringstream message;
    message << "Unsupported N25Q032 command 0x" << std::hex << next.header;
    throw std::runtime_error(message.str());
  }
  if (next.header_bits == header_length) { next.address = next.header & address_mask; }
}

void SpiNorLink::drive_bit(State &next) const {
  const bool id = identifying(next);
  const auto data = id ? identification_ : image_;
  const auto base = id ? 0 : image_address_;
  if (next.address < base || next.address - base >= data.size()) {
    // The master can deassert CS after the last supplied byte. Report an
    // unavailable byte only if another data bit is sampled.
    next.miso.reset();
    return;
  }
  const auto byte = std::to_integer<unsigned int>(data[next.address - base]);
  const auto shift = byte_bits - next.output_bit - 1;
  next.miso = ((byte >> shift) & 1) != 0;
  ++next.output_bit;
  if (next.output_bit == byte_bits) {
    next.output_bit = 0;
    ++next.address;
  }
}

SpiNorLink::State SpiNorLink::next_state() const {
  master_.check_external_event();
  const auto pins = master_.pins();
  const auto driven_select = level(pins, cs0);
  const auto select = driven_select ? driven_select : select_pull_;
  if (!select) { throw std::runtime_error("Undriven N25Q032 CS0"); }
  if (*select) { return {}; }
  const auto clock = level(pins, sclk);
  if (!clock) { throw std::runtime_error("Undriven N25Q032 SCLK while selected"); }
  if (!state_.selected) { return {.selected = true, .clock = *clock, .miso = {}}; }
  auto next = state_;
  if (*clock == next.clock) { return next; }
  next.clock = *clock;
  if (*clock && !data_phase(next)) { receive_bit(next, level(pins, dq0)); }
  if (!*clock && data_phase(next)) { drive_bit(next); }
  return next;
}

bool SpiNorLink::chip_selected() const {
  master_.check_external_event();
  const auto drive = level(master_.pins(), cs0);
  const auto selected_level = drive ? drive : select_pull_;
  if (!selected_level) { throw std::runtime_error("Undriven N25Q032 CS0"); }
  return !*selected_level;
}

void SpiNorLink::select_character_endpoint() {
  const auto selected = chip_selected();
  if (selected != state_.selected) { state_ = {.selected = selected, .miso = {}}; }
}

std::uint8_t SpiNorLink::exchange_byte(State &next, std::uint8_t outgoing) const {
  if (!data_phase(next)) {
    next.header = (next.header << byte_bits) | outgoing;
    next.header_bits += byte_bits;
    accept_header(next);
    return std::numeric_limits<std::uint8_t>::max();
  }
  const bool id = identifying(next);
  const auto data = id ? identification_ : image_;
  const auto base = id ? 0 : image_address_;
  if (next.address < base || next.address - base >= data.size()) {
    throw std::runtime_error("N25Q032 read lies outside the supplied bytes");
  }
  const auto value = std::to_integer<std::uint8_t>(data[next.address - base]);
  ++next.address;
  return value;
}

std::uint16_t SpiNorLink::exchange_character(SpiCharacter character) {
  if (!state_.selected || character.lsb_first || !character.rising_sample ||
      (character.bits != byte_bits && character.bits != 2 * byte_bits)) {
    throw std::runtime_error("N25Q032 requires MSB-first SPI bytes with rising sampling");
  }
  auto next = state_;
  std::uint32_t response = 0;
  for (auto left = character.bits; left != 0; left -= byte_bits) {
    const auto outgoing = static_cast<std::uint8_t>(character.data >> (left - byte_bits));
    response = (response << byte_bits) | exchange_byte(next, outgoing);
  }
  state_ = next;
  return static_cast<std::uint16_t>(response);
}

void SpiNorLink::check_observe() const {
  static_cast<void>(next_state());
}

void SpiNorLink::observe() {
  state_ = next_state();
}

SpiInput SpiNorLink::input() const {
  const auto sample = next_state();
  if (sample.selected != state_.selected || sample.clock != state_.clock) {
    throw std::logic_error("SPI NOR input before current select/clock observation");
  }
  if (!master_.samples_external_input()) { return {}; }
  if (!state_.miso && data_phase(state_)) {
    const bool id = identifying(state_);
    std::ostringstream message;
    message << "N25Q032 " << (id ? "READ ID beyond captured byte 0x" : "read outside capture at 0x")
            << std::hex << state_.address;
    throw std::runtime_error(message.str());
  }
  return {.received = state_.miso, .observed_output = level(master_.pins(), dq0)};
}

}
