// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/spi_sharc_bus.hpp"

#include "vi/board/spi_nor_link.hpp"
#include "vi/board/spi_sharc_link.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"
#include "vi/mcu/gpio.hpp"
#include "vi/mcu/spi.hpp"

#include <algorithm>
#include <cstdint>
#include <exception>
#include <ios>
#include <limits>
#include <optional>
#include <span>
#include <sstream>
#include <stdexcept>

namespace lead_a1 {

SpiSharcBus::SpiSharcBus(Spi &master,
                         Gpio &gpio,
                         std::span<const SpiSharcEndpoint> endpoints,
                         SpiNorLink *flash)
    : master_(master), flash_(flash) {
  if (flash_ != nullptr && !flash_->uses(master_)) {
    throw std::invalid_argument("SPI NOR attachment uses a different SPI master");
  }
  if (endpoints.empty()) {
    if (flash_ == nullptr) { throw std::invalid_argument("Empty SPI/SHARC bus"); }
    return;
  }
  const auto common = endpoints.front().wiring;
  if (flash_ != nullptr && (common.clock_pin != 9 || common.mosi_pin != 10)) {
    throw std::invalid_argument("SPI NOR and SHARCs need common SCLK and MOSI pads");
  }
  endpoints_.reserve(endpoints.size());
  for (const auto &endpoint : endpoints) {
    if (endpoint.receiver == nullptr || endpoint.memory == nullptr ||
        endpoint.wiring.clock_pin != common.clock_pin ||
        endpoint.wiring.clock_pull != common.clock_pull ||
        endpoint.wiring.mosi_pin != common.mosi_pin ||
        std::ranges::any_of(endpoints_, [&](const auto &existing) {
          return existing.receiver == endpoint.receiver;
        })) {
      throw std::invalid_argument("Invalid/duplicate SPI/SHARC bus endpoint or shared clock/MOSI");
    }
    endpoints_.push_back(
        Endpoint{.receiver = endpoint.receiver,
                 .memory = endpoint.memory,
                 .link = SpiSharcLink(master, gpio, *endpoint.memory, endpoint.wiring),
                 .held_in_reset = endpoint.held_in_reset});
  }
}

void SpiSharcBus::release_receiver(SharcSpi &receiver) {
  const auto endpoint = std::ranges::find(endpoints_, &receiver, &Endpoint::receiver);
  if (endpoint == endpoints_.end() || !endpoint->held_in_reset) {
    throw std::invalid_argument("SPI/SHARC receiver is not held in reset");
  }
  if (endpoint->link.selected()) {
    std::ostringstream message;
    message << "SPI/SHARC reset release with active select bank=" << endpoint->link.wiring().bank
            << " pin=" << endpoint->link.wiring().select_pin << " core-pc=0x" << std::hex
            << endpoint->memory->pc();
    throw std::runtime_error(message.str());
  }
  receiver.select_character_endpoint(*endpoint->memory, false);
  endpoint->held_in_reset = false;
}

void SpiSharcBus::observe() const {
  // Each runtime observation is serial/FIFO-only. No RAM write, external event
  // or shared owner can run between these validations and publications.
  for (const auto &endpoint : endpoints_) {
    if (!endpoint.held_in_reset) { endpoint.link.check_observe(*endpoint.receiver); }
  }
  if (flash_ != nullptr) { flash_->check_observe(); }
  for (const auto &endpoint : endpoints_) {
    if (!endpoint.held_in_reset) { endpoint.link.observe(*endpoint.receiver); }
  }
  if (flash_ != nullptr) { flash_->observe(); }
}

void SpiSharcBus::observe_character_selects() {
  // GPIO routes are owned by the ARM. Only opening and completing a
  // word need access to the receiving DSP's state.
  if (word_) { check_character_selects(); }
  for (auto &endpoint : endpoints_) {
    if (endpoint.held_in_reset) { continue; }
    const auto selection = endpoint.link.gpio_selection();
    if (!selection) { throw std::runtime_error("Unknown SHARC SPI character selection"); }
    endpoint.routed = *selection;
  }
  if (flash_ != nullptr) { flash_->select_character_endpoint(); }
}

bool SpiSharcBus::has_route() const {
  return std::ranges::any_of(endpoints_, &Endpoint::routed);
}

void SpiSharcBus::check_character_selects() const {
  for (const auto &endpoint : endpoints_) {
    if (!endpoint.held_in_reset && endpoint.link.gpio_selection() != endpoint.routed) {
      throw std::runtime_error(word_ ? "SHARC SPI route changed within a DMA word"
                                     : "SHARC SPI select changed during a character");
    }
  }
  if (flash_ != nullptr && flash_->chip_selected() != flash_->selected()) {
    throw std::runtime_error("N25Q032 select changed during a character");
  }
}

const SpiSharcBus::Endpoint *SpiSharcBus::selected_dsp() const {
  const Endpoint *selected = nullptr;
  for (const auto &endpoint : endpoints_) {
    if (endpoint.held_in_reset || !endpoint.routed) { continue; }
    if (selected != nullptr || (flash_ != nullptr && flash_->selected())) {
      throw std::runtime_error("SPI character selected multiple active slaves");
    }
    selected = &endpoint;
  }
  return selected;
}

void SpiSharcBus::begin_character(SpiCharacter character) {
  check_character_selects();
  if (character.loopback) {
    if (word_) { throw std::runtime_error("SPI loopback interrupted a DSP word"); }
    return;
  }
  const auto *selected = selected_dsp();
  if (selected == nullptr) { return; }
  constexpr unsigned int halfword_bits = 16;
  if (character.bits != halfword_bits || !character.lsb_first || !character.idle_high ||
      !character.rising_sample) {
    throw std::runtime_error(
        "SHARC SPI requires LSB-first halfwords with idle-high clock and rising sampling");
  }
  if (word_) {
    if (!word_->low || word_->receiver != selected->receiver) {
      throw std::logic_error("Invalid SHARC SPI word continuation");
    }
    return;
  }
  selected->receiver->select_character_endpoint(*selected->memory, true);
  word_ = {.receiver = selected->receiver,
           .reply = selected->receiver->begin_word(*selected->memory),
           .low = std::nullopt};
}

std::uint16_t SpiSharcBus::exchange_character(SpiCharacter character) {
  check_character_selects();
  if (character.loopback) { return character.data; }
  if (const auto *selected = selected_dsp()) {
    if (!word_ || word_->receiver != selected->receiver) {
      throw std::logic_error("SHARC SPI character requires a matching word");
    }
    if (!word_->low) {
      word_->low = character.data;
      return static_cast<std::uint16_t>(word_->reply);
    }
    constexpr unsigned halfword_bits = 16;
    const auto value = *word_->low | (std::uint32_t{character.data} << halfword_bits);
    selected->receiver->complete_word(*selected->memory, value);
    selected->receiver->select_character_endpoint(*selected->memory, false);
    const auto reply = static_cast<std::uint16_t>(word_->reply >> halfword_bits);
    word_.reset();
    return reply;
  }
  if (flash_ != nullptr && flash_->selected()) { return flash_->exchange_character(character); }
  return std::numeric_limits<std::uint16_t>::max();
}

SpiInput SpiSharcBus::input(std::optional<bool> miso_pull) const {
  auto result = flash_ != nullptr ? flash_->input() : SpiInput{};
  for (const auto &endpoint : endpoints_) {
    if (endpoint.held_in_reset) { continue; }
    try {
      const auto input = endpoint.link.input(*endpoint.receiver, {});
      result.observed_output = input.observed_output;
      if (input.received) {
        if (result.received && result.received != input.received) {
          throw std::runtime_error("SPI/SHARC MISO contention between actual slave drivers");
        }
        result.received = input.received;
      }
    } catch (const std::exception &error) {
      std::ostringstream message;
      message << "SPI/SHARC bus input select-bank=" << endpoint.link.wiring().bank
              << " select-pin=" << endpoint.link.wiring().select_pin << " core-pc=0x" << std::hex
              << endpoint.memory->pc() << ": " << error.what();
      throw std::runtime_error(message.str());
    }
  }
  if (master_.samples_external_input()) {
    if (!result.received) { result.received = miso_pull; }
    if (!result.observed_output && !endpoints_.empty()) {
      const auto mask = std::uint32_t{1} << endpoints_.front().link.wiring().mosi_pin;
      const auto pins = master_.pins();
      if ((pins.enabled & mask) != 0) { result.observed_output = (pins.high & mask) != 0; }
    }
  }
  return result;
}

}
