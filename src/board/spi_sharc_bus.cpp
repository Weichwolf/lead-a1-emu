// SPDX-License-Identifier: GPL-3.0-only
#include "board/spi_sharc_bus.hpp"

#include "arm/peripherals/gpio.hpp"
#include "arm/peripherals/spi.hpp"
#include "board/spi_nor_link.hpp"
#include "board/spi_sharc_link.hpp"
#include "sharc/peripherals/sharc_spi.hpp"

#include <algorithm>
#include <cstdint>
#include <exception>
#include <ios>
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
  const auto levels = endpoint->link.lines();
  if (levels.selected) {
    std::ostringstream message;
    message << "SPI/SHARC reset release with active select bank=" << endpoint->link.wiring().bank
            << " pin=" << endpoint->link.wiring().select_pin << " core-pc=0x" << std::hex
            << endpoint->memory->pc();
    throw std::runtime_error(message.str());
  }
  receiver.observe(*endpoint->memory, levels);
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
