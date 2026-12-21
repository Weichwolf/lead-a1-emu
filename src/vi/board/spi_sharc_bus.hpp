// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/spi_sharc_link.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"
#include "vi/mcu/gpio.hpp"
#include "vi/mcu/spi.hpp"

#include <optional>
#include <span>
#include <vector>

namespace lead_a1 {

class SpiNorLink;

struct SpiSharcEndpoint {
  SharcSpi *receiver{};
  SharcMemory *memory{};
  SpiSharcWiring wiring;
  bool held_in_reset{};
};

// Explicit shared SCLK/MOSI/MISO bus; select polarity/pads belong to each endpoint.
// The caller owns devices and event boundaries on one emulation thread. No DMA,
// IRQ, clock progression, boot activation or Nord topology is supplied here.
class SpiSharcBus final {
public:
  SpiSharcBus(Spi &master,
              Gpio &gpio,
              std::span<const SpiSharcEndpoint> endpoints,
              SpiNorLink *flash = nullptr);
  // Publish the initial reset release with select inactive. A failed sample
  // leaves the endpoint held. The caller supplies reset-initialized devices.
  void release_receiver(SharcSpi &receiver);
  // Validate every receiver before publishing any serial/FIFO transition.
  void observe() const;
  void observe_character_selects();
  void check_character_selects() const;

  [[nodiscard]] bool routed(unsigned receiver) const { return endpoints_.at(receiver).routed; }

  [[nodiscard]] bool has_route() const;

  // ARM owns the two character transfers between DSP word publications.
  [[nodiscard]] bool buffered_character(bool completing) const noexcept {
    return word_ && word_->low.has_value() != completing;
  }

  void begin_character(SpiCharacter character);
  [[nodiscard]] std::uint16_t exchange_character(SpiCharacter character);
  // Combine actual MISO drivers only on a consuming master event. Equal drives
  // resolve; conflicting or unknown drives reject. Pull applies only if all HiZ.
  [[nodiscard]] SpiInput input(std::optional<bool> miso_pull) const;

private:
  struct Endpoint {
    SharcSpi *receiver;
    SharcMemory *memory;
    SpiSharcLink link;
    bool held_in_reset;
    bool routed{};
  };

  [[nodiscard]] const Endpoint *selected_dsp() const;

  struct Word {
    SharcSpi *receiver;
    std::uint32_t reply;
    std::optional<std::uint16_t> low;
  };

  std::optional<Word> word_;
  Spi &master_;
  SpiNorLink *flash_;
  std::vector<Endpoint> endpoints_;
};

}
