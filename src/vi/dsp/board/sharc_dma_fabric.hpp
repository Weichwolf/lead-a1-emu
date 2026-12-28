// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/memory/sharc_dma_arbiter.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_pdap.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace lead_a1 {
class SharcDaiInterrupt;

struct SharcDmaChainState {
  SharcDmaCandidate first;
  unsigned int read_wait{};
  bool operator==(const SharcDmaChainState &) const = default;
};

struct SharcDmaFabricState {
  SharcMemoryBusState memory_bus;
  SharcDmaArbiterState arbiter;
  std::optional<SharcDmaChainState> chain{std::nullopt};
  bool operator==(const SharcDmaFabricState &) const = default;
};

// The SHARC owner delivers DMA grants and word publications in timestamp order.
class SharcDmaFabric {
public:
  SharcDmaFabric(SharcControl &control,
                 SharcMemory &memory,
                 SharcSpi &spi,
                 SharcPdap &pdap,
                 std::span<SharcSport *const> sports,
                 SharcDmaFabricState initial,
                 SharcDaiInterrupt *dai_interrupt = nullptr);
  [[nodiscard]] SharcDmaFabricState snapshot() const;

  [[nodiscard]] SharcMemoryBus &memory_bus() { return bus_; }

  // Expose the possible SRAM request before a local clock. Selection
  // and descriptor publication can also proceed without a memory access.
  // Competing masters and retry state require ordinary owner service.
  struct LocalGrant {
    std::optional<SharcMemoryRequest> word;
  };

  [[nodiscard]] std::optional<LocalGrant> local_grant() const;
  void deliver_event();
  // The owner holds external inputs constant. Age only up to the next
  // RAM grant, descriptor event or producer selection. A queued word may
  // enter the pending slot before its first eligible grant.
  [[nodiscard]] std::uint64_t quiet_prefix(std::uint64_t limit) const;
  [[nodiscard]] bool can_advance_idle(std::uint64_t clocks) const;
  [[nodiscard]] bool advance_idle(std::uint64_t clocks);
  void retry(); // Actual retained failed grant, with no extra clock or selection.

private:
  friend class SharcPlaybackDma;

  struct IdleSpan {
    std::uint64_t clocks{};
    bool select_after{};
  };

  [[nodiscard]] IdleSpan idle_span(std::uint64_t limit) const;
  static constexpr std::size_t candidate_capacity = 18;
  [[nodiscard]] std::size_t candidates(std::span<SharcDmaCandidate> output) const;
  [[nodiscard]] SharcSportDma *sport_dma(const SharcDmaCandidate &candidate) const;
  void validate_chain(const SharcDmaFabricState &initial, const SharcDmaChainState &chain) const;
  void select();
  void submit();
  [[nodiscard]] bool grant_selected();
  void service(const SharcDmaCandidate &candidate);
  void service_chain(SharcDmaChainState &chain, SharcSportDma &dma);
  void idle() const;
  SharcControl &control_;
  SharcMemory &memory_;
  SharcSpi &spi_;
  SharcPdap &pdap_;
  SharcDaiInterrupt *dai_interrupt_;
  std::array<SharcSport *, 8> sports_{};
  SharcMemoryBus bus_;
  SharcDmaArbiter arbiter_;
  std::optional<SharcDmaChainState> chain_;
};
}
