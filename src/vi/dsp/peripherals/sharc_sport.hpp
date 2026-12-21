// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/peripherals/sharc_power.hpp"
#include "vi/dsp/peripherals/sharc_sport_dma.hpp"
#include "vi/memory.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <span>

namespace lead_a1 {

namespace sport_detail {
struct Action;
}

enum class SharcSportChannel : std::uint8_t { a, b };

struct SharcSportLines {
  std::optional<bool> clock{std::nullopt};
  std::optional<bool> frame{std::nullopt};
  std::array<std::optional<bool>, 2> data{};
  bool operator==(const SharcSportLines &) const = default;
};

struct SharcSportSignals {
  // Separate data and output-enable knowledge. Unknown is not a pull level.
  std::array<std::optional<bool>, 2> data{};
  std::array<std::optional<bool>, 2> enable{};
  bool operator==(const SharcSportSignals &) const = default;
};

struct SharcStereoWordEvent {
  enum class Stage : std::uint8_t { synchronize, start, complete };
  Stage stage;
  bool high;
  std::array<std::uint32_t, 2> words{};
};

struct SharcTdmWordMode {
  unsigned int slots;
  unsigned int channels;
  bool transmitting;
  bool rising_sample;
};

using SharcTdmWords = std::array<std::optional<std::uint32_t>, 2>;

struct SharcSportState {
  // HWR B-4..9 family reset reference, not identified Nord board reset pins.
  std::array<std::uint32_t, 3> control{}; // SPCTL,SPCTLN,SPMCTL raw RW bits.
  std::array<std::array<std::uint32_t, 3>, 3> sampled{};
  std::uint32_t divisor{};
  std::array<std::uint32_t, 4> select{};
  std::array<std::uint32_t, 4> compand{};
  std::array<std::array<std::uint32_t, 4>, 2> sampled_select{};
  std::array<std::array<std::uint32_t, 4>, 2> sampled_compand{};
  std::uint32_t error_control{};
  std::array<unsigned int, 2> flush{};
  std::array<std::uint32_t, 2> status{}; // One-PCLK DMA status reference.
  SharcSportLines lines{};
  SharcSportSignals signals{};
  bool core_interrupt{};
  bool frame_edge{};
  bool frame_active{};
  bool word_active{};
  bool word_selected{};
  std::optional<unsigned int> pending_frame{std::nullopt};
  unsigned int slot{};
  unsigned int bit{}; // Number of sampled bits in the current word.
  std::array<std::uint32_t, 2> shift{};
  bool operator==(const SharcSportState &) const = default;
};

struct SharcSportSnapshot {
  SharcSportState serial{};
  std::array<SharcSportDmaState, 2> dma{};
  bool operator==(const SharcSportSnapshot &) const = default;
};

// Native SPORT control and external-clock linear standard/TDM reference.
// Canonical word offsets0..12: control,secondary,multichannel,divisor,
// CS0..3,CCS0..3,error;16..23 DMA A/B;24..27 TXA/RXA/TXB/RXB.
// SharcSportPair translates the physical interleaved register aperture.
class SharcSport final : public MemoryDevice {
public:
  SharcSport(SharcPower &power,
             SharcMemory &memory,
             unsigned int sport,
             const SharcSportSnapshot &initial = {});

  [[nodiscard]] unsigned int number() const { return number_; }

  [[nodiscard]] bool clock_enabled() const { return power_.enabled(gate_); }

  [[nodiscard]] SharcSportSnapshot snapshot() const;
  [[nodiscard]] bool flush_pending() const;
  [[nodiscard]] bool transmits() const;
  [[nodiscard]] bool serial_disabled() const;
  [[nodiscard]] unsigned int receive_data_channels() const;

  [[nodiscard]] std::optional<bool> serial_clock_level() const { return current_.lines.clock; }

  [[nodiscard]] SharcSportSignals signals() const;
  [[nodiscard]] bool dma_pending() const;
  [[nodiscard]] SharcSportDma &dma(SharcSportChannel channel);
  [[nodiscard]] std::uint32_t dma_status() const;
  [[nodiscard]] bool interrupt_request() const;
  void acknowledge_interrupt();
  // Owner supplies elapsed SCLK periods separately from wire transitions.
  // No SCLK period, DMA grant or source clock follows from a register read.
  void advance_sclk(std::uint32_t periods);
  [[nodiscard]] bool word_control_sample_pending() const;
  // Serial-side disable flush. The DMA fabric clocks selected TCB loads.
  void advance_cclk(std::uint32_t clocks);
  void advance_half_pclk(std::uint32_t half_periods);
  // Test whether a repeated wire sample has any serial-side effect.
  [[nodiscard]] bool can_repeat_sample(const SharcSportLines &lines) const;
  void observe(SharcSportLines lines);
  [[nodiscard]] std::optional<SharcStereoWordEvent> observe_stereo32(SharcSportLines lines,
                                                                     bool synchronize);
  [[nodiscard]] bool stereo32_settled() const;
  [[nodiscard]] SharcStereoWordEvent advance_stereo32(bool high, bool start);
  [[nodiscard]] std::optional<SharcTdmWordMode> tdm32_mode() const;
  [[nodiscard]] std::optional<SharcTdmWords> buffered_tdm_slot(bool after_current = false) const;
  [[nodiscard]] SharcTdmWords begin_tdm_slot(bool frame_start);
  void complete_tdm_slot(const SharcTdmWords &words = {});
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  void idle() const;
  [[nodiscard]] bool controls_settled() const;
  [[nodiscard]] bool enabled_sclk_settled() const;
  void apply_serial_actions(SharcSportState &next,
                            std::span<const sport_detail::Action, 2> actions);
  void require_clock() const;
  [[nodiscard]] SharcSportState &working();
  [[nodiscard]] const SharcSportState &working() const;
  SharcPower &power_;
  SharcMemory &memory_;
  unsigned int number_;
  SharcClockGate gate_;
  SharcSportState current_;
  bool held_timing_{};
  std::array<SharcSportDma, 2> dma_;
  std::optional<SharcSportState> staged_{std::nullopt};
};

// Physical pair aperture C00..C67 (0/1),400..467(2/3),800..867(4/5),
// 4800..4867(6/7). Both SPMCTL views retain the documented pair DMA bits.
class SharcSportPair final : public MemoryDevice {
public:
  SharcSportPair(SharcSport &first, SharcSport &second);
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  std::array<SharcSport *, 2> ports_;
  bool active_{};
};

}
