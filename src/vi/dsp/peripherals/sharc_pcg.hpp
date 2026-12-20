// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/peripherals/sharc_power.hpp"
#include "vi/memory.hpp"

#include <array>
#include <cstdint>
#include <optional>

namespace lead_a1 {

enum class SharcPcgInput : std::uint8_t {
  clkin,
  pclk,
  external_a,
  external_b,
  external_c,
  external_d,
  trigger_a,
  trigger_b,
  trigger_c,
  trigger_d,
  strobe_a,
  strobe_b,
  strobe_c,
  strobe_d
};

struct SharcPcgLane {
  unsigned int startup{};
  unsigned int stop_half_periods{};
  std::uint32_t position{};
  bool positioned{};
  bool lost_phase{};
  bool full_frame{};
  std::optional<bool> output{std::nullopt};
  bool operator==(const SharcPcgLane &) const = default;
};

struct SharcPcgState {
  // HWR B-19 family register reset; disabled output voltage is not inferred.
  std::array<std::uint32_t, 12> registers{};
  std::array<std::optional<bool>, 14> inputs{};
  std::array<std::array<SharcPcgLane, 2>, 4> lanes{}; // clock, frame.
  std::array<bool, 4> paired{};
  std::uint8_t active{}; // Enabled or awaiting actual source-period disable.
  bool operator==(const SharcPcgState &) const = default;
};

struct SharcPcgSignals {
  std::optional<bool> clock{std::nullopt};
  std::optional<bool> frame{std::nullopt};
  bool operator==(const SharcPcgSignals &) const = default;
};

struct SharcStereoClockPhase {
  static constexpr unsigned int source_cycles_per_word = 128;
  static constexpr unsigned int last_sample = 124;
  static constexpr unsigned int period = 2 * source_cycles_per_word;
  unsigned int position;
  unsigned int first_sample_offset;
};

struct SharcTdmDividerPhase {
  static constexpr unsigned int pclk_cycles_per_bit = 6;
  static constexpr unsigned int clkin_cycles_per_frame = 256;
  unsigned int clock_position;
  unsigned int frame_position;
};

// Source-edge reference for PCG A..D, HWR15/A-189..197. Native24c0..24cb.
// Raw register delivery supplies no input edge or source frequency. Sources
// and elapsed half-periods are independent owner events, including disable.
class SharcPcg final : public MemoryDevice {
public:
  explicit SharcPcg(SharcPower &power, SharcPcgState initial = {});
  [[nodiscard]] SharcPcgState snapshot() const;
  [[nodiscard]] SharcPcgSignals signals(unsigned int unit) const;

  // Alternating internal-source edges with no lane output or enable change.
  // An unavailable interval leaves both clocks and all lanes unchanged.
  struct SourceEdges {
    std::uint32_t count{};
    bool initially_high{};
  };

  struct SourceLimits {
    SourceEdges pclk;
    SourceEdges clkin;
  };

  [[nodiscard]] std::optional<SharcStereoClockPhase> stereo_a_phase() const;
  [[nodiscard]] std::optional<SharcTdmDividerPhase> tdm_b_phase() const;
  // When the caller owns PCG A word deadlines, only the other PCG outputs
  // constrain this interval. A's settled dividers advance arithmetically.
  [[nodiscard]] SourceLimits quiet_limits(bool stereo_a = false) const;
  [[nodiscard]] bool advance_quiet(SourceEdges pclk, SourceEdges clkin, bool stereo_a = false);

  struct SignalEdges {
    SharcPcgInput source;
    std::uint32_t first_rising;
    std::uint32_t first_falling;
    std::uint32_t spacing;
  };

  // The first edge of each kind and the spacing refer to alternating source
  // half-periods, starting at one. An unsettled signal has no projection.
  [[nodiscard]] std::optional<SignalEdges> settled_edges(unsigned int unit, bool frame) const;
  // Age divided internal clocks during setup, steady operation or disable.
  // The route owner separately schedules deadlines that observe these lanes.
  [[nodiscard]] bool advance_internal(SourceEdges pclk, SourceEdges clkin);
  void observe(SharcPcgInput input, std::optional<bool> level);
  void advance_half_periods(SharcPcgInput input, std::uint32_t half_periods);
  void tick_source(SharcPcgInput input, bool level);
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  enum class Advance : std::uint8_t { quiet, stereo_a, internal };
  [[nodiscard]] bool advance_sources(SourceEdges pclk, SourceEdges clkin, Advance mode);
  [[nodiscard]] static bool
  advance_lanes(SharcPcgState &state, SourceEdges pclk, SourceEdges clkin, Advance mode);
  void idle() const;
  void require_clock() const;
  void observe_input(unsigned int index, std::optional<bool> level);
  void age_stops(SharcPcgInput input, std::uint32_t half_periods);
  [[nodiscard]] SharcPcgState &working();
  SharcPower &power_;
  SharcPcgState current_;
  std::optional<SharcPcgState> staged_;
};

}
