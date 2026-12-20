// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/board_trace.hpp"
#include "vi/dsp/board/sharc_dma_fabric.hpp"
#include "vi/dsp/board/sharc_source_clock.hpp"
#include "vi/dsp/memory/sharc_iop_bridge.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/peripherals/sharc_dai_data.hpp"
#include "vi/dsp/peripherals/sharc_dai_enable.hpp"
#include "vi/dsp/peripherals/sharc_dai_interrupt.hpp"
#include "vi/dsp/peripherals/sharc_dai_pin.hpp"
#include "vi/dsp/peripherals/sharc_dai_timing.hpp"
#include "vi/dsp/peripherals/sharc_dpi_routing.hpp"
#include "vi/dsp/peripherals/sharc_pcg.hpp"
#include "vi/dsp/peripherals/sharc_pdap.hpp"
#include "vi/dsp/peripherals/sharc_picr.hpp"
#include "vi/dsp/peripherals/sharc_power.hpp"
#include "vi/dsp/peripherals/sharc_spi_port.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"
#include "vi/memory.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <sharc/core.hpp>
#include <span>
#include <vector>

namespace lead_a1 {

struct DacSerialPins;

class SharcApplicationIo {
public:
  enum class Cycle : std::uint8_t { instruction, waiting, read_response };

  struct HeldSerialInput {
    std::optional<bool> data;
  };

  struct SerialPeer {
    void *owner;
    std::optional<bool> (*observe)(void *, SharcSportLines);
    void (*observe_dac)(void *, DacSerialPins, std::uint64_t) noexcept {};
    void (*observe_dac_word)(void *, const SharcStereoWordEvent &, std::uint64_t) noexcept {};
    // Certify that repeating these samples leaves the external owner unchanged.
    std::optional<HeldSerialInput> (*held_input)(const void *,
                                                 SharcSportLines,
                                                 DacSerialPins) noexcept {};
    BoardTrace trace{};
  };

  static constexpr std::uint32_t low_iop_zero_words = 2;

  SharcApplicationIo(SharcMemory &memory, SharcSpiPort &spi);
  [[nodiscard]] bool mapped(std::uint32_t address) const noexcept;
  [[nodiscard]] bool timed_access(std::uint32_t address) const noexcept;
  [[nodiscard]] bool timed_instruction(std::uint32_t pc) const noexcept;
  void add_layout(sharc::VariantLayout &layout, std::uint32_t storage) const;
  void bind_accesses(std::span<const sharc::AbsoluteDataAccess> accesses);
  void bind_source_clock(SharcClockRatio core_to_input);
  [[nodiscard]] Cycle before_instruction(std::uint32_t pc);
  void advance(std::uint32_t cycles);
  [[nodiscard]] bool serial_clock_running() const;

  [[nodiscard]] std::uint64_t scheduled_dac_boundaries() const noexcept {
    return scheduled_dac_boundaries_;
  }

  [[nodiscard]] std::uint64_t scheduled_sport_slots() const noexcept {
    return scheduled_sport_slots_;
  }

  [[nodiscard]] bool has_serial_dma() const { return serial_dma_.has_value(); }

  void start_serial_dma(SharcControl &control,
                        SharcSpi &spi,
                        const SharcMemoryBusState &bus,
                        SharcMemoryBus::CompletionTrace trace = {});
  void advance_serial_with(SharcApplicationIo &peer, SerialPeer external, std::uint64_t timestamp);
  // The caller bounds this interval by all other board events.
  [[nodiscard]] std::uint32_t
  advance_quiet_serial_with(SharcApplicationIo &peer, SerialPeer external, std::uint32_t limit);
  [[nodiscard]] bool advance_exact_quiet_serial_with(SharcApplicationIo &peer,
                                                     SerialPeer external,
                                                     std::uint32_t clocks);
  [[nodiscard]] std::uint32_t quiet_serial_clocks(const SharcApplicationIo &peer,
                                                  SerialPeer external,
                                                  std::uint32_t limit) const;
  [[nodiscard]] bool can_age_with_quiet_serial(std::uint32_t clocks) const;
  // Advance owner-side CCLKs within an admitted quiet serial interval.
  [[nodiscard]] bool advance_quiet_application(std::uint32_t clocks);
  [[nodiscard]] std::uint32_t advance_quiet_application_with(SharcApplicationIo &peer,
                                                             SerialPeer external,
                                                             std::uint32_t limit);
  void receive_cs3_byte(std::uint8_t byte);
  [[nodiscard]] bool dai_low_p2_pending() const;
  [[nodiscard]] bool sport_frame_pending(unsigned int transport) const;
  [[nodiscard]] bool instruction_pending() const;
  void acknowledge_sport_frame(unsigned int transport);

private:
  enum class DacWordPhase : std::uint8_t { detached, acquire, streaming };
  enum class TdmDeadline : std::uint8_t { transmit, receive, complete };

  struct TdmLink {
    std::array<SharcTdmWords, 2> outgoing;
    std::uint32_t remaining{};
    unsigned int slot{};
    TdmDeadline next{TdmDeadline::transmit};
  };

  struct Device {
    Device(SharcIopBridge &bridge, SharcIoMapping mapping, MemoryDevice &target)
        : range(mapping), registers(target), port(bridge, mapping) {}

    SharcIoMapping range;
    MemoryDevice &registers;
    SharcIopPort port;
  };

  [[nodiscard]] const sharc::AbsoluteDataAccess *access_at(std::uint32_t pc) const noexcept;
  [[nodiscard]] std::optional<AccessKind> issue(std::uint32_t pc);
  void advance_source_clock(bool enabled);
  void route_pcg_outputs();
  void route_sport_outputs();
  void sample_pad(unsigned int pin, std::optional<bool> level);
  void sample_serial_pads(SharcApplicationIo &peer,
                          std::optional<bool> external_data,
                          BoardTrace trace,
                          std::uint64_t timestamp,
                          std::uint8_t phase);
  void sample_sport_clocks();
  void
  observe_sports(bool transmitting, const SerialPeer *dac = nullptr, std::uint64_t timestamp = 0);
  void require_dac_word_route() const;
  [[nodiscard]] bool exclusive_dac_word_route() const;
  void update_dac_word_route(SerialPeer external);
  void schedule_dac_after_start();
  void advance_dac_boundary(SerialPeer external, std::uint64_t timestamp);
  [[nodiscard]] std::uint32_t quiet_dac_samples() const;
  [[nodiscard]] bool uses_sport_word_link(unsigned int port) const;
  [[nodiscard]] bool tdm_link_routes(SharcApplicationIo &peer) const;
  [[nodiscard]] bool tdm_link_endpoint(bool supplies_clock) const;
  [[nodiscard]] bool tdm_link_pads_exclusive(const std::array<unsigned int, 2> &pads,
                                             unsigned int data_source) const;
  void update_tdm_link(SharcApplicationIo &peer, BoardTrace trace);
  void service_tdm_deadline(SharcApplicationIo &peer);
  void advance_tdm_clock(std::uint32_t clocks);
  [[nodiscard]] std::uint32_t quiet_tdm_samples(const SharcApplicationIo &peer) const;
  [[nodiscard]] SharcSportLines external_serial_lines() const;
  [[nodiscard]] DacSerialPins dac_pins() const;
  [[nodiscard]] bool can_repeat_serial() const;
  void age_quiet_serial(SharcApplicationIo &peer, std::uint32_t clocks);
  [[nodiscard]] bool pads_unchanged(const SharcApplicationIo &peer,
                                    std::optional<bool> external_data) const;

  static constexpr SharcIoMapping spi_registers{.first_word = sharc_spi_first_word,
                                                .words = sharc_spi_word_count};
  static constexpr SharcIoMapping dpi_pins{.first_word = 0x1c10, .words = 3};
  static constexpr SharcIoMapping sport23_registers{.first_word = 0x400, .words = 0x68};
  static constexpr SharcIoMapping sport01_registers{.first_word = 0xc00, .words = 0x68};
  static constexpr SharcIoMapping pdap_registers{.first_word = 0x24b0, .words = 9};
  static constexpr SharcIoMapping pcg_registers{.first_word = 0x24c0, .words = 12};
  static constexpr SharcIoMapping pdap_fifo_register{.first_word = 0x24d0, .words = 1};
  static constexpr SharcIoMapping window{.first_word = sport23_registers.first_word,
                                         .words = pdap_fifo_register.first_word +
                                                  pdap_fifo_register.words -
                                                  sport23_registers.first_word};

  SharcMemory &memory_;
  SharcSpiPort &spi_;
  SharcPower power_;
  SharcDaiData dai_data_{power_};
  SharcDaiEnable dai_enable_{power_};
  SharcDaiInterrupt dai_interrupt_{power_};
  SharcDaiPin dai_pin_{power_};
  SharcDaiTiming dai_clock_{power_, SharcDaiTimingGroup::clock};
  SharcDaiTiming dai_frame_{power_, SharcDaiTimingGroup::frame};
  SharcDpiRouting dpi_pin_{SharcDpiGroup::pin};
  SharcDpiRouting dpi_enable_{SharcDpiGroup::enable};
  SharcPdap pdap_;
  SharcPdapFifoPort pdap_fifo_{pdap_};
  SharcIdpDmaPort idp_dma_{pdap_};
  SharcPcg pcg_{power_};
  SharcPicr picr_;
  static constexpr unsigned int sport_count = 4;
  static constexpr unsigned int dac_sport = 2;
  std::array<SharcSport, sport_count> sports_;
  SharcSportPair sport01_{sports_[0], sports_[1]};
  SharcSportPair sport23_{sports_[2], sports_[3]};
  SharcMemory peripheral_registers_;
  SharcIopBridge iop_;
  SharcIopPort spi_port_{iop_, spi_registers};
  std::array<Device, 16> devices_;
  std::vector<sharc::AbsoluteDataAccess> accesses_;
  std::optional<SharcSourceClock> source_clock_;
  std::array<SharcSportLines, sport_count> sport_lines_{};
  // These levels mirror the inputs initialized in the DAI routers. Changes
  // to routing registers do not change the incoming electrical levels.
  std::array<std::optional<bool>, sharc_dai_pins> pad_levels_{};
  std::array<SharcPcgSignals, 2> routed_pcg_{};
  std::array<SharcSportSignals, sport_count> routed_sport_{};
  std::optional<SharcDmaFabric> serial_dma_;
  DacWordPhase dac_word_phase_{DacWordPhase::detached};
  std::optional<unsigned int> dac_next_boundary_;
  std::uint64_t scheduled_dac_boundaries_{};
  bool dac_word_route_dirty_{true};
  std::optional<TdmLink> tdm_link_;
  std::uint64_t scheduled_sport_slots_{};
  bool tdm_words_enabled_{};
  bool tdm_word_route_dirty_{true};
};

}
