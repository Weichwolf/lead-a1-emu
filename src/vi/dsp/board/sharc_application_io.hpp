// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/board_trace.hpp"
#include "vi/dsp/board/sharc_dma_fabric.hpp"
#include "vi/dsp/board/sharc_serial_timing.hpp"
#include "vi/dsp/board/sharc_source_clock.hpp"
#include "vi/dsp/board/sharc_word_exchange.hpp"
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

struct PcmReferencePins;

class SharcApplicationIo {
public:
  enum class Cycle : std::uint8_t { instruction, waiting, read_response };

  struct HeldSerialInput {
    std::optional<bool> data;
  };

  struct SerialPeer {
    void *owner;
    std::optional<bool> (*observe)(void *, SharcSportLines);
    void (*observe_dac)(void *, PcmReferencePins, std::uint64_t) noexcept {};
    void (*observe_dac_word)(void *, const SharcStereoWordEvent &, std::uint64_t) noexcept {};
    // Certify that repeating these samples leaves the external owner unchanged.
    std::optional<HeldSerialInput> (*held_input)(const void *,
                                                 SharcSportLines,
                                                 PcmReferencePins) noexcept {};
    BoardTrace trace{};
    bool word_transport{};
    void (*mcasp_clock)(void *, bool, bool, bool){};
    std::optional<std::uint32_t> (*mcasp_word_start)(void *, bool, bool){};
    void (*mcasp_word_finish)(void *, bool, std::optional<std::uint32_t>){};
    bool (*mcasp_quiet)(const void *){};
  };

  struct WordPeer {
    void *owner;
    void (*observe_dac_word)(void *, const SharcStereoWordEvent &, std::uint64_t) noexcept {};
    void (*mcasp_clock)(void *, bool, bool, bool){};
    std::optional<std::uint32_t> (*mcasp_word_start)(void *, bool, bool){};
    void (*mcasp_word_finish)(void *, bool, std::optional<std::uint32_t>){};
    bool (*mcasp_quiet)(const void *){};
    bool (*mcasp_waiting_for_rise)(const void *){};
    std::optional<std::uint32_t> (*buffered_host)(const void *, unsigned){};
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
  [[nodiscard]] bool can_age_before_serial(std::uint32_t clocks) const;
  [[nodiscard]] bool serial_clock_running() const;
  [[nodiscard]] std::optional<bool> published_mcasp_clock() const noexcept;
  [[nodiscard]] std::optional<std::uint32_t>
  mcasp_word_publication_in(unsigned private_words) const;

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
  void advance_word_serial(SharcApplicationIo &peer, WordPeer external, std::uint64_t timestamp);
  [[nodiscard]] std::optional<std::uint32_t>
  next_word_in(const SharcApplicationIo &peer, WordPeer external, std::uint32_t limit) const;
  [[nodiscard]] std::uint32_t
  quiet_link_clocks(const SharcApplicationIo &peer, WordPeer external, std::uint32_t limit) const;

  struct BufferedInput {
    SharcTdmWords peer;
    std::optional<std::uint32_t> host;
  };

  struct OwnerSpan {
    std::uint32_t limit{};
    std::optional<std::uint32_t> transmit{std::nullopt};
    std::optional<std::uint32_t> completion{std::nullopt};
    std::optional<BufferedInput> buffered{std::nullopt};
    std::optional<std::uint32_t> following_transmit{std::nullopt};
    std::optional<std::uint32_t> stereo_completion{std::nullopt};
    std::optional<std::uint32_t> stereo_start{std::nullopt};
    bool starts_frame{};
  };

  using OwnerSpans = std::array<OwnerSpan, 2>;
  [[nodiscard]] OwnerSpans owner_spans(const SharcApplicationIo &peer,
                                       WordPeer external,
                                       std::uint32_t limit,
                                       std::optional<std::uint32_t> host_word = {},
                                       SharcWordExchange *exchange = nullptr) const;

  [[nodiscard]] const SharcTdmWords &launched_words() const;

  [[nodiscard]] std::optional<SharcTdmWords> following_words(bool after_current = true) const {
    return sports_[0].buffered_tdm_slot(after_current);
  }

  [[nodiscard]] bool transmit_pending() const noexcept { return completed_slot_ || outgoing_; }

  [[nodiscard]] bool dma_publication_pending() const noexcept { return dma_ahead_ != 0; }

  [[nodiscard]] bool can_continue_dma() const noexcept {
    return !dma_interrupt_ && !dma_queue_full();
  }

  [[nodiscard]] bool dma_queue_full() const noexcept { return dma_count_ == dma_capacity; }

  [[nodiscard]] std::uint32_t next_local_dma(std::uint32_t limit) const;

  struct LocalEvent {
    enum class Kind : std::uint8_t { dma, transmit, completion };
    std::uint32_t offset;
    Kind kind{Kind::dma};
    std::optional<BufferedInput> buffered{std::nullopt};
    bool stereo{};
    bool stereo_start{};
    bool starts_frame{};
  };

  [[nodiscard]] LocalEvent next_local_event(OwnerSpan span) const;
  [[nodiscard]] std::optional<SharcDmaFabric::LocalGrant> local_grant() const;
  void process_local_dma(LocalEvent event, unsigned transport);

  void mark_dma_interrupt() noexcept { dma_interrupt_ = true; }

  [[nodiscard]] std::uint32_t quiet_word_serial_clocks(const SharcApplicationIo &peer,
                                                       WordPeer external,
                                                       std::uint32_t limit) const;
  [[nodiscard]] bool
  advance_quiet_words(SharcApplicationIo &peer, WordPeer external, std::uint32_t clocks);

  void advance_quiet_link(SharcApplicationIo &peer, std::uint32_t clocks);
  [[nodiscard]] std::uint32_t advance_dma_prefix(SharcApplicationIo &peer, std::uint32_t limit);
  void advance_paired_dma(SharcApplicationIo &peer);

  // Reference paths linked only into the serial regression fixture.
  void advance_serial_with(SharcApplicationIo &peer, SerialPeer external, std::uint64_t timestamp);

  [[nodiscard]] std::optional<bool> dac_partial_phase() const noexcept;

  [[nodiscard]] std::uint64_t reference_serial_dispatches() const noexcept {
    return reference_serial_dispatches_;
  }

  // The caller bounds this interval by all other board events.
  [[nodiscard]] std::uint32_t
  advance_quiet_serial_with(SharcApplicationIo &peer, SerialPeer external, std::uint32_t limit);
  [[nodiscard]] bool advance_exact_quiet_serial_with(SharcApplicationIo &peer,
                                                     SerialPeer external,
                                                     std::uint32_t clocks);
  [[nodiscard]] std::uint32_t quiet_serial_clocks(const SharcApplicationIo &peer,
                                                  SerialPeer external,
                                                  std::uint32_t limit) const;
  [[nodiscard]] std::uint32_t quiet_application_clocks(std::uint32_t limit) const;
  [[nodiscard]] bool can_age_with_quiet_serial(std::uint32_t clocks) const;
  // Advance owner-side CCLKs within an admitted quiet serial interval.
  [[nodiscard]] bool advance_quiet_application(std::uint32_t clocks);
  [[nodiscard]] std::uint32_t advance_quiet_application_with(SharcApplicationIo &peer,
                                                             SerialPeer external,
                                                             std::uint32_t limit);
  void receive_cs3_word(std::uint32_t word);
  [[nodiscard]] bool dai_low_p2_pending() const;
  [[nodiscard]] bool sport_frame_pending(unsigned int transport) const;
  [[nodiscard]] bool instruction_pending() const;
  [[nodiscard]] bool local_dma_read(std::uint32_t pc) const;
  [[nodiscard]] std::uint32_t advance_dma_read(std::uint32_t limit);
  [[nodiscard]] bool waiting_read_at(std::uint32_t pc) const;
  [[nodiscard]] bool read_pending_delivery(std::uint32_t pc) const;
  void acknowledge_sport_frame(unsigned int transport);

private:
  friend class SharcPlayback;
  friend struct SharcOwnerFixture;
  void bind_timed_accesses(std::span<const sharc::AbsoluteDataAccess> accesses);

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

  struct Incoming {
    enum class State : std::uint8_t { latched, receiving, committed };
    SharcTdmWords peer;
    std::optional<std::uint32_t> host{std::nullopt};
    bool starts_frame{};
    State state{State::latched};
  };

  [[nodiscard]] bool tdm_timing_pads(const SharcApplicationIo &peer) const;

  struct Outgoing {
    bool starts_frame{};
    SharcTdmWords peer;
    std::optional<std::uint32_t> host;
  };

  [[nodiscard]] Outgoing load_transmit(bool starts_frame, bool host);
  [[nodiscard]] Outgoing take_transmit(bool starts_frame, bool host);
  [[nodiscard]] std::uint32_t
  stable_link_prefix(const SharcApplicationIo &peer, WordPeer external, std::uint32_t limit) const;
  enum class Stream : std::uint8_t { stereo, tdm };
  [[nodiscard]] std::uint32_t
  word_limit(unsigned words, Stream stream, std::uint32_t start, std::uint32_t limit) const;
  [[nodiscard]] OwnerSpan
  tdm_span(const SharcApplicationIo &peer, WordPeer external, std::uint32_t stable) const;
  [[nodiscard]] LocalEvent next_tdm_event(const OwnerSpan &span) const;
  [[nodiscard]] std::optional<SharcTdmWords> pending_transmit_words() const;
  void extend_buffered_slot(OwnerSpan &span,
                            const SharcApplicationIo &sender,
                            std::uint32_t stable,
                            std::optional<std::uint32_t> host) const;
  void plan_exchange(SharcWordExchange &exchange,
                     const OwnerSpans &spans,
                     WordPeer external,
                     std::uint32_t limit) const;
  void complete_buffered(BufferedInput input);
  void latch_word(const SharcTdmWords &words, bool starts_frame);
  void begin_receive();
  void commit_word();
  void retire_word();

  struct PairedTdmFrame {
    static constexpr std::uint32_t slots = SharcWordExchange::slots;
    std::array<SharcSerialWordBoundary, slots> boundaries{};
    std::optional<std::uint32_t> dsp_to_mcasp;
    std::uint32_t mcasp_to_dsp{};
    std::uint32_t next_frame{};
    std::uint32_t clock{};
    std::uint32_t slot{};
  };

  struct DacHalfPlan {
    SharcSerialWordBoundary boundary;
    std::uint32_t next_half;
    bool high;
    std::uint32_t clock{};
  };

  void begin_dac_half(SharcPcgSignals live);
  void advance_dac_half(WordPeer external, std::uint64_t timestamp);
  void sample_word_control_clocks(SharcApplicationIo &peer,
                                  const std::array<SharcPcgSignals, 2> &live);
  [[nodiscard]] std::uint64_t before_word_control_sample(unsigned int unit) const;
  [[nodiscard]] std::uint32_t quiet_word_control_prefix(const SharcApplicationIo &peer,
                                                        std::uint32_t limit) const;

  [[nodiscard]] bool settled_word_link(const SharcApplicationIo &peer) const noexcept {
    return word_route_ == WordRoute::dac && peer.word_route_ == WordRoute::mcasp;
  }

  void remember_word_routes(SharcApplicationIo &peer);
  [[nodiscard]] bool dac_word_routes() const;
  [[nodiscard]] std::optional<PairedTdmFrame> project_paired_tdm_frame() const;
  void begin_tdm_frame(SharcApplicationIo &peer, SharcPcgSignals live);
  void drive_tdm_words(SharcApplicationIo &peer);
  void exchange_mcasp_word(WordPeer external, SharcPcgSignals previous_timing);
  [[nodiscard]] static bool mcasp_word_routes(const SharcApplicationIo &peer);
  void sample_tdm_words(SharcApplicationIo &peer);
  [[nodiscard]] std::uint32_t
  quiet_frame_prefix(unsigned int unit, bool rising_only, std::uint32_t limit) const;
  [[nodiscard]] std::uint32_t quiet_dac_word_prefix(std::uint32_t limit) const;
  [[nodiscard]] std::uint32_t quiet_tdm_word_prefix(std::uint32_t limit) const;
  void age_quiet_word_serial(SharcApplicationIo &peer, std::uint32_t clocks);
  [[nodiscard]] std::uint32_t dma_prefix(std::uint32_t limit) const;
  [[nodiscard]] bool age_dma(std::uint32_t clocks);
  void publish_dma();

  [[nodiscard]] const sharc::AbsoluteDataAccess *access_at(std::uint32_t pc) const noexcept;
  [[nodiscard]] std::optional<AccessKind> issue(std::uint32_t pc);
  [[nodiscard]] bool routes_settled() const;
  void advance_peripheral_span(std::uint32_t elapsed, bool batch_source_clock = false);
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
  void validate_tdm_link_routes(SharcApplicationIo &peer);
  void service_tdm_deadline(SharcApplicationIo &peer);
  void advance_tdm_clock(std::uint32_t clocks);
  [[nodiscard]] std::uint32_t quiet_tdm_samples(const SharcApplicationIo &peer) const;
  [[nodiscard]] SharcSportLines external_serial_lines() const;
  [[nodiscard]] PcmReferencePins dac_pins() const;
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
  SharcSportDma::StatusDelivery dma_status_;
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
  // Word transfers retain phase and the last ARM-visible McASP clock level.
  std::array<SharcPcgSignals, 2> word_pcg_{};
  std::array<SharcSportSignals, sport_count> routed_sport_{};
  std::optional<SharcDmaFabric> serial_dma_;

  // The DSP owns SRAM effects. Observers consume their records in timeline order.
  struct DmaPublication {
    std::uint64_t offset{};
    std::optional<SharcMemoryRequest> request{std::nullopt};
    std::uint64_t value{};
    SharcMemoryMaster master{};
  };

  // The owner can cross the transmit deadline while the observer still
  // holds completions from the preceding word.
  // Retain a full exchange of paired transmit and receive words, McASP,
  // stereo refills and chain descriptors until the trace cursor catches up.
  static constexpr unsigned dma_capacity = 128;
  std::array<DmaPublication, dma_capacity> dma_events_{};
  unsigned dma_head_{};
  unsigned dma_count_{};
  std::uint64_t dma_consumed_{};
  // Distance from the shared word cursor to the next unprocessed DMA position.
  std::uint32_t dma_ahead_{};
  bool dma_interrupt_{};
  bool routes_stable_{};
  SharcMemoryBus::CompletionTrace dma_trace_{};
  DacWordPhase dac_word_phase_{DacWordPhase::detached};
  std::optional<unsigned int> dac_next_boundary_;
  std::uint64_t scheduled_dac_boundaries_{};
  bool dac_word_route_dirty_{true};
  std::optional<TdmLink> tdm_link_;
  std::uint64_t scheduled_sport_slots_{};
  bool tdm_words_enabled_{};
  bool tdm_word_route_dirty_{true};
  // A positive result includes all sampled controls. A posted routing or
  // SPORT write invalidates it on issue, before peripheral delivery.
  enum class WordRoute : std::uint8_t { unknown, dac, mcasp };
  WordRoute word_route_{WordRoute::unknown};

  struct CompletedSlot {
    Outgoing output;
    Incoming input;
  };

  std::optional<CompletedSlot> completed_slot_;
  std::array<CompletedSlot, PairedTdmFrame::slots> subsequent_{};
  unsigned buffered_head_{};
  unsigned buffered_end_{};
  std::optional<Outgoing> outgoing_;
  std::optional<Incoming> incoming_;
  std::optional<PairedTdmFrame> paired_tdm_frame_;
  std::optional<DacHalfPlan> dac_half_plan_;
  std::optional<SharcStereoWordEvent> completed_stereo_;
  std::optional<bool> staged_stereo_phase_;
  std::uint64_t reference_serial_dispatches_{};
};

}
