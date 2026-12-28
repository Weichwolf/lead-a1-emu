// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/audio_clock.hpp"
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/board/sharc_word_exchange.hpp"
#include "vi/dsp/board/sharc_worker.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"
#include "vi/dsp/peripherals/sharc_spi_port.hpp"
#include "vi/dsp/sharc_startup.hpp"

#include <cstdint>
#include <optional>
#include <sharc/core.hpp>

namespace lead_a1 {

class SharcExecution final {
public:
  SharcExecution();

  struct DmaWindow {
    DspCadence cadence;
    std::uint64_t cursor;
    std::uint64_t start;
    SharcApplicationIo::OwnerSpan link;
    std::uint32_t clocks;
    SharcWordExchange *exchange{};
    unsigned received{};
    std::optional<SharcTdmWords> published{std::nullopt};
  };

  struct Interval {
    sharc::Core &core;
    unsigned int transport;
    std::uint32_t clocks;
    std::optional<DmaWindow> dma{std::nullopt};
    std::optional<bool> release{std::nullopt};
  };

  struct Effect {
    sharc::Core &core;
    unsigned int transport;
    bool released;
    std::uint64_t deadline_distance;
    std::optional<SharcClockRatio> audio_clock;
    bool inputs_published;
    std::optional<bool> ready{std::nullopt};
    std::uint64_t elapsed{};
    bool runnable{};
    bool deferred_flag_poll{};
  };

  void bind();

  void measure_waits() { worker().measure_waits(); }

  [[nodiscard]] SharcWorker::Waits waits() { return worker().waits(); }

  [[nodiscard]] bool start(Interval interval);

  struct Retirement {
    std::uint64_t elapsed{};
    bool parked{};
    unsigned dma_events{};
    unsigned transmits{};
    unsigned completions{};
    unsigned exchanged{};
  };

  [[nodiscard]] Retirement finish();
  void flush_wait(sharc::Core &core);
  void publish_effect(Effect &effect);
  [[nodiscard]] bool can_defer_flag_poll(const Effect &effect) const;
  [[nodiscard]] bool defer_flag_poll(Effect &effect);
  [[nodiscard]] bool publish_spi(sharc::Core &core, bool parked);

  [[nodiscard]] SharcSpi &spi() noexcept { return spi_; }

  [[nodiscard]] const SharcSpi &spi() const noexcept { return spi_; }

  [[nodiscard]] SharcMemory &memory() noexcept { return memory_; }

  [[nodiscard]] SharcApplicationIo &application() noexcept { return application_; }

  [[nodiscard]] const SharcApplicationIo &application() const noexcept { return application_; }

  [[nodiscard]] SharcStartup &startup() noexcept { return startup_; }

  [[nodiscard]] const SharcStartup &startup() const noexcept { return startup_; }

  [[nodiscard]] std::optional<DspCadence> &cadence() noexcept { return cadence_; }

  [[nodiscard]] const std::optional<DspCadence> &cadence() const noexcept { return cadence_; }

  void trace_boot_dma(SharcMemoryBus::CompletionTrace trace);
  void start_serial_dma(SharcMemoryBus::CompletionTrace trace);
  [[nodiscard]] bool transfer_boot_word();

private:
  friend class SharcPlayback;
  friend struct SharcOwnerFixture;
  SharcControl control_{true};
  SharcSpi spi_{SharcSpiSlaveBootReference{}};
  SharcSpiPort port_{spi_};
  SharcMemory memory_;
  SharcApplicationIo application_{memory_, port_};
  SharcMemoryBus ram_bus_{memory_, SharcPeripheralPhase::active};
  SharcStartup startup_{memory_, control_, application_};
  std::optional<DspCadence> cadence_;

  struct Work {
    SharcExecution &owner;
    Interval interval;
    Retirement progress{};
    std::uint64_t admitted{};
  };

  [[nodiscard]] SharcWorker &worker();
  std::uint64_t wait_clocks_{};
  std::optional<std::uint32_t> boot_poll_entry_;
  bool needs_effect_{};
  [[nodiscard]] bool park(Work &work);
  void retire_wait(sharc::Core &core);
  [[nodiscard]] std::uint32_t local_limit(const Interval &interval) const;
  using PendingDma = std::optional<SharcApplicationIo::LocalEvent>;

  struct NativeDmaContext {
    Work &work;
    PendingDma &pending;
    std::uint64_t &deadline;
    SharcStartup::InterruptSample latched{};
  };

  [[nodiscard]] std::uint32_t dma_deadline(const DmaWindow &window, std::uint32_t offset) const;
  static std::uint32_t deliver_native_dma(void *opaque, SharcStartup::LocalDmaBoundary boundary);
  static SharcStartup::ApplicationProgress run_interval_packet(NativeDmaContext context,
                                                               SharcStartup::Window grant);
  [[nodiscard]] bool new_dma_irq(unsigned transport, SharcStartup::InterruptSample latched) const;
  [[nodiscard]] static std::uint32_t
  buffered_limit(const DmaWindow &window, std::uint32_t launch, std::uint32_t next_dma);
  [[nodiscard]] std::uint32_t native_limit(const Work &work, const PendingDma &pending) const;
  [[nodiscard]] std::optional<SharcStartup::InterruptSample>
  native_resume_requests(const Work &work, bool preserves_dma_schedule) const;
  [[nodiscard]] bool deliver_word(Work &work, PendingDma &pending);
  [[nodiscard]] std::uint32_t continue_dma(Work &work, PendingDma &pending);
  static void execute(void *context);
  [[nodiscard]] bool transfer_word(Work &work, SharcApplicationIo::LocalEvent &event);
  static void execute_interval(Work &work);
  [[nodiscard]] std::optional<std::uint32_t> flag_poll_clocks(const Effect &effect) const;
  void execute_effect(Effect &effect);
  std::optional<Work> work_;
  std::optional<SharcWorker> worker_;
};

}
