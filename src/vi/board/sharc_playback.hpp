// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/audio_clock.hpp"
#include "vi/board/board_trace.hpp"
#include "vi/board/mcu_startup_io.hpp"
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/board/sharc_playback_dma.hpp"
#include "vi/dsp/board/sharc_stream_link.hpp"
#include "vi/dsp/board/sharc_wait.hpp"
#include "vi/dsp/execution.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"
#include "vi/dsp/sharc_startup.hpp"

#include <armv5/memory.hpp>
#include <array>
#include <cstdint>
#include <optional>
#include <sharc/core.hpp>
#include <span>
#include <vector>

namespace lead_a1 {

// The ARM grants exclusive windows at McASP and controller deadlines.
// Inside each window two independent owners schedule CPU, DMA and serial
// events on local CCLK indices. Only a receive needs data from the peer.
class SharcPlayback {
public:
  using Clock = std::uint64_t;
  explicit SharcPlayback(McuStartupIo &board);

  [[nodiscard]] Clock deadline() const noexcept { return cutoff_; }

  [[nodiscard]] Clock dma_grants() const noexcept { return lanes_[0].grants + lanes_[1].grants; }

  void through(Clock end);
  void project();
  [[nodiscard]] armv5::WaitingPrefix
  prefix(armv5::BitPoll request, Clock first, std::uint16_t sample);

private:
  static constexpr Clock never = SharcPlaybackDma::never;
  static constexpr unsigned half = SharcTdmClockPhase::clocks_per_frame / 2;
  static constexpr unsigned stereo_edge = half / 64;

  struct Raster {
    Clock epoch;
    DspCadence cadence;
    [[nodiscard]] Clock at(Clock index) const;
    [[nodiscard]] Clock past(Clock tick) const;
  };

  struct Record {
    BoardTraceEvent event{};
    SharcStereoWordEvent dac{};
    [[nodiscard]] unsigned priority() const;
    [[nodiscard]] bool precedes(const Record &other) const;
  };

  struct Stereo {
    Clock edge{never};
    Clock receive{never};
    bool start{};
    bool high{};
  };

  struct alignas(128) Lane {
    SharcPlayback &stream;
    SharcExecution &owner;
    sharc::Core &core;
    SharcApplicationIo &io;
    SharcStreamSlot tdm;
    Stereo stereo;
    Clock issued{};
    Clock first_issue{};
    Clock grants{};
    Clock serial{};
    Clock sequence{};
    Clock advertised{};
    Clock fifo{never};
    std::vector<Record> pending;
    McuStartupIo::DmaTrace trace;
    SharcPlaybackDma agenda;
    unsigned id;
    unsigned recorded{};
    std::optional<std::uint32_t> host;
    bool ready{};
    bool inherited{};
    bool tracing{};
    bool overflow{};

    // Replaced for every grant, before publication to a worker.
    bool release{};
    bool probing{};
    SharcStartup::InterruptSample latched{};
    Clock serial_end{};
    Clock core_end{};
    Clock next_event{};
    Clock irq_point{};
    Clock run_begin{};
    SharcWait *waits{};

    [[nodiscard]] std::span<const Record> records() const noexcept {
      return std::span(pending).first(recorded);
    }

    Lane(SharcPlayback &pair, McuStartupIo &board, unsigned index);
    void attach(SharcStreamSlot position);
    void attach_trace();
    void observe(const Record &record) noexcept;
    void publish_ready();
    void sample_release();
    void handoff();
    void launch_word();
    void complete_word();
    void stereo_word();
    void service();
    void plan();
    [[nodiscard]] Clock collision() const;
    void skip(Clock end);
    [[nodiscard]] bool in_native(Clock until);
    static std::uint32_t on_fence(void *context, SharcStartup::LocalDmaBoundary point);
    void run_core();
    void drain(Clock until);
    void run(SharcWait *delay);
    void prepare(Clock end, bool probe);
    static void invoke(void *context);
  };

  std::array<SharcStreamLink, 2> wire_{};
  std::array<Lane, 2> lanes_;
  McuStartupIo &board_;
  Raster link_;
  Raster cpu_;
  Clock through_{};
  Clock cutoff_{};
  Clock last_safe_{};

  void post(const Record &notice);
  void retire();
  void run(Clock end);
  void concurrent(Clock end);
  void complete(Clock end, bool workers);
};
}
