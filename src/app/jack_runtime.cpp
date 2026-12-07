// SPDX-License-Identifier: GPL-3.0-only
#include "app/jack_runtime.hpp"

#include "host/linux/jack/dac_pcm.hpp"
#include "host/linux/jack/endpoint.hpp"
#include "host/linux/jack/midi_timing.hpp"
#include "vi/board/audio_clock.hpp"
#include "vi/board/dac_serial.hpp"
#include "vi/board/mcu_startup_io.hpp"
#include "vi/firmware/os_start.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <thread>

namespace lead_a1 {
namespace {

class JackRun {
public:
  explicit JackRun(std::uint32_t rate) : rate_(rate) {}

  OsHostIo callbacks() noexcept {
    return {.sample_rate = rate_,
            .owner = this,
            .start = [](void *owner) { static_cast<JackRun *>(owner)->open(); },
            .poll =
                [](void *owner, McuStartupIo &board, std::uint64_t cycles) {
                  static_cast<JackRun *>(owner)->poll(board, cycles);
                },
            .frame =
                [](void *owner, const DacSerialFrame &frame) noexcept {
                  static_cast<JackRun *>(owner)->receive(frame);
                }};
  }

private:
  void open() { endpoint_.emplace(rate_); }

  void check_output(const JackEndpoint &endpoint) const {
    const auto status = endpoint.status();
    if (status.shutdown || status.sample_rate_changed || status.dropped_midi_events != 0) {
      throw std::runtime_error("JACK clock, connection or MIDI delivery failed");
    }
    if (cadence_error_) { throw std::runtime_error("DAC frame cadence differs from JACK"); }
    if (overflow_) { throw std::runtime_error("JACK pending PCM frame overflow"); }
  }

  void poll(McuStartupIo &board, std::uint64_t cycles) {
    if (!endpoint_) { throw std::logic_error("Poll requires an active JACK client"); }
    auto &endpoint = *endpoint_;
    check_output(endpoint);
    if (pending_) {
      while (endpoint.send(std::span(&*pending_, 1)) == 0) {
        check_output(endpoint);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      pending_.reset();
    }
    while (const auto item = endpoint.receive()) {
      if (!anchor_ || anchor_->jack_frame != item->period_start) {
        // Align each host period to the owner while preserving event offsets within it.
        anchor_ = MidiClockAnchor{.jack_frame = item->period_start,
                                  .arm_cycle = cycles,
                                  .sample_rate = rate_,
                                  .arm_cycles_per_second = arm_reference_hz};
      }
      auto timing = midi_timing(*anchor_, item->frame);
      if (!timing) { throw std::runtime_error("JACK MIDI event lies outside the board clock"); }
      timing->start = std::max(timing->start, cycles);
      board.queue_uart1_receive(*timing, std::span(&item->byte, 1));
    }
  }

  void receive(const DacSerialFrame &frame) noexcept {
    if (!endpoint_) { return; }
    const auto edge = frame.low.last_edge;
    if (previous_edge_) {
      const auto shortest = arm_reference_hz / rate_;
      const auto longest = (arm_reference_hz + rate_ - 1) / rate_;
      if (edge < *previous_edge_ || edge - *previous_edge_ < shortest ||
          edge - *previous_edge_ > longest) {
        cadence_error_ = true;
        return;
      }
    }
    previous_edge_ = edge;
    if (pending_) {
      overflow_ = true;
      return;
    }
    const auto pcm = dac_pcm(frame);
    if (endpoint_->send(std::span(&pcm, 1)) == 0) { pending_ = pcm; }
  }

  const std::uint32_t rate_;
  std::optional<JackEndpoint> endpoint_;
  std::optional<MidiClockAnchor> anchor_;
  std::optional<JackPcmFrame> pending_;
  std::optional<std::uint64_t> previous_edge_;
  bool cadence_error_{};
  bool overflow_{};
};

}

void run_jack_os(std::span<const char> bundle,
                 std::uint32_t sample_rate,
                 std::span<const std::byte> eeprom) {
  JackRun host(sample_rate);
  run_os(bundle, host.callbacks(), eeprom);
}

}
