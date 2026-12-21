// SPDX-License-Identifier: GPL-3.0-only
#include "app/jack_runtime.hpp"

#include "app/jack_dac_capture.hpp"
#include "host/audio/dac_pcm.hpp"
#include "host/linux/jack/endpoint.hpp"
#include "host/linux/jack/midi_output.hpp"
#include "host/linux/jack/midi_timing.hpp"
#include "vi/board/audio_clock.hpp"
#include "vi/board/mcu_startup_io.hpp"
#include "vi/board/pcm_output.hpp"
#include "vi/board/serial_eeprom.hpp"
#include "vi/firmware/os_start.hpp"
#include "vi/mcu/uart.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <span>
#include <stdexcept>
#include <thread>
#include <utility>

namespace lead_a1 {
namespace {

class JackRun {
public:
  JackRun(std::uint32_t rate, std::optional<std::filesystem::path> dac_capture)
      : rate_(rate), capture_path_(std::move(dac_capture)) {}

  OsHostIo callbacks() noexcept {
    return {.sample_rate = rate_,
            .owner = this,
            .start = [](void *owner) { static_cast<JackRun *>(owner)->open(); },
            .poll =
                [](void *owner, McuStartupIo &board, std::uint64_t cycles) {
                  static_cast<JackRun *>(owner)->poll(board, cycles);
                },
            .frame =
                [](void *owner, const PcmOutputFrame &frame) noexcept {
                  static_cast<JackRun *>(owner)->receive(frame);
                },
            .pending =
                [](const void *owner) noexcept {
                  const auto &session = *static_cast<const JackRun *>(owner);
                  const auto &endpoint = *session.endpoint_;
                  const auto status = endpoint.status();
                  return endpoint.midi_pending() || session.midi_output_error_ || status.shutdown ||
                         status.sample_rate_changed || status.dropped_midi_events != 0;
                }};
  }

  void flush_capture() {
    if (capture_) { capture_->flush(); }
  }

private:
  void open() {
    endpoint_.emplace(rate_, capture_path_.has_value());
    if (capture_path_) { capture_.emplace(*capture_path_); }
  }

  void check_output(const JackEndpoint &endpoint) const {
    const auto status = endpoint.status();
    if (status.shutdown || status.sample_rate_changed || status.dropped_midi_events != 0) {
      throw std::runtime_error("JACK clock, connection or MIDI delivery failed");
    }
    if (cadence_error_) { throw std::runtime_error("DAC frame cadence differs from JACK"); }
    if (overflow_) { throw std::runtime_error("JACK pending PCM frame overflow"); }
    if (midi_output_error_) { throw std::runtime_error("UART1 MIDI output could not reach JACK"); }
  }

  void poll(McuStartupIo &board, std::uint64_t cycles) {
    if (!endpoint_) { throw std::logic_error("Poll requires an active JACK client"); }
    auto &endpoint = *endpoint_;
    if (!midi_output_bound_) {
      board.bind_uart1_transmit(this, [](void *owner, const Uart::TransmittedByte &byte) noexcept {
        static_cast<JackRun *>(owner)->send_midi(byte);
      });
      midi_output_bound_ = true;
    }
    check_output(endpoint);
    if (capture_) { observe(board, *capture_, endpoint); }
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

  void observe(McuStartupIo &board, JackDacCapture &capture, const JackEndpoint &endpoint) {
    if (!observe_uart_) {
      board.bind_uart1_read(&capture, [](void *owner, std::uint8_t byte) noexcept {
        static_cast<JackDacCapture *>(owner)->receive_midi(byte);
      });
      observe_uart_ = true;
    }
    capture.flush();
    constexpr std::uint64_t frames_between_records = 512;
    if (capture.frames_written() - last_report_ < frames_between_records) { return; }
    const auto status = endpoint.status();
    const auto pcm = endpoint.pcm_status();
    if (const auto reserve = pcm.minimum_reserve) {
      std::clog << "JACK PCM after DAC frames=" << capture.frames_written()
                << " active_periods=" << pcm.active_periods
                << " underfilled_periods=" << pcm.underfilled_periods
                << " empty_frames=" << status.empty_output_frames << " xruns=" << status.xruns
                << " minimum_queue_reserve_frames=" << reserve->frames
                << " period_frame=" << reserve->period_start << '\n';
      std::clog.flush();
    }
    last_report_ = capture.frames_written();
  }

  void receive(const PcmOutputFrame &frame) noexcept {
    if (!endpoint_) { return; }
    const auto edge = frame.low.completed_at;
    if (previous_edge_) {
      const auto shortest = arm_reference_hz / rate_;
      const auto longest = (arm_reference_hz + rate_ - 1) / rate_;
      if (edge < *previous_edge_ || edge - *previous_edge_ < shortest ||
          edge - *previous_edge_ > longest) {
        cadence_error_ = true;
        return;
      }
    }
    if (!first_dac_edge_) { first_dac_edge_ = edge; }
    previous_edge_ = edge;
    if (pending_) {
      overflow_ = true;
      return;
    }
    if (capture_) { capture_->receive(frame); }
    const auto pcm = dac_pcm(frame);
    if (endpoint_->send(std::span(&pcm, 1)) == 0) { pending_ = pcm; }
  }

  void send_midi(const Uart::TransmittedByte &byte) noexcept {
    if (midi_output_error_ || !endpoint_) { return; }
    const auto message = midi_output_.push(byte.value);
    if (message.malformed) {
      midi_output_error_ = true;
    } else if (!message.bytes.empty()) {
      midi_output_error_ =
          !endpoint_->send_midi(message.bytes, midi_stream_frame(byte.completed_at));
    }
  }

  std::optional<std::uint64_t> midi_stream_frame(std::uint64_t tick) const noexcept {
    if (!first_dac_edge_) { return {}; }
    const auto elapsed = tick - std::min(*first_dac_edge_, tick);
    const auto remainder = elapsed % arm_reference_hz;
    return ((elapsed / arm_reference_hz) * rate_) +
           (((remainder * rate_) + arm_reference_hz - 1) / arm_reference_hz);
  }

  const std::uint32_t rate_;
  const std::optional<std::filesystem::path> capture_path_;
  std::optional<JackDacCapture> capture_;
  std::optional<JackEndpoint> endpoint_;
  std::optional<MidiClockAnchor> anchor_;
  std::optional<JackPcmFrame> pending_;
  MidiOutput midi_output_;
  std::optional<std::uint64_t> first_dac_edge_;
  std::optional<std::uint64_t> previous_edge_;
  bool cadence_error_{};
  bool overflow_{};
  bool midi_output_bound_{};
  bool midi_output_error_{};
  std::uint64_t last_report_{};
  bool observe_uart_{};
};

}

void run_jack_os(std::span<const char> bundle,
                 std::uint32_t sample_rate,
                 EepromInput eeprom,
                 std::optional<std::filesystem::path> dac_capture) {
  JackRun host(sample_rate, std::move(dac_capture));
  try {
    run_os(bundle, host.callbacks(), eeprom);
  } catch (...) {
    try {
      host.flush_capture();
    } catch (const std::exception &error) {
      std::clog << "JACK capture flush failed after firmware stopped (" << error.what() << ")\n";
    }
    throw;
  }
  host.flush_capture();
}

}
