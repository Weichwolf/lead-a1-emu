// SPDX-License-Identifier: GPL-3.0-only
#include "host/linux/jack/endpoint.hpp"

#include "host/linux/jack/pcm_prefill.hpp"
#include "host/linux/jack/spsc_ring.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <jack/jack.h>
#include <jack/midiport.h>
#include <jack/types.h>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>

namespace lead_a1 {
namespace {

using Client = std::unique_ptr<jack_client_t, decltype(&jack_client_close)>;
constexpr unsigned int frame_time_bits = std::numeric_limits<jack_nframes_t>::digits;
constexpr auto frame_time_modulus = std::uint64_t{1} << frame_time_bits;
constexpr std::array audio_names{"out_1", "out_2", "out_3", "out_4"};

Client open_client() {
  jack_status_t status{};
  Client handle(jack_client_open("lead-a1-emu", JackNoStartServer, &status), jack_client_close);
  if (!handle) { throw std::runtime_error("Open JACK client: " + std::to_string(status)); }
  return handle;
}

std::size_t pcm_capacity(jack_client_t *client) {
  constexpr unsigned int buffered_blocks = 4;
  const auto frames = jack_get_buffer_size(client);
  if (frames == 0) { throw std::runtime_error("JACK reported an empty buffer"); }
  return static_cast<std::size_t>(frames) * buffered_blocks;
}

constexpr std::size_t max_midi_bytes = 4096;

jack_port_t *
port(jack_client_t *client, const char *name, const char *format, unsigned long flags) {
  auto *published = jack_port_register(client, name, format, flags, 0);
  if (published == nullptr) {
    throw std::runtime_error(std::string("Register JACK port: ") + name);
  }
  return published;
}

}

struct JackEndpoint::Impl {
  static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
  static_assert(std::atomic<std::int64_t>::is_always_lock_free);
  static_assert(std::atomic<bool>::is_always_lock_free);

  Impl(unsigned int rate, bool observe) : Impl(rate, observe, open_client()) {}

  Impl(unsigned int rate, bool observe, Client opened)
      : expected_rate(rate),
        observe_reserve(observe),
        prefill(pcm_capacity(opened.get())),
        pcm(prefill.target()),
        midi(max_midi_bytes),
        handle(opened.get()),
        client(std::move(opened)) {
    if (rate == 0 || jack_get_sample_rate(client.get()) != expected_rate) {
      throw std::runtime_error("JACK sample rate differs from the VM output rate");
    }
    input = port(client.get(), "midi_in", JACK_DEFAULT_MIDI_TYPE, JackPortIsInput);
    for (std::size_t index = 0; index < outputs.size(); ++index) {
      outputs[index] =
          port(client.get(), audio_names[index], JACK_DEFAULT_AUDIO_TYPE, JackPortIsOutput);
    }
    jack_on_shutdown(client.get(), stopped, this);
    if (jack_set_process_callback(client.get(), process, this) != 0 ||
        jack_set_xrun_callback(client.get(), xrun, this) != 0 ||
        jack_set_sample_rate_callback(client.get(), rate_changed, this) != 0 ||
        jack_activate(client.get()) != 0) {
      throw std::runtime_error("Activate JACK client");
    }
  }

  ~Impl() { static_cast<void>(jack_deactivate(client.get())); }

  static void stopped(void *owner) noexcept {
    static_cast<Impl *>(owner)->shutdown.store(true, std::memory_order_relaxed);
  }

  static int xrun(void *owner) noexcept {
    static_cast<Impl *>(owner)->xruns.fetch_add(1, std::memory_order_relaxed);
    return 0;
  }

  static int rate_changed(jack_nframes_t rate, void *owner) noexcept {
    auto &self = *static_cast<Impl *>(owner);
    if (rate != self.expected_rate) { self.changed.store(true, std::memory_order_relaxed); }
    return 0;
  }

  static int process(jack_nframes_t frames, void *owner) noexcept {
    auto &self = *static_cast<Impl *>(owner);
    self.begin_period();
    const auto output_started = self.prefill.ready(self.pcm.read_space());
    if (self.observe_reserve && output_started) { self.sample_reserve(frames); }
    self.capture(frames);
    self.render(frames, output_started);
    return 0;
  }

  void begin_period() noexcept {
    const auto time = jack_last_frame_time(handle);
    if (time < last_time) { epoch += frame_time_modulus; }
    last_time = time;
  }

  void capture(jack_nframes_t frames) noexcept {
    auto *buffer = jack_port_get_buffer(input, frames);
    const auto period_start = epoch + last_time;
    const auto events = jack_midi_get_event_count(buffer);
    for (std::uint32_t index = 0; index < events; ++index) {
      jack_midi_event_t event{};
      if (jack_midi_event_get(&event, buffer, index) != 0 || event.time >= frames ||
          event.size > midi.write_space()) {
        dropped.fetch_add(1, std::memory_order_relaxed);
        continue;
      }
      for (const auto value : std::span(event.buffer, event.size)) {
        const JackMidiByte byte{
            .period_start = period_start, .frame = period_start + event.time, .byte = value};
        static_cast<void>(midi.send(std::span(&byte, 1)));
      }
    }
  }

  void render(jack_nframes_t frames, bool output_started) noexcept {
    std::array<float *, audio_names.size()> buffers{};
    for (std::size_t channel = 0; channel < buffers.size(); ++channel) {
      buffers[channel] = static_cast<float *>(jack_port_get_buffer(outputs[channel], frames));
    }
    std::size_t ready{};
    for (; output_started && ready < frames; ++ready) {
      JackPcmFrame frame{};
      if (!pcm.receive(frame)) { break; }
      for (std::size_t channel = 0; channel < buffers.size(); ++channel) {
        buffers[channel][ready] = frame[channel];
      }
    }
    for (auto *buffer : buffers) { std::fill(buffer + ready, buffer + frames, 0.0F); }
    if (frames > ready) { empty.fetch_add(frames - ready, std::memory_order_relaxed); }
    if (observe_reserve && output_started) {
      active_periods.fetch_add(1, std::memory_order_relaxed);
      if (ready < frames) { underfilled_periods.fetch_add(1, std::memory_order_release); }
    }
  }

  void sample_reserve(jack_nframes_t frames) noexcept {
    const auto queued = pcm.read_space();
    const auto reserve = static_cast<std::int64_t>(queued) - frames;
    const auto previous = minimum_reserve.load(std::memory_order_relaxed);
    if (reserve < previous) {
      reserve_sequence.fetch_add(1);
      minimum_period.store(epoch + last_time);
      minimum_reserve.store(reserve);
      reserve_sequence.fetch_add(1);
    }
  }

  [[nodiscard]] std::optional<JackPcmReserve> reserve() const noexcept {
    const auto sequence = reserve_sequence.load();
    const auto frames = minimum_reserve.load();
    const auto period = minimum_period.load();
    if (sequence == 0 || (sequence & 1) != 0 || reserve_sequence.load() != sequence) { return {}; }
    return JackPcmReserve{.frames = frames, .period_start = period};
  }

  const unsigned int expected_rate;
  const bool observe_reserve;
  PcmPrefill prefill;
  SpscRing<JackPcmFrame> pcm;
  SpscRing<JackMidiByte> midi;
  jack_port_t *input{};
  std::array<jack_port_t *, audio_names.size()> outputs{};
  std::atomic<std::uint64_t> empty;
  std::atomic<std::uint64_t> dropped;
  std::atomic<std::uint64_t> xruns;
  std::atomic<std::uint64_t> active_periods;
  std::atomic<std::uint64_t> underfilled_periods;
  // Sequential consistency keeps the frame position paired with its reserve.
  std::atomic<std::uint64_t> reserve_sequence;
  std::atomic<std::uint64_t> minimum_period;
  std::atomic<std::int64_t> minimum_reserve{std::numeric_limits<std::int64_t>::max()};
  std::atomic<bool> changed;
  std::atomic<bool> shutdown;
  jack_nframes_t last_time{};
  std::uint64_t epoch{};
  jack_client_t *const handle;
  // Close the client before any state used by its callbacks is destroyed.
  Client client;
};

JackEndpoint::JackEndpoint(unsigned int sample_rate, bool observe_reserve)
    : impl_(std::make_unique<Impl>(sample_rate, observe_reserve)) {}

JackEndpoint::~JackEndpoint() = default;

std::size_t JackEndpoint::send(std::span<const JackPcmFrame> frames) noexcept {
  return impl_->pcm.send(frames);
}

std::optional<JackMidiByte> JackEndpoint::receive() noexcept {
  JackMidiByte byte;
  if (!impl_->midi.receive(byte)) { return {}; }
  return byte;
}

JackStatus JackEndpoint::status() const noexcept {
  return {.empty_output_frames = impl_->empty.load(std::memory_order_relaxed),
          .dropped_midi_events = impl_->dropped.load(std::memory_order_relaxed),
          .xruns = impl_->xruns.load(std::memory_order_relaxed),
          .sample_rate_changed = impl_->changed.load(std::memory_order_relaxed),
          .shutdown = impl_->shutdown.load(std::memory_order_relaxed)};
}

JackPcmStatus JackEndpoint::pcm_status() const noexcept {
  const auto underfilled = impl_->underfilled_periods.load(std::memory_order_acquire);
  return {.active_periods = impl_->active_periods.load(std::memory_order_relaxed),
          .underfilled_periods = underfilled,
          .minimum_reserve = impl_->reserve()};
}

}
