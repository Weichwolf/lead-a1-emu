// SPDX-License-Identifier: GPL-3.0-only
#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <fstream>
#include <iostream>
#include <jack/jack.h>
#include <jack/midiport.h>
#include <jack/types.h>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace {

using Client = std::unique_ptr<jack_client_t, decltype(&jack_client_close)>;
using Frame = std::array<float, 4>;

enum class Message : std::uint8_t { idle, slot_a, note_on, note_off };

void check(bool condition, const char *message) {
  if (!condition) { throw std::runtime_error(message); }
}

struct Capture {
  std::uint64_t frame;
  std::array<std::uint32_t, 4> samples;
};

static_assert(sizeof(Capture) == sizeof(Capture::frame) + sizeof(Capture::samples));
static_assert(std::atomic<Message>::is_always_lock_free);
static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
static_assert(std::atomic<std::size_t>::is_always_lock_free);

template <typename Word> Word little_endian(Word word) noexcept {
  if constexpr (std::endian::native == std::endian::little) { return word; }
  return std::byteswap(word);
}

struct Peer {
  jack_client_t *client{};
  jack_port_t *midi{};
  std::array<jack_port_t *, 4> audio{};
  std::vector<Capture> capture;
  std::size_t count{};
  bool overflow{};
  std::atomic<Message> request;
  std::atomic<Message> published;
  std::atomic<std::uint64_t> published_at;
  std::atomic<std::uint64_t> held_frames;
  std::atomic<std::size_t> received;
  std::atomic<bool> failed;

  static int process(jack_nframes_t frames, void *owner) noexcept {
    auto &peer = *static_cast<Peer *>(owner);
    const auto phase = peer.send(frames);
    peer.receive(frames, phase);
    return 0;
  }

  static void shutdown(void *owner) noexcept {
    static_cast<Peer *>(owner)->failed.store(true, std::memory_order_release);
  }

  Message send(jack_nframes_t frames) noexcept {
    auto *buffer = jack_port_get_buffer(midi, frames);
    jack_midi_clear_buffer(buffer);
    const auto phase = request.load(std::memory_order_acquire);
    if (phase == published.load(std::memory_order_relaxed)) { return phase; }
    constexpr std::array<std::array<jack_midi_data_t, 3>, 4> messages{
        {{}, {0xb0, 115, 8}, {0x90, 64, 111}, {0x80, 64, 0}}};
    const auto &message = messages[static_cast<std::size_t>(phase)];
    if (jack_midi_event_write(buffer, 0, message.data(), message.size()) != 0) {
      failed.store(true, std::memory_order_release);
    }
    published_at.store(jack_last_frame_time(client), std::memory_order_relaxed);
    published.store(phase, std::memory_order_release);
    return phase;
  }

  void receive(jack_nframes_t frames, Message phase) noexcept {
    std::array<const float *, 4> buffers{};
    for (std::size_t channel = 0; channel < buffers.size(); ++channel) {
      buffers[channel] = static_cast<const float *>(jack_port_get_buffer(audio[channel], frames));
    }
    const std::uint64_t start = jack_last_frame_time(client);
    const auto before = count;
    std::uint64_t audible{};
    constexpr auto floor = 0.0003F;
    for (jack_nframes_t offset = 0; offset < frames; ++offset) {
      const Frame samples{
          buffers[0][offset], buffers[1][offset], buffers[2][offset], buffers[3][offset]};
      if (std::ranges::all_of(samples, [](float value) { return value == 0.0F; })) { continue; }
      if (count == capture.size()) {
        overflow = true;
        continue;
      }
      Capture record{.frame = little_endian(start + offset), .samples = {}};
      std::ranges::transform(samples, record.samples.begin(), [](float value) {
        return little_endian(std::bit_cast<std::uint32_t>(value));
      });
      capture[count++] = record;
      audible += static_cast<std::uint64_t>(
          std::ranges::any_of(samples, [](float value) { return std::fabs(value) >= floor; }));
    }
    if (phase == Message::note_on && audible != 0) {
      static_cast<void>(held_frames.fetch_add(audible, std::memory_order_release));
    }
    if (count != before) { received.store(count, std::memory_order_release); }
  }
};

void connect(Client &client, Peer &peer) {
  peer.client = client.get();
  peer.midi = jack_port_register(client.get(), "midi", JACK_DEFAULT_MIDI_TYPE, JackPortIsOutput, 0);
  check(peer.midi != nullptr, "Register JACK test MIDI output");
  for (std::size_t channel = 0; channel < peer.audio.size(); ++channel) {
    const auto name = "in_" + std::to_string(channel + 1);
    peer.audio[channel] =
        jack_port_register(client.get(), name.c_str(), JACK_DEFAULT_AUDIO_TYPE, JackPortIsInput, 0);
    check(peer.audio[channel] != nullptr, "Register JACK test audio input");
  }
  jack_on_shutdown(client.get(), Peer::shutdown, &peer);
  check(jack_set_process_callback(client.get(), Peer::process, &peer) == 0 &&
            jack_activate(client.get()) == 0,
        "Activate JACK test peer");
  check(jack_connect(client.get(), jack_port_name(peer.midi), "lead-a1-emu:midi_in") == 0,
        "Connect the test peer to the firmware MIDI port");
  for (std::size_t channel = 0; channel < peer.audio.size(); ++channel) {
    const auto source = "lead-a1-emu:out_" + std::to_string(channel + 1);
    check(jack_connect(client.get(), source.c_str(), jack_port_name(peer.audio[channel])) == 0,
          "Connect the firmware PCM output to the test peer");
  }
}

void expect_command(std::string_view expected) {
  std::string command;
  check(static_cast<bool>(std::getline(std::cin, command)) && command == expected,
        "Unexpected JACK test command");
}

template <typename Condition>
void wait_for(const Peer &peer, Condition condition, std::chrono::seconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  constexpr std::chrono::milliseconds poll{20};
  while (!condition() && !peer.failed.load(std::memory_order_acquire) &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(poll);
  }
  check(!peer.failed.load(std::memory_order_acquire) && condition(),
        "JACK test peer did not advance");
}

void send(Peer &peer, Message message, std::string_view command) {
  expect_command(command);
  peer.request.store(message, std::memory_order_release);
  constexpr std::chrono::seconds midi_deadline{5};
  wait_for(
      peer,
      [&] { return peer.published.load(std::memory_order_acquire) == message; },
      midi_deadline);
  std::cout << command << ' ' << peer.published_at.load(std::memory_order_relaxed) << '\n'
            << std::flush;
}

void run(const char *path) {
  Peer peer;
  jack_status_t status{};
  Client client(jack_client_open("lead-a1-firmware-test", JackNoStartServer, &status),
                jack_client_close);
  check(client != nullptr, "Open the isolated JACK server");
  constexpr std::size_t capacity_seconds = 4;
  peer.capture.resize(capacity_seconds * jack_get_sample_rate(client.get()));
  connect(client, peer);
  std::cout << "ready\n" << std::flush;
  send(peer, Message::slot_a, "slot-a");
  send(peer, Message::note_on, "note-on");
  constexpr std::uint64_t minimum_held_frames = 256;
  constexpr std::chrono::minutes note_deadline{20};
  wait_for(
      peer,
      [&] { return peer.held_frames.load(std::memory_order_acquire) >= minimum_held_frames; },
      note_deadline);
  std::cout << "held\n" << std::flush;
  send(peer, Message::note_off, "note-off");
  std::string operation;
  std::size_t expected{};
  check(static_cast<bool>(std::cin >> operation >> expected) && operation == "finish" &&
            expected > 0,
        "Expected the size of the final audio capture");
  constexpr std::chrono::seconds capture_deadline{15};
  wait_for(
      peer,
      [&] { return peer.received.load(std::memory_order_acquire) >= expected; },
      capture_deadline);
  check(jack_deactivate(client.get()) == 0, "Deactivate the JACK test peer");
  check(!peer.overflow, "JACK test PCM capture overflow");
  std::ofstream output(path, std::ios::binary | std::ios::noreplace);
  output.write(reinterpret_cast<const char *>(peer.capture.data()),
               static_cast<std::streamsize>(peer.count * sizeof(Capture)));
  output.close();
  check(output.good(), "Save the independent JACK capture");
}

}

int main(int argc, char **argv) try {
  check(argc == 2, "Expected a new JACK capture path");
  run(argv[1]);
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
