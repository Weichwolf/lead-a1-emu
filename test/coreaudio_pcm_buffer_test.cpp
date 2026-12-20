// SPDX-License-Identifier: GPL-3.0-only
#include "host/audio/dac_pcm.hpp"
#include "host/macos/audio/output.hpp"
#include "host/macos/audio/pcm_buffer.hpp"
#include "vi/board/pcm_output.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <span>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>

namespace {

void check_buffer() {
  lead_a1::PcmOutputFrame dac{};
  constexpr std::array<std::uint32_t, 2> left_words{0x400000ff, 0x200000ff};
  constexpr std::array<std::uint32_t, 2> right_words{0xc00000ff, 0xe00000ff};
  dac.high.words = left_words;
  dac.low.words = right_words;
  const auto pcm = lead_a1::dac_pcm(dac);
  constexpr std::array expected_pcm{0.5F, -0.5F, 0.25F, -0.25F};
  if (pcm != expected_pcm) { throw std::runtime_error("Unexpected signed DAC PCM samples"); }

  lead_a1::CoreAudioPcmBuffer buffer(2);
  constexpr lead_a1::CoreAudioFrame second_frame{-0.25F, 0.75F};
  if (!buffer.send({pcm[0], pcm[1]}) || !buffer.send(second_frame) || buffer.queued() != 2) {
    throw std::runtime_error("CoreAudio queue rejected authored PCM");
  }
  std::array<float, 6> output{8, 8, 8, 8, 8, 8};
  constexpr std::array expected_output{0.5F, -0.5F, -0.25F, 0.75F, 0.0F, 0.0F};
  if (buffer.render(output) != 2 || output != expected_output || buffer.underrun_frames() != 1) {
    throw std::runtime_error("CoreAudio output did not preserve stereo PCM and silence fill");
  }
}

constexpr std::size_t queue_capacity = 255;
constexpr std::size_t stereo = 2;
constexpr std::size_t callback_limit = 128;

lead_a1::CoreAudioFrame authored_frame(std::size_t sequence) {
  constexpr auto scale = 1.0F / 16384.0F;
  const auto left = scale * static_cast<float>(sequence + 1);
  return {left, -0.5F * left};
}

void check_samples(std::span<const float> samples, std::size_t first, std::size_t supplied) {
  for (std::size_t index = 0; index < samples.size() / stereo; ++index) {
    const auto expected =
        index < supplied ? authored_frame(first + index) : lead_a1::CoreAudioFrame{};
    if (samples[stereo * index] != expected[0] || samples[(stereo * index) + 1] != expected[1]) {
      throw std::runtime_error("CoreAudio callback changed PCM order, channels or silence fill");
    }
  }
}

struct CallbackLoad {
  std::size_t offered;
  std::size_t accepted;
  std::size_t requested;
  std::size_t supplied;
};

void check_load(std::string_view name, std::span<const CallbackLoad> loads) {
  lead_a1::CoreAudioPcmBuffer buffer(queue_capacity);
  std::array<float, (stereo * callback_limit) + 1> output{};
  std::size_t sent = 0;
  std::size_t played = 0;
  std::size_t missing = 0;
  constexpr auto iterations = 32U;
  for (auto cycle = 0U; cycle < iterations; ++cycle) {
    for (const auto [offered, accepted, requested, supplied] : loads) {
      for (std::size_t attempt = 0; attempt < offered; ++attempt) {
        const auto written = buffer.send(authored_frame(sent));
        if (written != (attempt < accepted)) {
          throw std::runtime_error(std::string(name) + ": unexpected CoreAudio queue admission");
        }
        if (written) { ++sent; }
      }
      constexpr auto untouched = 2.0F;
      output.fill(untouched);
      auto samples = std::span(output).first(stereo * requested);
      missing += requested - supplied;
      if (buffer.render(samples) != supplied || buffer.underrun_frames() != missing ||
          buffer.queued() != sent - played - supplied || output[samples.size()] != untouched) {
        throw std::runtime_error(std::string(name) + ": unexpected CoreAudio callback extent");
      }
      check_samples(samples, played, supplied);
      played += supplied;
    }
  }
  if (sent != played) { throw std::runtime_error("CoreAudio load left unconsumed PCM"); }
}

void check_callback_loads() {
  constexpr std::array steady{
      CallbackLoad{.offered = 64, .accepted = 64, .requested = 64, .supplied = 64},
      CallbackLoad{.offered = 128, .accepted = 128, .requested = 128, .supplied = 128}};
  constexpr std::array burst{
      CallbackLoad{.offered = 150, .accepted = 150, .requested = 60, .supplied = 60},
      CallbackLoad{.offered = 0, .accepted = 0, .requested = 90, .supplied = 90}};
  constexpr std::array starved{
      CallbackLoad{.offered = 32, .accepted = 32, .requested = 64, .supplied = 32},
      CallbackLoad{.offered = 0, .accepted = 0, .requested = 90, .supplied = 0},
      CallbackLoad{.offered = 96, .accepted = 96, .requested = 60, .supplied = 60},
      CallbackLoad{.offered = 0, .accepted = 0, .requested = 36, .supplied = 36}};
  constexpr std::array pressure{
      CallbackLoad{.offered = 300, .accepted = 255, .requested = 64, .supplied = 64},
      CallbackLoad{.offered = 90, .accepted = 64, .requested = 90, .supplied = 90},
      CallbackLoad{.offered = 0, .accepted = 0, .requested = 127, .supplied = 127},
      CallbackLoad{.offered = 26, .accepted = 26, .requested = 64, .supplied = 64}};
  check_load("Steady callback load", steady);
  check_load("Variable callback size after a burst", burst);
  check_load("Underrun and recovery", starved);
  check_load("Queue backpressure and wraparound", pressure);
}

void check_concurrent_transfer() {
  constexpr std::size_t frames = 8192;
  lead_a1::CoreAudioPcmBuffer buffer(queue_capacity);
  const std::jthread producer([&buffer](const std::stop_token &stop) {
    for (std::size_t sent = 0; sent < frames && !stop.stop_requested();) {
      if (buffer.send(authored_frame(sent))) {
        ++sent;
      } else {
        std::this_thread::yield();
      }
    }
  });
  std::array<float, stereo * callback_limit> output{};
  constexpr std::array<std::size_t, 2> callback_sizes{60, 90};
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  for (std::size_t played = 0, callback = 0; played < frames;) {
    if (std::chrono::steady_clock::now() >= deadline) {
      throw std::runtime_error("Concurrent CoreAudio PCM transfer did not complete");
    }
    const auto request =
        std::min(frames - played, callback_sizes[callback % callback_sizes.size()]);
    if (buffer.queued() < request) {
      std::this_thread::yield();
      continue;
    }
    auto samples = std::span(output).first(stereo * request);
    if (buffer.render(samples) != request || buffer.underrun_frames() != 0) {
      throw std::runtime_error("CoreAudio underrun after sufficient PCM was queued");
    }
    check_samples(samples, played, request);
    played += request;
    ++callback;
  }
}

void check_default_device() {
  constexpr std::uint32_t rate = 48'000;
  lead_a1::CoreAudioOutput output(rate);
  // Fill the queue with silence, then verify that the device drains it.
  constexpr lead_a1::CoreAudioFrame silence{};
  while (output.send(silence)) {}
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (output.underrun_frames() == 0) {
    output.service();
    if (std::chrono::steady_clock::now() >= deadline) {
      throw std::runtime_error("The default CoreAudio device did not drain its PCM queue");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

}

int main(int argc, char **argv) try {
  check_buffer();
  check_callback_loads();
  check_concurrent_transfer();
  if (argc == 2 && std::string_view(argv[1]) == "--default-device") { check_default_device(); }
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
