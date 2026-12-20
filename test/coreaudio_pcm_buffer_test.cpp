// SPDX-License-Identifier: GPL-3.0-only
#include "host/audio/dac_pcm.hpp"
#include "host/macos/audio/output.hpp"
#include "host/macos/audio/pcm_buffer.hpp"
#include "vi/board/dac_serial.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <thread>

namespace {

void check_buffer() {
  lead_a1::DacSerialFrame dac{};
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
  if (argc == 2 && std::string_view(argv[1]) == "--default-device") { check_default_device(); }
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
