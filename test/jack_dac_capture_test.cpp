// SPDX-License-Identifier: GPL-3.0-only
#include "app/jack_dac_capture.hpp"
#include "vi/board/pcm_output.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <span>
#include <sstream>
#include <stdexcept>
#include <streambuf>
#include <string>
#include <system_error>

namespace {

constexpr lead_a1::PcmOutputFrame frame{
    .high = {.words = {0x89abcdef, 0x76543210}, .completed_at = 19},
    .low = {.words = {0x01234567, 0xfedcba98}, .completed_at = 0x0102030405060708ULL}};

void check(bool result, const char *message) {
  if (!result) { throw std::runtime_error(message); }
}

constexpr auto record_bytes = sizeof(std::uint64_t) + (4 * sizeof(std::uint32_t));

class MidiLog final : public std::stringbuf {
public:
  explicit MidiLog(const std::filesystem::path &path) : path_(path) {}

  [[nodiscard]] std::uintmax_t published_dac_bytes() const { return bytes_; }

private:
  int sync() override {
    std::error_code error;
    bytes_ = std::filesystem::file_size(path_, error);
    return error ? -1 : std::stringbuf::sync();
  }

  const std::filesystem::path &path_;
  std::uintmax_t bytes_{};
};

void verify_payload(const std::filesystem::path &path) {
  constexpr std::array<unsigned char, record_bytes> expected{
      0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0xef, 0xcd, 0xab, 0x89,
      0x67, 0x45, 0x23, 0x01, 0x10, 0x32, 0x54, 0x76, 0x98, 0xba, 0xdc, 0xfe};
  std::array<char, expected.size()> observed{};
  std::ifstream stream(path, std::ios::binary);
  stream.read(observed.data(), static_cast<std::streamsize>(observed.size()));
  check(stream.good() && stream.peek() == std::char_traits<char>::eof() &&
            std::ranges::equal(std::as_bytes(std::span(expected)),
                               std::as_bytes(std::span(observed))),
        "DAC capture differs from the expected wire words and last edge");
}

void verify_publish_and_refuse_overwrite(const std::filesystem::path &path) {
  {
    lead_a1::JackDacCapture capture(path);
    MidiLog midi(path);
    const auto restore_clog = [](std::streambuf *prior) { std::clog.rdbuf(prior); };
    const std::unique_ptr<std::streambuf, decltype(restore_clog)> prior(std::clog.rdbuf(&midi),
                                                                        restore_clog);
    capture.receive(frame);
    constexpr std::uint8_t note = 64;
    capture.receive_midi(note);
    check(std::filesystem::file_size(path) == 0 && midi.str().empty(),
          "A capture callback did file or log I/O");
    capture.flush();
    capture.flush();
    verify_payload(path);
    check(midi.str() == "UART1 read byte 64\n" && midi.published_dac_bytes() == record_bytes,
          "The UART read was published before the DAC records from the same boundary");
  }
  bool rejected = false;
  try {
    const lead_a1::JackDacCapture duplicate(path);
  } catch (const std::runtime_error &) { rejected = true; }
  check(rejected, "A DAC capture overwrote an existing file");
  verify_payload(path);
}

void verify_overflow(const std::filesystem::path &path) {
  lead_a1::JackDacCapture capture(path);
  constexpr std::size_t excessive_frames = 1'024;
  for (std::size_t index = 0; index < excessive_frames; ++index) { capture.receive(frame); }
  bool rejected = false;
  try {
    capture.flush();
  } catch (const std::runtime_error &) { rejected = true; }
  check(rejected && std::filesystem::file_size(path) == 0, "A truncated DAC capture was accepted");
}

void verify_deferred_replay(const std::filesystem::path &path) {
  constexpr std::size_t frames = 49'152;
  constexpr std::size_t midi_bytes = 609;
  lead_a1::JackDacCapture capture(path, {.frames = frames, .midi_bytes = midi_bytes});
  MidiLog midi(path);
  const auto restore_clog = [](std::streambuf *prior) { std::clog.rdbuf(prior); };
  const std::unique_ptr<std::streambuf, decltype(restore_clog)> prior(std::clog.rdbuf(&midi),
                                                                      restore_clog);
  for (std::size_t index = 0; index < frames; ++index) { capture.receive(frame); }
  constexpr std::uint8_t sample_byte = 64;
  std::string expected_midi;
  for (std::size_t index = 0; index < midi_bytes; ++index) {
    capture.receive_midi(sample_byte);
    expected_midi += "UART1 read byte 64\n";
  }
  check(std::filesystem::file_size(path) == 0 && midi.str().empty(),
        "Offline capture published data before the render ended");
  capture.flush();
  check(capture.frames_written() == frames && midi.published_dac_bytes() == frames * record_bytes &&
            midi.str() == expected_midi,
        "Offline capture failed to publish the complete DAC and MIDI records");
}

}

int main(int argc, char **argv) try {
  check(argc == 4, "Expected three absent output paths");
  const std::span<char *const> arguments(argv, static_cast<std::size_t>(argc));
  verify_publish_and_refuse_overwrite(arguments[1]);
  verify_overflow(arguments[2]);
  verify_deferred_replay(arguments[3]);
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
