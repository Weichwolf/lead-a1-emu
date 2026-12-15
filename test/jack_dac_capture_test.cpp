// SPDX-License-Identifier: GPL-3.0-only
#include "app/jack_dac_capture.hpp"
#include "vi/board/dac_serial.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <span>
#include <stdexcept>
#include <string>

namespace {

constexpr lead_a1::DacSerialFrame frame{
    .high = {.words = {0x89abcdef, 0x76543210}, .last_edge = 19},
    .low = {.words = {0x01234567, 0xfedcba98}, .last_edge = 0x0102030405060708ULL}};

void check(bool result, const char *message) {
  if (!result) { throw std::runtime_error(message); }
}

void verify_payload(const std::filesystem::path &path) {
  constexpr std::array<unsigned char, 24> expected{0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01,
                                                   0xef, 0xcd, 0xab, 0x89, 0x67, 0x45, 0x23, 0x01,
                                                   0x10, 0x32, 0x54, 0x76, 0x98, 0xba, 0xdc, 0xfe};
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
    capture.receive(frame);
    check(std::filesystem::file_size(path) == 0, "The DAC callback did file I/O");
    capture.flush();
    capture.flush();
    verify_payload(path);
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

}

int main(int argc, char **argv) try {
  check(argc == 3, "Expected two absent output paths");
  const std::span<char *const> arguments(argv, static_cast<std::size_t>(argc));
  verify_publish_and_refuse_overwrite(arguments[1]);
  verify_overflow(arguments[2]);
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
