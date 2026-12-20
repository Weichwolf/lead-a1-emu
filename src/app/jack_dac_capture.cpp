// SPDX-License-Identifier: GPL-3.0-only
#include "app/jack_dac_capture.hpp"

#include "vi/board/pcm_output.hpp"

#include <bit>
#include <cstdint>
#include <filesystem>
#include <ios>
#include <iostream>
#include <span>
#include <stdexcept>

namespace lead_a1 {
namespace {

template <typename Word> Word little_endian(Word word) noexcept {
  if constexpr (std::endian::native == std::endian::little) { return word; }
  return std::byteswap(word);
}

}

JackDacCapture::JackDacCapture(const std::filesystem::path &path, Capacity capacity)
    : stream_(path, std::ios::binary | std::ios::noreplace),
      records_(capacity.frames),
      midi_(capacity.midi_bytes) {
  if (!stream_) { throw std::runtime_error("Cannot create a new DAC capture file"); }
}

void JackDacCapture::receive(const PcmOutputFrame &frame) noexcept {
  if (size_ == records_.size()) {
    overflow_ = true;
    return;
  }
  records_[size_++] = {.completed_at = little_endian(frame.low.completed_at),
                       .words = {little_endian(frame.high.words[0]),
                                 little_endian(frame.low.words[0]),
                                 little_endian(frame.high.words[1]),
                                 little_endian(frame.low.words[1])}};
}

void JackDacCapture::receive_midi(std::uint8_t byte) noexcept {
  if (midi_size_ == midi_.size()) {
    overflow_ = true;
    return;
  }
  midi_[midi_size_++] = byte;
}

void JackDacCapture::flush() {
  if (overflow_) { throw std::runtime_error("Capture did not drain before the buffer filled"); }
  if (size_ != 0) {
    const auto records = std::as_bytes(std::span(records_).first(size_));
    stream_.write(reinterpret_cast<const char *>(records.data()),
                  static_cast<std::streamsize>(records.size()));
    stream_.flush();
    if (!stream_) { throw std::runtime_error("Cannot write complete DAC capture records"); }
    frames_written_ += size_;
    size_ = 0;
  }
  if (midi_size_ == 0) { return; }
  // A UART marker lets the reader measure the DAC window after a MIDI byte.
  for (auto byte : std::span(midi_).first(midi_size_)) {
    std::clog << "UART1 read byte " << static_cast<unsigned>(byte) << '\n';
  }
  std::clog.flush();
  midi_size_ = 0;
}

}
