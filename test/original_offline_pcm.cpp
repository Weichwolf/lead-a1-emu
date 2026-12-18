// SPDX-License-Identifier: GPL-3.0-only
#include "app/jack_dac_capture.hpp"
#include "host/eeprom_file.hpp"
#include "vi/board/audio_clock.hpp"
#include "vi/board/board_trace.hpp"
#include "vi/board/dac_serial.hpp"
#include "vi/board/mcu_startup_io.hpp"
#include "vi/firmware/os_start.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <ios>
#include <iostream>
#include <iterator>
#include <optional>
#include <span>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace lead_a1 {
namespace {

constexpr std::uint32_t rate = 48'000;
constexpr std::uint64_t sample_clocks = arm_reference_hz / rate;
constexpr std::uint64_t byte_clocks = arm_reference_hz * std::uint64_t{10} / 31'250;
constexpr std::uint64_t ready_reference = 88'564'249;
constexpr std::uint64_t slot_time = ready_reference + (2'048 * sample_clocks);
constexpr std::uint64_t note_time = slot_time + (128 * sample_clocks);
constexpr std::uint64_t release_time = note_time + (2'560 * sample_clocks);
constexpr std::uint64_t frames = 8'192;
constexpr std::array<std::uint8_t, 3> slot{0xb0, 115, 8};
constexpr std::array<std::uint8_t, 12> note_on{
    0x90, 60, 111, 0x90, 64, 111, 0x90, 67, 111, 0x90, 72, 111};
constexpr std::array<std::uint8_t, 12> note_off{0x80, 60, 0, 0x80, 64, 0, 0x80, 67, 0, 0x80, 72, 0};
constexpr auto midi = [] {
  std::array<std::uint8_t, slot.size() + note_on.size() + note_off.size()> bytes{};
  const auto selected = std::ranges::copy(slot, bytes.begin());
  const auto attack = std::ranges::copy(note_on, selected.out);
  std::ranges::copy(note_off, attack.out);
  return bytes;
}();

struct CaptureFinished {};

template <typename Word> Word little_endian(Word value) noexcept {
  if constexpr (std::endian::native == std::endian::little) { return value; }
  return std::byteswap(value);
}

class BoardTraceCapture {
public:
  explicit BoardTraceCapture(const std::filesystem::path &path)
      : output_(path, std::ios::binary | std::ios::noreplace) {
    constexpr std::string_view header = "A1TRACE1";
    output_.write(header.data(), static_cast<std::streamsize>(header.size()));
    verify();
  }

  [[nodiscard]] BoardTrace observer() noexcept {
    return {.owner = this, .observe = [](void *owner, const BoardTraceEvent &event) noexcept {
              static_cast<BoardTraceCapture *>(owner)->write(event);
            }};
  }

  void verify() const {
    if (!output_) { throw std::runtime_error("Cannot write the board trace"); }
  }

  void set_end(std::uint64_t last_sample) noexcept {
    if (last_dac_ && last_dac_->value == last_sample) { end_tick_ = last_dac_->tick; }
  }

  void finish() {
    if (!end_tick_) { throw std::logic_error("Missing board trace cutoff"); }
    write({.tick = *end_tick_, .value = events_, .address = 0, .kind = BoardTraceKind::finish});
    output_.flush();
    verify();
  }

private:
  struct Record {
    std::uint64_t tick;
    std::uint64_t value;
    std::uint32_t address;
    std::uint8_t kind;
    std::uint8_t transport;
    std::uint8_t width;
    std::uint8_t phase;
  };

  void write(const BoardTraceEvent &event) noexcept {
    if (end_tick_ && event.tick > *end_tick_) { return; }
    if (event.kind == BoardTraceKind::dac_delivery) { last_dac_ = event; }
    constexpr std::size_t record_bytes = 24;
    static_assert(sizeof(Record) == record_bytes);
    const Record record{.tick = little_endian(event.tick),
                        .value = little_endian(event.value),
                        .address = little_endian(event.address),
                        .kind = static_cast<std::uint8_t>(event.kind),
                        .transport = event.transport,
                        .width = event.width,
                        .phase = event.phase};
    output_.write(reinterpret_cast<const char *>(&record), sizeof(record));
    ++events_;
  }

  std::ofstream output_;
  std::optional<BoardTraceEvent> last_dac_;
  std::optional<std::uint64_t> end_tick_;
  std::uint64_t events_{};
};

class OfflinePcm {
public:
  OfflinePcm(const std::filesystem::path &output,
             const std::optional<std::filesystem::path> &trace,
             bool grouped)
      : capture_(output), grouped_(grouped) {
    if (trace) { trace_.emplace(*trace); }
  }

  [[nodiscard]] OsHostIo callbacks() noexcept {
    return {.sample_rate = rate,
            .owner = this,
            .start = [](void *owner) { static_cast<OfflinePcm *>(owner)->mark_ready(); },
            .poll =
                [](void *owner, McuStartupIo &board, std::uint64_t cycles) {
                  static_cast<OfflinePcm *>(owner)->poll(board, cycles);
                },
            .frame =
                [](void *owner, const DacSerialFrame &frame) noexcept {
                  auto &session = *static_cast<OfflinePcm *>(owner);
                  if (session.received_ < frames) {
                    session.capture_.receive(frame);
                    ++session.received_;
                    if (session.received_ == frames && session.trace_) {
                      session.trace_->set_end(frame.low.last_edge);
                    }
                  }
                },
            .board_trace = trace_ ? trace_->observer() : BoardTrace{},
            .group_sharc_application = grouped_};
  }

private:
  void mark_ready() {
    ready_time_ = std::chrono::steady_clock::now();
    ready_ = true;
  }

  void poll(McuStartupIo &board, std::uint64_t cycles) {
    if (!queued_) { schedule(board, cycles); }
    capture_.flush();
    if (trace_) { trace_->verify(); }
    if (bad_midi_) { throw std::runtime_error("Firmware consumed an unexpected MIDI byte"); }
    if (capture_.frames_written() == frames) {
      if (reads_ != midi.size()) { throw std::runtime_error("The MIDI sequence was incomplete"); }
      if (trace_) { trace_->finish(); }
      const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - ready_time_;
      std::clog << "Captured " << frames << " stamped DAC frames with " << reads_
                << " original UART1 reads in " << elapsed.count() << " s after readiness\n";
      throw CaptureFinished{};
    }
  }

  void schedule(McuStartupIo &board, std::uint64_t cycles) {
    if (!ready_ || cycles > slot_time) {
      throw std::runtime_error("Firmware readiness did not precede the fixed MIDI schedule");
    }
    board.bind_uart1_read(this, [](void *owner, std::uint8_t byte) noexcept {
      auto &session = *static_cast<OfflinePcm *>(owner);
      if (session.reads_ >= midi.size() || midi[session.reads_] != byte) {
        session.bad_midi_ = true;
        return;
      }
      session.capture_.receive_midi(byte);
      ++session.reads_;
    });
    board.queue_uart1_receive({.start = slot_time, .cycles_per_byte = byte_clocks}, slot);
    board.queue_uart1_receive({.start = note_time, .cycles_per_byte = byte_clocks}, note_on);
    board.queue_uart1_receive({.start = release_time, .cycles_per_byte = byte_clocks}, note_off);
    queued_ = true;
  }

  JackDacCapture capture_;
  std::optional<BoardTraceCapture> trace_;
  bool grouped_;
  std::chrono::steady_clock::time_point ready_time_;
  std::uint64_t received_{};
  std::size_t reads_{};
  bool ready_{};
  bool queued_{};
  bool bad_midi_{};
};

void check_trace_capture(const std::filesystem::path &output) {
  constexpr std::uint64_t end = 8;
  constexpr std::uint64_t last_sample = 6;
  constexpr std::uint32_t word = 0x92001;
  constexpr std::uint64_t dma_value = 0x123456789abc;
  constexpr std::uint8_t dma_width = 48;
  BoardTraceCapture capture(output);
  const auto sink = capture.observer();
  sink.emit({.tick = 4,
             .value = dma_value,
             .address = word,
             .kind = BoardTraceKind::boot_dma,
             .transport = 1,
             .width = dma_width,
             .phase = 1});
  sink.emit(
      {.tick = end, .value = last_sample, .address = 0, .kind = BoardTraceKind::dac_delivery});
  capture.set_end(last_sample);
  sink.emit({.tick = end, .value = 2, .address = 2, .kind = BoardTraceKind::sport_pad});
  sink.emit({.tick = end + 1, .value = 1, .address = 1, .kind = BoardTraceKind::flag});
  capture.finish();
}

std::vector<char> read_bundle(const std::filesystem::path &path) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) { throw std::runtime_error("Cannot open the original firmware bundle"); }
  return {std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
}

} // namespace
} // namespace lead_a1

int main(int argc, char **argv) try {
  if (argc == 3 && std::string_view(argv[1]) == "--check-trace-capture") {
    lead_a1::check_trace_capture(argv[2]);
    return 0;
  }
  if (argc < 4 || argc > 6) {
    throw std::invalid_argument(
        "Usage: original-offline-pcm BUNDLE EEPROM DAC [TRACE [scalar|paired]]");
  }
  const std::string_view mode = argc == 6 ? argv[5] : "paired";
  if (mode != "scalar" && mode != "paired") { throw std::invalid_argument("Invalid SHARC mode"); }
  const auto firmware = lead_a1::read_bundle(argv[1]);
  const auto eeprom = lead_a1::read_eeprom_image(argv[2]);
  const auto trace = argc >= 5 ? std::optional<std::filesystem::path>{argv[4]} : std::nullopt;
  lead_a1::OfflinePcm session(argv[3], trace, mode == "paired");
  lead_a1::run_os(firmware, session.callbacks(), {.bytes = eeprom});
  throw std::runtime_error("The VM returned before completing the fixed MIDI render");
} catch (const lead_a1::CaptureFinished &) { return 0; } catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
