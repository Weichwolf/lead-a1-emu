// SPDX-License-Identifier: GPL-3.0-only
#include "app/jack_dac_capture.hpp"
#include "host/arm_native.hpp"
#include "host/eeprom_file.hpp"
#include "host/sharc_native.hpp"
#include "offline_midi_workload.hpp"
#include "vi/board/audio_clock.hpp"
#include "vi/board/board_trace.hpp"
#include "vi/board/mcu_startup_io.hpp"
#include "vi/board/pcm_output.hpp"
#include "vi/firmware/os_start.hpp"

#if defined(__APPLE__)
#include <libproc.h>
#include <sys/resource.h>
#include <unistd.h>
#endif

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
#include <utility>
#include <vector>

namespace lead_a1 {
namespace {

constexpr std::uint64_t sample_clocks = arm_reference_hz / offline_pcm_rate;
constexpr std::uint64_t byte_clocks = arm_reference_hz * std::uint64_t{10} / 31'250;
constexpr std::uint64_t ready_reference = 88'564'249;
constexpr std::size_t midi_message_bytes = 3;

std::uint64_t board_tick(std::uint64_t frame) noexcept {
  return ready_reference + (frame * sample_clocks);
}

struct CaptureFinished {};

struct HostWork {
  std::uint64_t cycles;
  std::uint64_t instructions;
};

std::optional<HostWork> process_work() noexcept {
#if defined(__APPLE__)
  rusage_info_v4 usage{};
  if (proc_pid_rusage(getpid(), RUSAGE_INFO_V4, reinterpret_cast<rusage_info_t *>(&usage)) == 0) {
    return HostWork{.cycles = usage.ri_cycles, .instructions = usage.ri_instructions};
  }
#endif
  return std::nullopt;
}

void report_host_work(std::optional<HostWork> start,
                      std::optional<HostWork> end,
                      std::uint64_t frames) {
  if (!start || !end || frames == 0 || end->cycles <= start->cycles ||
      end->instructions <= start->instructions) {
    std::clog << "Host process render counters unavailable\n";
    return;
  }
  constexpr double billion = 1'000'000'000.0;
  const auto cycles = end->cycles - start->cycles;
  const auto instructions = end->instructions - start->instructions;
  const auto count = static_cast<double>(frames);
  constexpr double million = 1'000'000.0;
  std::clog << "Host process render cycles=" << cycles << " instructions=" << instructions
            << " cycles_per_frame=" << static_cast<double>(cycles) / count
            << " instructions_per_frame=" << static_cast<double>(instructions) / count
            << " frames_per_million_instructions="
            << million * count / static_cast<double>(instructions)
            << " frames_per_billion_cycles=" << billion * count / static_cast<double>(cycles)
            << '\n';
}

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
             OfflineMidiWorkload workload)
      : capture_(output,
                 {.frames = static_cast<std::size_t>(workload.frames),
                  .midi_bytes = workload.messages.size() * midi_message_bytes}),
        workload_(std::move(workload)) {
    if (trace) { trace_.emplace(*trace); }
  }

  [[nodiscard]] OsHostIo callbacks() noexcept {
    return {.sample_rate = offline_pcm_rate,
            .owner = this,
            .start = [](void *owner) { static_cast<OfflinePcm *>(owner)->mark_ready(); },
            .poll =
                [](void *owner, McuStartupIo &board, std::uint64_t cycles) {
                  static_cast<OfflinePcm *>(owner)->poll(board, cycles);
                },
            .frame =
                [](void *owner, const PcmOutputFrame &frame) noexcept {
                  auto &session = *static_cast<OfflinePcm *>(owner);
                  if (session.received_ < session.workload_.frames) {
                    session.capture_.receive(frame);
                    ++session.received_;
                    if (session.received_ == session.workload_.frames && session.trace_) {
                      session.trace_->set_end(frame.low.completed_at);
                    }
                  }
                },
            .board_trace = trace_ ? trace_->observer() : BoardTrace{}};
  }

private:
  void mark_ready() {
    ready_work_ = process_work();
    ready_time_ = std::chrono::steady_clock::now();
    startup_arm_objects_ = arm_native_objects_built();
    startup_sharc_objects_ = sharc_native_objects_built();
    ready_ = true;
  }

  void poll(McuStartupIo &board, std::uint64_t cycles) {
    if (queued_ && received_ == serviced_) {
      throw std::logic_error("Offline host service requires a new PCM publication");
    }
    serviced_ = received_;
    if (!queued_) {
      startup_reference_serial_dispatches_ = board.sharc_reference_serial_dispatches();
      startup_sport_slots_ = board.scheduled_sport_slots();
      startup_periodic_ = board.periodic_dispatches();
      startup_handoffs_ = board.sharc_handoffs();
      startup_instructions_ = board.playback_instructions();
      board.measure_sharc_waits();
      schedule(board, cycles);
    }
    if (trace_) { trace_->verify(); }
    if (bad_midi_) { throw std::runtime_error("Firmware consumed an unexpected MIDI byte"); }
    if (received_ == workload_.frames) {
      if (reads_ != workload_.messages.size() * midi_message_bytes) {
        throw std::runtime_error("The MIDI sequence was incomplete");
      }
      const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - ready_time_;
      const auto waits = board.sharc_waits();
      const auto final_work = process_work();
      if (board.sharc_reference_serial_dispatches() != 0 || board.direct_serial_words() == 0) {
        throw std::runtime_error("Original playback missed the direct serial calendar");
      }
      std::clog << "Direct serial TDM words " << board.direct_serial_words() << ", pin dispatches "
                << board.sharc_reference_serial_dispatches() << ", longest paired native grant "
                << board.longest_native_interval() << " CCLK" << '\n';
      capture_.flush();
      if (trace_) { trace_->finish(); }
      const std::chrono::duration<double> startup = ready_time_ - launch_time_;
      const auto seconds_pcm = static_cast<double>(workload_.frames) / offline_pcm_rate;
      std::clog << "Captured " << workload_.frames << " stamped DAC frames with " << reads_
                << " original UART1 reads in " << elapsed.count() << " s after readiness\n";
      std::clog << "Workload " << workload_.name << " pcm_seconds=" << seconds_pcm
                << " startup_seconds=" << startup.count()
                << " realtime_factor=" << seconds_pcm / elapsed.count() << '\n';
      std::clog << "SHARC reference serial dispatches startup="
                << startup_reference_serial_dispatches_ << " render="
                << board.sharc_reference_serial_dispatches() - startup_reference_serial_dispatches_
                << '\n';
      std::clog << "Scheduled DAC word boundaries " << board.scheduled_dac_boundaries() << '\n';
      std::clog << "Scheduled inter-SHARC TDM slots startup=" << startup_sport_slots_
                << " render=" << board.scheduled_sport_slots() - startup_sport_slots_ << '\n';
      unsigned dsp{};
      for (const auto &wait : waits) {
        std::clog << "Host waits dsp=" << dsp++ << " collection_count=" << wait.collection.count
                  << " collection_ns=" << wait.collection.elapsed.count()
                  << " peer_count=" << wait.peer.count << " peer_ns=" << wait.peer.elapsed.count()
                  << " idle_ns=" << wait.idle.elapsed.count() << '\n';
      }
      report_host_work(ready_work_, final_work, workload_.frames);
      report_periodic_dispatches(board.periodic_dispatches());
      report_handoffs(board.sharc_handoffs());
      const auto retired = board.playback_instructions();
      std::clog << "Guest instructions render arm=" << retired.arm - startup_instructions_.arm
                << " dsp0=" << retired.dsp0 - startup_instructions_.dsp0
                << " dsp1=" << retired.dsp1 - startup_instructions_.dsp1
                << " dma_grants=" << retired.dma_grants - startup_instructions_.dma_grants << '\n';
      report_native_objects();
      throw CaptureFinished{};
    }
  }

  void schedule(McuStartupIo &board, std::uint64_t cycles) {
    const auto &messages = workload_.messages;
    if (messages.empty()) {
      queued_ = true;
      return;
    }
    auto frame = messages.front().frame;
    if (!ready_ || cycles > board_tick(frame)) {
      throw std::runtime_error("Firmware readiness did not precede the fixed MIDI schedule");
    }
    board.bind_uart1_read(this, [](void *owner, std::uint8_t byte) noexcept {
      auto &session = *static_cast<OfflinePcm *>(owner);
      const auto index = session.reads_ / midi_message_bytes;
      const auto offset = session.reads_ % midi_message_bytes;
      if (index >= session.workload_.messages.size() ||
          session.workload_.messages[index].bytes[offset] != byte) {
        session.bad_midi_ = true;
        return;
      }
      session.capture_.receive_midi(byte);
      ++session.reads_;
    });
    // Send simultaneous messages as one packet, in authored order on the single UART wire.
    std::vector<std::uint8_t> packet;
    for (const auto &message : messages) {
      if (message.frame != frame) {
        board.queue_uart1_receive({.start = board_tick(frame), .cycles_per_byte = byte_clocks},
                                  packet);
        packet.clear();
        frame = message.frame;
      }
      packet.insert(packet.end(), message.bytes.begin(), message.bytes.end());
    }
    board.queue_uart1_receive({.start = board_tick(frame), .cycles_per_byte = byte_clocks}, packet);
    queued_ = true;
  }

  void report_periodic_dispatches(McuStartupIo::PeriodicDispatches total) const {
    std::clog << "Periodic dispatches startup sharc=" << startup_periodic_.sharc
              << " serial=" << startup_periodic_.serial << " pru=" << startup_periodic_.pru
              << " auxclk=" << startup_periodic_.auxclk << '\n';
    std::clog << "Periodic dispatches render sharc=" << total.sharc - startup_periodic_.sharc
              << " serial=" << total.serial - startup_periodic_.serial
              << " pru=" << total.pru - startup_periodic_.pru
              << " auxclk=" << total.auxclk - startup_periodic_.auxclk << '\n';
  }

  void report_handoffs(McuStartupIo::SharcHandoffs total) const {
    const auto &start = startup_handoffs_;
    const auto native = total.native - start.native;
    const auto spi = total.spi - start.spi;
    const auto control = total.bootstrap - start.bootstrap;
    std::clog << "DSP ownership startup control=" << start.bootstrap
              << " deferred=" << start.deferred << " link_intervals=" << start.link_intervals
              << '\n';
    std::clog << "DSP ownership render control=" << control
              << " deferred=" << total.deferred - start.deferred
              << " link_intervals=" << total.link_intervals - start.link_intervals << '\n';
    const auto parked = total.parked - start.parked;
    std::clog << "SHARC caller windows render total=" << total.caller - start.caller
              << " clocks=" << total.caller_clocks - start.caller_clocks << '\n';
    std::clog << "SHARC worker handoffs render total=" << native + control + spi + parked
              << " native=" << native << " control=" << control << " spi=" << spi
              << " parked=" << parked << " local_dma=" << total.local_dma - start.local_dma
              << " local_transmits=" << total.local_transmits - start.local_transmits
              << " direct_words=" << total.direct_words - start.direct_words
              << " local_completions=" << total.local_completions - start.local_completions
              << " gpio_turns=" << total.gpio_turns - start.gpio_turns
              << " gpio_batches=" << total.gpio_batches - start.gpio_batches
              << " arm_continued=" << total.arm_continued - start.arm_continued
              << " native_empty=" << total.empty - start.empty
              << " native_single=" << total.single - start.single
              << " native_clocks=" << total.clocks - start.clocks << '\n';
  }

  void report_native_objects() const {
    std::clog << "Native objects built startup armv5=" << startup_arm_objects_
              << " sharc=" << startup_sharc_objects_ << '\n';
    std::clog << "Native objects built render armv5="
              << arm_native_objects_built() - startup_arm_objects_
              << " sharc=" << sharc_native_objects_built() - startup_sharc_objects_ << '\n';
  }

  JackDacCapture capture_;
  std::optional<BoardTraceCapture> trace_;
  const OfflineMidiWorkload workload_;
  const std::chrono::steady_clock::time_point launch_time_{std::chrono::steady_clock::now()};
  std::optional<HostWork> ready_work_;
  std::chrono::steady_clock::time_point ready_time_;
  std::uint64_t startup_arm_objects_{};
  std::uint64_t startup_sharc_objects_{};
  std::uint64_t startup_reference_serial_dispatches_{};
  std::uint64_t startup_sport_slots_{};
  McuStartupIo::PeriodicDispatches startup_periodic_{};
  McuStartupIo::SharcHandoffs startup_handoffs_{};
  McuStartupIo::GuestInstructions startup_instructions_{};
  std::uint64_t received_{};
  std::uint64_t serviced_{};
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

void describe_workload(std::string_view name) {
  const auto workload = offline_midi_workload(name);
  std::cout << workload.name << ' ' << offline_pcm_rate << ' ' << workload.frames << '\n';
  for (const auto &message : workload.messages) {
    std::cout << message.frame;
    for (auto byte : message.bytes) { std::cout << ' ' << static_cast<unsigned int>(byte); }
    std::cout << '\n';
  }
}

} // namespace
} // namespace lead_a1

int main(int argc, char **argv) try {
  if (argc == 3 && std::string_view(argv[1]) == "--check-trace-capture") {
    lead_a1::check_trace_capture(argv[2]);
    return 0;
  }
  if (argc == 3 && std::string_view(argv[1]) == "--describe-workload") {
    lead_a1::describe_workload(argv[2]);
    return 0;
  }
  const std::span<char *> arguments(argv, static_cast<std::size_t>(argc));
  auto inputs = arguments.subspan(1);
  std::string_view name = "four-note";
  if (inputs.size() >= 2 && std::string_view(inputs[0]) == "--workload") {
    name = inputs[1];
    inputs = inputs.subspan(2);
  }
  if (inputs.size() < 3 || inputs.size() > 4) {
    throw std::invalid_argument(
        "Usage: original-offline-ram [--workload NAME] BUNDLE EEPROM DAC [TRACE]");
  }
  auto workload = lead_a1::offline_midi_workload(name);
  const auto firmware = lead_a1::read_bundle(inputs[0]);
  const auto eeprom = lead_a1::read_eeprom_image(inputs[1]);
  const auto trace =
      inputs.size() >= 4 ? std::optional<std::filesystem::path>{inputs[3]} : std::nullopt;
  lead_a1::OfflinePcm session(inputs[2], trace, std::move(workload));
  lead_a1::run_os(firmware, session.callbacks(), {.bytes = eeprom});
  throw std::runtime_error("The VM returned before completing the fixed MIDI render");
} catch (const lead_a1::CaptureFinished &) { return 0; } catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
