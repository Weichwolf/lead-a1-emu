// SPDX-License-Identifier: GPL-3.0-only
#include "app/coreaudio_runtime.hpp"

#include "host/audio/dac_pcm.hpp"
#include "host/macos/audio/output.hpp"
#include "host/macos/audio/pcm_buffer.hpp"
#include "vi/board/pcm_output.hpp"
#include "vi/board/serial_eeprom.hpp"
#include "vi/firmware/os_start.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <optional>
#include <span>
#include <stdexcept>
#include <thread>

namespace lead_a1 {
namespace {

constexpr std::uint32_t sample_rate = 48'000;

class CoreAudioRun {
public:
  [[nodiscard]] OsHostIo callbacks() noexcept {
    return {.sample_rate = sample_rate,
            .owner = this,
            .start = [](void *owner) { static_cast<CoreAudioRun *>(owner)->start(); },
            .poll = [](void *owner,
                       McuStartupIo &,
                       std::uint64_t) { static_cast<CoreAudioRun *>(owner)->poll(); },
            .frame =
                [](void *owner, const PcmOutputFrame &frame) noexcept {
                  static_cast<CoreAudioRun *>(owner)->receive(frame);
                }};
  }

private:
  void start() { output_.emplace(sample_rate); }

  void poll() {
    if (!output_) { throw std::logic_error("CoreAudio poll before firmware readiness"); }
    auto &output = *output_;
    output.service();
    if (overflow_) { throw std::runtime_error("CoreAudio firmware PCM queue overflow"); }
    if (const auto underruns = output.underrun_frames(); underruns >= next_report_) {
      std::clog << "CoreAudio PCM underrun frames=" << underruns << '\n';
      next_report_ = underruns + sample_rate;
    }
    if (!pending_) { return; }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!output.send(*pending_)) {
      output.service();
      if (std::chrono::steady_clock::now() >= deadline) {
        throw std::runtime_error("CoreAudio stopped draining firmware PCM");
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    pending_.reset();
  }

  void receive(const PcmOutputFrame &frame) noexcept {
    if (!output_ || pending_) {
      overflow_ = true;
      return;
    }
    const auto pcm = dac_pcm(frame);
    const CoreAudioFrame stereo{pcm[0], pcm[1]};
    if (!output_->send(stereo)) { pending_ = stereo; }
  }

  std::optional<CoreAudioOutput> output_;
  std::optional<CoreAudioFrame> pending_;
  std::size_t next_report_{1};
  bool overflow_{};
};

}

void run_coreaudio_os(std::span<const char> bundle, EepromInput eeprom) {
  CoreAudioRun host;
  run_os(bundle, host.callbacks(), eeprom);
}

}
