// SPDX-License-Identifier: GPL-3.0-only
#include "host/macos/audio/output.hpp"

#include "host/macos/audio/pcm_buffer.hpp"

#include <AudioToolbox/AUComponent.h>
#include <AudioToolbox/AudioComponent.h>
#include <AudioToolbox/AudioOutputUnit.h>
#include <AudioToolbox/AudioUnitProperties.h>
#include <CoreAudioTypes/CoreAudioBaseTypes.h>
#include <MacTypes.h>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>

namespace lead_a1 {
namespace {

constexpr UInt32 stereo_channels = 2;
constexpr UInt32 frame_bytes = sizeof(float) * stereo_channels;
constexpr UInt32 sample_bits = sizeof(float) * 8;

void check_status(OSStatus status, std::string_view operation) {
  if (status != noErr) {
    throw std::runtime_error(std::string(operation) + " failed (CoreAudio status " +
                             std::to_string(status) + ')');
  }
}

struct CloseUnit {
  void operator()(AudioUnit unit) const noexcept {
    AudioOutputUnitStop(unit);
    AudioUnitUninitialize(unit);
    AudioComponentInstanceDispose(unit);
  }
};

using OutputUnit = std::unique_ptr<std::remove_pointer_t<AudioUnit>, CloseUnit>;

OutputUnit open_default_output() {
  constexpr AudioComponentDescription description{
      .componentType = kAudioUnitType_Output,
      .componentSubType = kAudioUnitSubType_DefaultOutput,
      .componentManufacturer = kAudioUnitManufacturer_Apple,
      .componentFlags = 0,
      .componentFlagsMask = 0};
  auto *const component = AudioComponentFindNext(nullptr, &description);
  if (component == nullptr) { throw std::runtime_error("No default CoreAudio output unit"); }
  AudioUnit unit{};
  const auto status = AudioComponentInstanceNew(component, &unit);
  OutputUnit output(unit);
  check_status(status, "Open default output unit");
  return output;
}

void set_client_format(AudioUnit unit, std::uint32_t rate) {
  const AudioStreamBasicDescription format{.mSampleRate = static_cast<Float64>(rate),
                                           .mFormatID = kAudioFormatLinearPCM,
                                           .mFormatFlags = kAudioFormatFlagsNativeFloatPacked,
                                           .mBytesPerPacket = frame_bytes,
                                           .mFramesPerPacket = 1,
                                           .mBytesPerFrame = frame_bytes,
                                           .mChannelsPerFrame = stereo_channels,
                                           .mBitsPerChannel = sample_bits,
                                           .mReserved = 0};
  check_status(
      AudioUnitSetProperty(
          unit, kAudioUnitProperty_StreamFormat, kAudioUnitScope_Input, 0, &format, sizeof(format)),
      "Set stereo Float32 output format");
  AudioStreamBasicDescription actual{};
  UInt32 size = sizeof(actual);
  check_status(AudioUnitGetProperty(
                   unit, kAudioUnitProperty_StreamFormat, kAudioUnitScope_Input, 0, &actual, &size),
               "Read CoreAudio client format");
  if (size != sizeof(actual) || actual.mSampleRate != format.mSampleRate ||
      actual.mFormatID != format.mFormatID || actual.mFormatFlags != format.mFormatFlags ||
      actual.mBytesPerPacket != frame_bytes || actual.mFramesPerPacket != 1 ||
      actual.mBytesPerFrame != frame_bytes || actual.mChannelsPerFrame != stereo_channels ||
      actual.mBitsPerChannel != sample_bits) {
    throw std::runtime_error("CoreAudio did not accept interleaved stereo Float32 PCM");
  }
}

std::size_t maximum_frames(AudioUnit unit, std::uint32_t rate) {
  UInt32 frames{};
  UInt32 size = sizeof(frames);
  check_status(AudioUnitGetProperty(unit,
                                    kAudioUnitProperty_MaximumFramesPerSlice,
                                    kAudioUnitScope_Global,
                                    0,
                                    &frames,
                                    &size),
               "Read CoreAudio maximum render slice");
  if (size != sizeof(frames) || frames == 0 || frames > rate) {
    throw std::runtime_error("Unexpected CoreAudio maximum render slice");
  }
  return frames;
}

}

struct CoreAudioOutput::Impl {
  explicit Impl(std::uint32_t rate) : unit(open_default_output()) {
    set_client_format(unit.get(), rate);
    const AURenderCallbackStruct callback{.inputProc = render, .inputProcRefCon = this};
    check_status(AudioUnitSetProperty(unit.get(),
                                      kAudioUnitProperty_SetRenderCallback,
                                      kAudioUnitScope_Input,
                                      0,
                                      &callback,
                                      sizeof(callback)),
                 "Install CoreAudio render callback");
    check_status(AudioUnitInitialize(unit.get()), "Initialize CoreAudio output");
    prefill = maximum_frames(unit.get(), rate) * 2;
    buffer = std::make_unique<CoreAudioPcmBuffer>(prefill);
  }

  static OSStatus render(void *context,
                         AudioUnitRenderActionFlags *flags,
                         [[maybe_unused]] const AudioTimeStamp *time,
                         UInt32 bus,
                         UInt32 frames,
                         AudioBufferList *output) noexcept [[clang::nonblocking]] {
    if (frames == 0) { return noErr; }
    auto &self = *static_cast<Impl *>(context);
    if (bus != 0 || output == nullptr || output->mNumberBuffers != 1 ||
        output->mBuffers[0].mNumberChannels != stereo_channels ||
        output->mBuffers[0].mData == nullptr ||
        output->mBuffers[0].mDataByteSize / frame_bytes < frames) {
      self.invalid_buffer.store(true, std::memory_order_relaxed);
      return kAudioUnitErr_InvalidPropertyValue;
    }
    const auto supplied =
        self.buffer->render(std::span(static_cast<float *>(output->mBuffers[0].mData),
                                      static_cast<std::size_t>(frames) * stereo_channels));
    if (supplied == 0 && flags != nullptr) { *flags |= kAudioUnitRenderAction_OutputIsSilence; }
    return noErr;
  }

  void service() {
    if (invalid_buffer.load(std::memory_order_relaxed)) {
      throw std::runtime_error("CoreAudio requested an incompatible stereo render buffer");
    }
    if (!started && buffer->queued() >= prefill) {
      check_status(AudioOutputUnitStart(unit.get()), "Start CoreAudio output");
      started = true;
    }
  }

  static_assert(std::atomic<bool>::is_always_lock_free);
  std::atomic<bool> invalid_buffer;
  std::size_t prefill{};
  bool started{};
  std::unique_ptr<CoreAudioPcmBuffer> buffer;
  OutputUnit unit;
};

CoreAudioOutput::CoreAudioOutput(std::uint32_t sample_rate)
    : impl_(std::make_unique<Impl>(sample_rate)) {}

CoreAudioOutput::~CoreAudioOutput() = default;

bool CoreAudioOutput::send(const CoreAudioFrame &frame) noexcept {
  return impl_->buffer->send(frame);
}

std::size_t CoreAudioOutput::underrun_frames() const noexcept {
  return impl_->buffer->underrun_frames();
}

void CoreAudioOutput::service() {
  impl_->service();
}

}
