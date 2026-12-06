// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/edma.hpp"

#include "vi/memory.hpp"

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr unsigned int word_bytes = 4;
constexpr std::uint32_t region_base = 0x340;
constexpr std::uint32_t region_stride = 8;
constexpr std::uint32_t queue_base = 0x240;
constexpr std::uint32_t queue_fields = 0x11111111;
constexpr std::uint32_t parameter_base = 0x4000;
constexpr std::uint32_t global_events = 0x1000;
constexpr std::uint32_t shadow_events = 0x2000;
constexpr std::uint32_t shadow_stride = 0x200;
constexpr std::uint32_t event_enable = 0x20;
constexpr std::uint32_t event_enable_clear = 0x28;
constexpr std::uint32_t event_enable_set = 0x30;
constexpr std::size_t words_per_parameter = 8;
constexpr std::size_t bytes_per_parameter = words_per_parameter * word_bytes;
constexpr std::size_t opt_index = 0;
constexpr std::size_t source_index = 1;
constexpr std::size_t counts_index = 2;
constexpr std::size_t destination_index = 3;
constexpr std::size_t array_indices = 4;
constexpr std::size_t link_index = 5;
constexpr std::size_t frame_indices = 6;
constexpr std::size_t frame_count = 7;
constexpr std::uint32_t low_half = 0xffff;
constexpr unsigned int half_bits = 16;
constexpr std::uint32_t source_fixed = 1U << 0;
constexpr std::uint32_t destination_fixed = 1U << 1;
constexpr std::uint32_t ab_sync = 1U << 2;
constexpr std::uint32_t fifo_width_mask = 0x700;
constexpr std::uint32_t fifo_width_word = 0x200;
constexpr std::uint32_t completion_code_mask = 0x3f000;
constexpr std::uint32_t linked_address_mask = 0x3fff;

using Parameter = std::array<std::uint32_t, words_per_parameter>;

std::int16_t signed_half(std::uint32_t word) noexcept {
  return std::bit_cast<std::int16_t>(static_cast<std::uint16_t>(word));
}

EdmaFifoFrame fifo_frame(const Parameter &words) {
  const auto options = words[opt_index];
  const auto addressing = options & (source_fixed | destination_fixed);
  constexpr auto permitted =
      source_fixed | destination_fixed | ab_sync | fifo_width_mask | completion_code_mask;
  const auto width = static_cast<std::uint16_t>(words[counts_index]);
  const auto arrays = static_cast<std::uint16_t>(words[counts_index] >> half_bits);
  if ((options & ~permitted) != 0 ||
      (options & (ab_sync | fifo_width_mask)) != (ab_sync | fifo_width_word) ||
      (addressing != source_fixed && addressing != destination_fixed) || width == 0 ||
      width % word_bytes != 0 || arrays == 0 || words[frame_count] == 0 ||
      words[frame_count] > low_half) {
    throw std::runtime_error("Unsupported EDMA3 FIFO frame options or counts");
  }
  return {.source = {.address = words[source_index],
                     .array_index = signed_half(words[array_indices]),
                     .fixed = addressing == source_fixed},
          .destination = {.address = words[destination_index],
                          .array_index = signed_half(words[array_indices] >> half_bits),
                          .fixed = addressing == destination_fixed},
          .array_bytes = width,
          .arrays = arrays};
}

void require_fifo_endpoint(EdmaFifoFrame::Endpoint endpoint) {
  constexpr std::uint32_t constant_address_alignment = 32;
  if (endpoint.address % word_bytes != 0 || endpoint.array_index % int{word_bytes} != 0 ||
      (endpoint.fixed &&
       (endpoint.address % constant_address_alignment != 0 || endpoint.array_index != 0))) {
    throw std::runtime_error("Unaligned or indexed fixed EDMA3 FIFO endpoint");
  }
}

std::optional<std::size_t>
register_index(std::uint32_t address, std::uint32_t base, std::uint32_t stride, std::size_t count) {
  if (address >= base && (address - base) % stride == 0 && (address - base) / stride < count) {
    return (address - base) / stride;
  }
  return {};
}

void require_word(MemoryAccess access) {
  if (access.size != word_bytes || access.address % word_bytes != 0) {
    throw std::runtime_error("EDMA3 requires an aligned 32-bit access");
  }
}

}

bool Edma::transfer_fifo(unsigned int channel,
                         void *owner,
                         void (*transfer)(void *, const EdmaFifoFrame &)) {
  constexpr auto dma_channels = std::numeric_limits<std::uint32_t>::digits;
  if (pending_ || channel >= dma_channels || transfer == nullptr) {
    throw std::logic_error("Invalid EDMA3 hardware event boundary");
  }
  if ((current_.events_enabled & (std::uint32_t{1} << channel)) == 0) { return false; }
  const auto parameter = [this](std::size_t first) {
    Parameter words{};
    for (std::size_t index = 0; index < words.size(); ++index) {
      const auto value = current_.parameters[first + index];
      if (!value) { throw std::runtime_error("Uninitialized EDMA3 FIFO parameter"); }
      words[index] = *value;
    }
    return words;
  };
  const std::size_t first = channel * words_per_parameter;
  auto next = parameter(first);
  const auto request = fifo_frame(next);
  require_fifo_endpoint(request.source);
  require_fifo_endpoint(request.destination);
  if (--next[frame_count] == 0) {
    const auto link = next[link_index] & low_half;
    const auto offset = link & linked_address_mask;
    if (link == low_half) {
      next = {};
      next[link_index] = low_half;
    } else {
      if (offset % bytes_per_parameter != 0 || offset / word_bytes >= parameter_words) {
        throw std::runtime_error("EDMA3 link lies outside its parameter sets");
      }
      next = parameter(offset / word_bytes);
    }
  } else {
    const auto indices = next[frame_indices];
    next[source_index] =
        static_cast<std::uint32_t>(std::int64_t{next[source_index]} + signed_half(indices));
    next[destination_index] = static_cast<std::uint32_t>(std::int64_t{next[destination_index]} +
                                                         signed_half(indices >> half_bits));
  }

  transfer(owner, request);
  for (std::size_t index = 0; index < next.size(); ++index) {
    current_.parameters[first + index] = next[index];
  }
  return true;
}

Edma::EventView Edma::event_view(std::uint32_t address, const State &state) {
  if (address >= shadow_events && address < shadow_events + region_count * shadow_stride) {
    const auto relative = address - shadow_events;
    return {.offset = relative % shadow_stride,
            .mask = state.region_access[relative / shadow_stride]};
  }
  return {.offset = address - global_events, .mask = std::numeric_limits<std::uint32_t>::max()};
}

std::uint64_t Edma::read(MemoryAccess access) {
  require_word(access);
  const auto &state = pending_ ? *pending_ : current_;
  if (const auto index = register_index(access.address, region_base, region_stride, region_count)) {
    return state.region_access[*index];
  }
  if (const auto index =
          register_index(access.address, queue_base, word_bytes, queue_register_count)) {
    return state.queues[*index];
  }
  if (const auto index =
          register_index(access.address, parameter_base, word_bytes, parameter_words)) {
    const auto value = state.parameters[*index];
    if (!value) { throw std::runtime_error("Uninitialized EDMA3 PaRAM word"); }
    return *value;
  }
  if (access.address >= global_events) {
    const auto view = event_view(access.address, state);
    if (view.offset == event_enable) { return state.events_enabled & view.mask; }
  }
  throw std::runtime_error("Unsupported EDMA3 register read");
}

void Edma::write(MemoryAccess access, std::uint64_t value) {
  require_word(access);
  if (value > std::numeric_limits<std::uint32_t>::max()) {
    throw std::runtime_error("Oversized EDMA3 register write");
  }
  const auto word = static_cast<std::uint32_t>(value);
  auto &state = pending_ ? *pending_ : current_;
  if (const auto index = register_index(access.address, region_base, region_stride, region_count)) {
    state.region_access[*index] = word;
    return;
  }
  if (const auto index =
          register_index(access.address, queue_base, word_bytes, queue_register_count)) {
    if ((word & ~queue_fields) != 0) { throw std::runtime_error("Invalid EDMA3 event queue"); }
    state.queues[*index] = word;
    return;
  }
  if (const auto index =
          register_index(access.address, parameter_base, word_bytes, parameter_words)) {
    state.parameters[*index] = word;
    return;
  }
  if (access.address >= global_events) {
    const auto view = event_view(access.address, state);
    if (view.offset == event_enable_set) {
      state.events_enabled |= word & view.mask;
      return;
    }
    if (view.offset == event_enable_clear) {
      state.events_enabled &= ~(word & view.mask);
      return;
    }
  }
  throw std::runtime_error("Unsupported EDMA3 register write");
}

void Edma::begin_instruction() {
  if (pending_) { throw std::logic_error("Nested EDMA3 instruction"); }
  pending_ = current_;
}

void Edma::commit_instruction() noexcept {
  if (pending_) { current_ = *pending_; }
  pending_.reset();
}

void Edma::abort_instruction() noexcept {
  pending_.reset();
}

}
