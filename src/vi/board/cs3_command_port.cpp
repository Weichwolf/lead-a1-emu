// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/cs3_command_port.hpp"

#include "vi/memory.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace lead_a1 {
namespace {

bool port_address(std::uint32_t address) {
  return address == 0 || address == Cs3CommandPort::port_stride;
}

}

std::uint64_t Cs3CommandPort::read(MemoryAccess access) {
  if (!port_address(access.address) || access.size != sizeof(std::uint8_t)) {
    throw std::runtime_error("Unsupported CS3 command port read");
  }
  if (pending_ || queued_ != 0 || !idle_byte_) {
    throw std::runtime_error("CS3 readback is unresolved at this bus boundary");
  }
  return *idle_byte_;
}

void Cs3CommandPort::write(MemoryAccess access, std::uint64_t value) {
  if (!active_) { throw std::logic_error("CS3 write outside its bus transaction"); }
  if (!port_address(access.address) || access.size != sizeof(std::uint32_t) ||
      value > std::numeric_limits<std::uint32_t>::max()) {
    throw std::runtime_error("Unsupported CS3 command port write");
  }
  if (pending_ || queued_ == words_.size()) {
    throw std::runtime_error("CS3 posted write storage is full");
  }
  pending_ = PostedWord{.value = static_cast<std::uint32_t>(value),
                        .transport = access.address / port_stride};
}

void Cs3CommandPort::begin_instruction() {
  if (active_) { throw std::logic_error("Nested CS3 transaction"); }
  active_ = true;
}

void Cs3CommandPort::commit_instruction() noexcept {
  active_ = false;
  if (!pending_) { return; }
  words_[(head_ + queued_) % words_.size()] = *pending_;
  ++queued_;
  pending_.reset();
}

void Cs3CommandPort::abort_instruction() noexcept {
  active_ = false;
  pending_.reset();
}

std::size_t Cs3CommandPort::remaining_bytes() const noexcept {
  return (queued_ * sizeof(std::uint32_t)) - byte_;
}

std::optional<Cs3CommandPort::Strobe> Cs3CommandPort::next_strobe() const noexcept {
  if (queued_ == 0) { return {}; }
  constexpr unsigned int byte_bits = 8;
  const auto &word = words_[head_];
  return Strobe{.value = static_cast<std::uint8_t>(word.value >> (byte_ * byte_bits)),
                .transport = word.transport};
}

void Cs3CommandPort::complete_byte() {
  if (queued_ == 0) { throw std::logic_error("No posted CS3 byte to complete"); }
  if (++byte_ == sizeof(std::uint32_t)) {
    head_ = (head_ + 1) % words_.size();
    --queued_;
    byte_ = 0;
  }
}

}
