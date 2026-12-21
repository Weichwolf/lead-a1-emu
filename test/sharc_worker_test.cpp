// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/board/sharc_worker.hpp"

#include <cstdint>
#include <stdexcept>
#include <thread>

namespace {
struct Packet {
  std::uint32_t input{};
  std::uint32_t output{};
  std::thread::id owner;
};

void publish(void *context) {
  auto &packet = *static_cast<Packet *>(context);
  packet.owner = std::this_thread::get_id();
  packet.output = packet.input + 1;
}
}

int main() {
  Packet left{};
  Packet right{};
  {
    lead_a1::SharcWorker first;
    lead_a1::SharcWorker second;
    constexpr unsigned int rounds = 4096;
    for (unsigned int index = 0; index < rounds; ++index) {
      left.input = index;
      right.input = rounds - index;
      first.submit({.context = &left, .execute = publish});
      second.submit({.context = &right, .execute = publish});
      second.complete();
      first.complete();
      if (left.output != index + 1 || right.output != rounds - index + 1 ||
          left.owner == right.owner || left.owner == std::this_thread::get_id() ||
          right.owner == std::this_thread::get_id()) {
        return 1;
      }
    }
    first.submit(
        {.context = nullptr, .execute = [](void *) { throw std::runtime_error("owner fault"); }});
    try {
      first.complete();
      return 1;
    } catch (const std::runtime_error &) { left.input = rounds; }
    first.submit({.context = &left, .execute = publish});
  }
  return left.output == left.input + 1 ? 0 : 1;
}
