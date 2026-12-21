// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/board/sharc_word_exchange.hpp"
#include "vi/dsp/board/sharc_worker.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"

#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace {
void verify_exchange(lead_a1::SharcWorker &producer) {
  lead_a1::SharcWordExchange exchange;
  constexpr std::uint32_t pattern = 0xabcdef01;
  constexpr unsigned prefix = 7;
  producer.submit({.context = &exchange, .execute = [](void *context) {
                     auto &link = *static_cast<lead_a1::SharcWordExchange *>(context);
                     for (unsigned index = 0; index < prefix; ++index) {
                       link.send(0, {pattern + index, {}}, index);
                     }
                     link.close(0);
                   }});
  for (unsigned index = 0; index < prefix; ++index) {
    const auto actual = exchange.receive({.receiver = 1, .index = index});
    if (actual != lead_a1::SharcTdmWords{pattern + index, {}}) {
      throw std::runtime_error("Direct SHARC words lost ordering or lane state");
    }
  }
  if (exchange.receive({.receiver = 1, .index = prefix})) {
    throw std::runtime_error("Direct SHARC input crossed a producer exit");
  }
  producer.complete();
  exchange.reset();
  producer.submit({.context = &exchange, .execute = [](void *context) {
                     auto &link = *static_cast<lead_a1::SharcWordExchange *>(context);
                     if (link.receive({.receiver = 1, .index = 0})) {
                       throw std::runtime_error("Direct SHARC input survived a new frame");
                     }
                   }});
  exchange.close(0);
  producer.complete();
}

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

int main() try {
  Packet left{};
  Packet right{};
  {
    lead_a1::SharcWorker first;
    lead_a1::SharcWorker second;
    verify_exchange(first);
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
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
