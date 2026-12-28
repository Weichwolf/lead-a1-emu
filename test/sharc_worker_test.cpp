// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/board/sharc_stream_link.hpp"
#include "vi/dsp/board/sharc_word_exchange.hpp"
#include "vi/dsp/board/sharc_worker.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"

#include <chrono>
#include <cstdint>
#include <exception>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <thread>

namespace {
void verify_waits(lead_a1::SharcWorker &worker) {
  constexpr auto delay = std::chrono::nanoseconds{1};
  worker.measure_waits();
  worker.submit({.context = &worker, .execute = [](void *context) {
                   auto *counter = static_cast<lead_a1::SharcWorker *>(context)->peer_wait();
                   if (!counter) { throw std::runtime_error("Missing peer wait counter"); }
                   lead_a1::SharcWordExchange exchange;
                   exchange.close(0);
                   static_cast<void>(exchange.receive({.receiver = 1, .index = 0}, counter));
                   ++counter->count;
                   counter->elapsed += std::chrono::nanoseconds{1};
                 }});
  if (worker.waits().peer.count != 0) { throw std::runtime_error("Uncollected wait escaped"); }
  worker.complete();
  const auto waits = worker.waits();
  if (waits.peer.count != 1 || waits.peer.elapsed != delay || waits.collection.count > 1) {
    throw std::runtime_error("Worker wait accounting lost the collected interval");
  }
  worker.measure_waits();
  if (worker.waits().peer.count != 0) { throw std::runtime_error("Wait counter failed to reset"); }
}

void verify_stream(lead_a1::SharcWorker &producer) {
  struct Pair {
    lead_a1::SharcStreamLink input;
    lead_a1::SharcStreamLink output;
  } pair;

  constexpr auto first = lead_a1::SharcStreamLink::mask - 16;
  constexpr auto last = first + 4096;
  producer.submit({.context = &pair, .execute = [](void *context) {
                     auto &link = *static_cast<Pair *>(context);
                     for (auto index = first; index <= last; ++index) {
                       const auto input = link.input.receive(index, nullptr);
                       if (!input) { break; }
                       link.output.send(index, {input->back(), input->front()});
                     }
                     link.output.close();
                   }});
  bool matches = true;
  pair.input.send(first, {first, {}});
  for (auto index = first; index <= last; ++index) {
    if (index < last) { pair.input.send(index + 1, {index + 1, {}}); }
    matches &= pair.input.matches(index, {index, {}});
    matches &= pair.output.receive(index, nullptr) == lead_a1::SharcTdmWords{std::nullopt, index};
  }
  pair.input.close();
  const auto end = pair.output.receive(last + 1, nullptr);
  producer.complete();
  if (!matches || end) { throw std::runtime_error("Playback sequence wrap or prefix changed"); }
  lead_a1::SharcStreamLink failure;
  producer.submit({.context = &failure, .execute = [](void *context) {
                     auto &link = *static_cast<lead_a1::SharcStreamLink *>(context);
                     if (link.receive(1, nullptr)) {
                       throw std::runtime_error("Missing word survived writer failure");
                     }
                   }});
  failure.close();
  producer.complete();
}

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

void verify_duplex(lead_a1::SharcWorker &producer) {
  lead_a1::SharcWordExchange exchange;
  constexpr unsigned frames = 512;
  for (unsigned frame = 0; frame < frames; ++frame) {
    exchange.reset();
    producer.submit({.context = &exchange, .execute = [](void *context) {
                       auto &link = *static_cast<lead_a1::SharcWordExchange *>(context);
                       for (unsigned slot = 0; slot < lead_a1::SharcWordExchange::slots; ++slot) {
                         const auto input = link.receive({.receiver = 1, .index = slot});
                         if (!input) { break; }
                         link.send(1, *input, slot);
                       }
                       link.close(1);
                     }});
    bool matches = true;
    const auto count = frame % (lead_a1::SharcWordExchange::slots + 1);
    for (unsigned slot = 0; slot < count; ++slot) {
      const lead_a1::SharcTdmWords sent{frame, slot};
      exchange.send(0, sent, slot);
      matches &= exchange.receive({.receiver = 0, .index = slot}) == sent;
    }
    exchange.close(0);
    const auto end = exchange.receive({.receiver = 0, .index = count});
    producer.complete();
    if (!matches || end) { throw std::runtime_error("Duplex SHARC frame lost its prefix"); }
  }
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
    verify_waits(first);
    verify_exchange(first);
    verify_stream(first);
    verify_duplex(first);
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
