// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/pru_core.hpp"
#include "vi/mcu/pru_ram.hpp"
#include "vi/mcu/psc.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <span>
#include <stdexcept>
#include <string_view>

namespace {

void require(bool condition, const char *message) {
  if (!condition) { throw std::runtime_error(message); }
}

class OwnedBus final : public lead_a1::PruBus {
public:
  explicit OwnedBus(std::span<const std::uint32_t> instructions) : instructions_(instructions) {}

  [[nodiscard]] std::uint32_t fetch(std::uint16_t word_address) override {
    if (word_address >= instructions_.size()) { throw std::runtime_error("Invalid fixture PC"); }
    return instructions_[word_address];
  }

  [[nodiscard]] std::uint32_t constant(unsigned int index) const override {
    if (index != 3) { throw std::runtime_error("Invalid fixture constant"); }
    return 0;
  }

  void load(std::uint32_t address, std::span<std::uint8_t> bytes) override {
    std::ranges::copy(range(address, bytes.size()), bytes.begin());
  }

  void store(std::uint32_t address, std::span<const std::uint8_t> bytes) override {
    std::ranges::copy(bytes, range(address, bytes.size()).begin());
  }

private:
  [[nodiscard]] std::span<std::uint8_t> range(std::uint32_t address, std::size_t size) {
    if (address > data_.size() || size > data_.size() - address) {
      throw std::runtime_error("Invalid fixture data address");
    }
    return std::span(data_).subspan(address, size);
  }

  std::span<const std::uint32_t> instructions_;
  std::array<std::uint8_t, 32> data_{};
};

void register_fields_and_host_wait() {
  constexpr std::array code{
      0x241234c1U, // LDI r1.w2, 0x1234
      0x24005621U, // LDI r1.b1, 0x56
      0x91046384U, // LBCO &r4, c3, 4, 8
      0xd11fff02U, // QBBS 5, r31, 31
      0x21000300U, // JMP 3
      0x240010e0U, // LDI r0, 16
      0x80e06384U, // SBCO &r4, c3, r0, 8
      0x2701c1eaU, // LMBD r10, r1.w2, 1
      0x610dea02U, // QBGT 10, r10, 13
      0xa0000000U, // Reserved
      0x2a000000U, // HALT
  };
  constexpr std::array<std::uint8_t, 8> input_bytes{0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
  constexpr std::uint32_t first_word = 0x44332211;
  constexpr std::uint32_t second_word = 0x88776655;
  constexpr std::uint32_t partial_write = 0x12345600;
  constexpr std::uint32_t host_signal = 0x80000000;
  OwnedBus bus(code);
  bus.store(4, input_bytes);
  lead_a1::PruCore core;
  for (const unsigned int expected : {1U, 2U, 3U, 4U, 3U}) {
    core.step(bus, 0);
    require(core.state().pc == expected, "PRU passed its wait with the host line low");
  }
  require(core.state().registers[1] == partial_write && core.state().registers[4] == first_word &&
              core.state().registers[5] == second_word,
          "PRU subregister write or eight-byte read differs");
  for (const unsigned int expected : {5U, 6U, 7U, 8U, 10U, 10U}) {
    core.step(bus, host_signal);
    require(core.state().pc == expected, "PRU host input or comparison chose the wrong branch");
  }
  std::array<std::uint8_t, input_bytes.size()> copied{};
  bus.load(16, copied);
  require(core.state().halted && core.state().registers[10] == 12 && copied == input_bytes,
          "PRU burst store, LMBD or HALT differs");
  core.reset();
  require(core.state().pc == 0 && !core.state().halted && core.state().registers[1] == 0,
          "PRU reset retained architectural state");
}

void quiet_branch_loops() {
  constexpr std::array code{
      0xd11fff02U, // QBBS 2, r31, 31
      0x21000000U, // JMP 0
      0x240031e2U, // LDI r2, 49
      0x21000300U, // JMP 3
  };
  constexpr std::uint32_t host1 = 1U << 31;
  constexpr std::uint64_t odd_clocks = 129;
  constexpr std::uint64_t even_clocks = 128;
  constexpr auto marker = 49;
  OwnedBus bus(code);
  lead_a1::PruCore core;
  require(core.polling(bus, 0) && core.advance_poll(bus, {.input = 0, .clocks = odd_clocks}) &&
              core.state().pc == 1 && core.state().registers[2] == 0,
          "An odd wait interval did not preserve the alternate branch PC");
  require(!core.advance_poll(bus, {.input = host1, .clocks = even_clocks}) && core.state().pc == 1,
          "A newly asserted host line was folded across the wait's exit");
  core.step(bus, host1);
  require(core.state().pc == 0 && !core.polling(bus, host1),
          "The unconditional back edge did not precede the host test");
  core.step(bus, host1);
  require(core.state().pc == 2 && !core.advance_poll(bus, {.input = host1, .clocks = odd_clocks}),
          "A register write was treated as an idle branch");
  core.step(bus, host1);
  require(core.state().registers[2] == marker &&
              core.advance_poll(bus, {.input = host1, .clocks = odd_clocks}) &&
              core.state().pc == 3,
          "A fixed-point branch changed its PC or data");
}

void ram_burst_bounds() {
  constexpr auto ram_size = 32;
  constexpr std::uint32_t start = 2;
  constexpr std::uint8_t unknown = 0xff;
  constexpr std::array<std::uint8_t, 9> prefix{1, 2, 3, 4, 5, 6, 7, 8, 9};
  const lead_a1::Psc psc(lead_a1::PscInstance::psc0, {}, {.pru = lead_a1::ModuleState::enabled});
  lead_a1::PruRam ram(psc, ram_size);
  ram.store(start, prefix);
  std::array<std::uint8_t, 16> observed{};
  observed.fill(unknown);
  try {
    ram.load(start, observed);
    throw std::logic_error("A PRU RAM burst read uninitialized data");
  } catch (const lead_a1::MemoryFault &fault) {
    require(std::string_view(fault.what()).contains("address=0xb pc=0x0 width=1"),
            "The PRU RAM burst lost its first invalid byte address");
  }
  const auto leading = std::span(observed).first(prefix.size());
  const auto suffix = std::span(observed).subspan(prefix.size());
  require(std::ranges::equal(leading, prefix) &&
              std::ranges::all_of(suffix, [](auto value) { return value == unknown; }),
          "A PRU RAM fault changed the delivered prefix or untouched suffix");

  constexpr std::uint32_t pending = 0x44332211;
  constexpr std::array<std::uint8_t, 4> forwarded{0x11, 0x22, 0x33, 0x44};
  ram.begin_instruction();
  ram.write({.address = 4, .size = 4}, pending);
  ram.load(start, leading);
  require(std::ranges::equal(leading.subspan(2, forwarded.size()), forwarded),
          "A PRU RAM burst did not see a staged ARM word");
  ram.abort_instruction();
  ram.load(start, leading);
  require(std::ranges::equal(leading, prefix), "Aborting the ARM access changed PRU RAM");

  constexpr std::uint8_t byte = 0x76;
  constexpr std::uint32_t target = 5;
  constexpr std::uint32_t word_with_byte = 0x06057603;
  ram.begin_instruction();
  ram.write({.address = target, .size = 1}, byte);
  require(ram.read({.address = 4, .size = 4}) == word_with_byte,
          "The staged ARM byte did not merge with the surrounding lanes");
  ram.load(start, leading);
  require(leading[2] == 3 && leading[3] == byte && leading[4] == 5,
          "The PRU burst lost a staged ARM byte or changed its neighbors");
  ram.abort_instruction();
  require(ram.read({.address = target, .size = 1}) == 4,
          "Aborting the byte write changed PRU data RAM");
  ram.begin_instruction();
  ram.write({.address = target, .size = 1}, byte);
  ram.commit_instruction();
  require(ram.read({.address = 4, .size = 4}) == word_with_byte,
          "The committed ARM byte did not preserve the other three lanes");
}

}

int main() try {
  register_fields_and_host_wait();
  quiet_branch_loops();
  ram_burst_bounds();
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
