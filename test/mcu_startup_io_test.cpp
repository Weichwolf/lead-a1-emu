// SPDX-License-Identifier: GPL-3.0-only
#include "host/eeprom_file.hpp"
#include "mcasp_pin_reference.hpp"
#include "vi/board/cs3_command_port.hpp"
#include "vi/board/mcu_startup_io.hpp"
#include "vi/board/serial_eeprom.hpp"
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"
#include "vi/dsp/peripherals/sharc_spi_port.hpp"
#include "vi/mcu/edma.hpp"
#include "vi/mcu/ehrpwm.hpp"
#include "vi/mcu/mcasp.hpp"
#include "vi/mcu/pll_reset_status.hpp"
#include "vi/mcu/uart.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <armv5/core.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <sharc/core.hpp>
#include <span>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {

constexpr std::uint32_t rstype = 0x01c110e4;
constexpr std::uint32_t aintc_control = 0xfffee004;
constexpr std::uint32_t spi_control = 0x01c41000;
constexpr std::uint32_t usb_control = 0x01e00004;
constexpr std::uint32_t unmapped_address = 0x50000000;
constexpr unsigned int word_bytes = 4;

void require(bool condition, const char *message) {
  if (!condition) { throw std::runtime_error(message); }
}

constexpr std::uint32_t mcasp_fifo = 0x01d06000;
constexpr std::uint32_t transmit_ram = 0x100000;
constexpr std::uint32_t receive_ram = 0x200000;
constexpr std::size_t dma_frame_words = 32;
constexpr std::uint32_t dma_frame_bytes = dma_frame_words * word_bytes;

struct McaspDmaFixture {
  lead_a1::Mcasp &device;
  std::array<std::uint32_t, 2 * dma_frame_words> outgoing{};
  std::array<std::uint32_t, 2 * dma_frame_words> incoming{};

  static void transfer(void *owner, const lead_a1::EdmaFifoFrame &frame) {
    auto &fixture = *static_cast<McaspDmaFixture *>(owner);
    const auto words = (std::size_t{frame.array_bytes} / word_bytes) * frame.arrays;
    require(words == dma_frame_words, "EDMA event selected the wrong transfer size");
    constexpr std::int16_t array_bytes = 32;
    if (frame.destination.fixed && frame.destination.address == mcasp_fifo &&
        frame.source.array_index == array_bytes) {
      const auto start = (frame.source.address - transmit_ram) / word_bytes;
      require(start <= fixture.outgoing.size() - words, "TX PaRAM left the owned buffer");
      fixture.device.dma_write(std::span(fixture.outgoing).subspan(start, words));
    } else if (frame.source.fixed && frame.source.address == mcasp_fifo &&
               frame.destination.array_index == array_bytes) {
      const auto start = (frame.destination.address - receive_ram) / word_bytes;
      require(start <= fixture.incoming.size() - words, "RX PaRAM left the owned buffer");
      fixture.device.dma_read(std::span(fixture.incoming).subspan(start, words));
    } else {
      throw std::runtime_error("EDMA event selected the wrong endpoint or stride");
    }
  }
};

void configure_mcasp_tdm(lead_a1::Mcasp &device) {
  constexpr std::array<std::uint32_t, 6> format{0xffffffff, 0x80f0, 0x600, 0, 0, 0xff};
  constexpr std::array<std::uint32_t, 2> format_bases{0x64, 0xa4};
  for (auto address : format_bases) {
    for (auto word : format) {
      device.write({.address = address, .size = word_bytes}, word);
      address += word_bytes;
    }
  }
  constexpr lead_a1::MemoryAccess receiver{.address = 0x1a8, .size = word_bytes};
  constexpr lead_a1::MemoryAccess transmitter{.address = 0x1ac, .size = word_bytes};
  constexpr lead_a1::MemoryAccess direction{.address = 0x14, .size = word_bytes};
  constexpr std::uint32_t transmit_pin = 1U << 11;
  device.write(receiver, 2);
  device.write(transmitter, 9);
  device.write(direction, transmit_pin);
  constexpr std::array<std::uint32_t, 2> fifos{0x1010, 0x1018};
  constexpr std::uint32_t fifo_config = 0x2001;
  constexpr std::uint32_t enable = 1U << 16;
  for (const auto address : fifos) {
    device.write({.address = address, .size = word_bytes}, fifo_config);
    device.write({.address = address, .size = word_bytes}, fifo_config | enable);
  }
}

void release_mcasp_tdm(lead_a1::Mcasp &device, lead_a1::McaspPinReference &pins) {
  constexpr lead_a1::MemoryAccess rx_control{.address = 0x60, .size = word_bytes};
  constexpr lead_a1::MemoryAccess tx_control{.address = 0xa0, .size = word_bytes};
  constexpr std::uint32_t release_receive = 0x1f;
  constexpr std::uint32_t release_transmit = 0x1f00;
  static_cast<void>(
      pins.observe(device, {.clock = false, .frame = false, .receive = std::nullopt}));
  device.write(rx_control, release_receive);
  device.write(tx_control, release_transmit);
  for (const auto clock : {true, false, true, false, false, false}) {
    static_cast<void>(
        pins.observe(device, {.clock = clock, .frame = false, .receive = std::nullopt}));
  }
}

void configure_mcasp_edma(lead_a1::Edma &edma) {
  const auto parameter = [&edma](std::uint32_t address, std::span<const std::uint32_t> values) {
    for (const auto word : values) {
      edma.write({.address = address, .size = word_bytes}, word);
      address += word_bytes;
    }
  };
  constexpr std::uint32_t transmit_parameter = 0x4060;
  constexpr std::uint32_t receive_parameter = 0x4040;
  constexpr std::uint32_t linked_parameter = 0x4fa0;
  constexpr std::uint32_t link = 0x0fa0;
  constexpr std::array<std::uint32_t, 8> transmit{
      0x3206, transmit_ram, 0x40020, mcasp_fifo, 0x20, link, 0x80, 1};
  constexpr std::array<std::uint32_t, 8> next{
      0x3206, transmit_ram + dma_frame_bytes, 0x40020, mcasp_fifo, 0x20, link, 0x80, 1};
  constexpr std::array<std::uint32_t, 8> receive{
      0x2205, mcasp_fifo, 0x40020, receive_ram, 0x200000, 0xffff, 0x800000, 2};
  parameter(transmit_parameter, transmit);
  parameter(linked_parameter, next);
  parameter(receive_parameter, receive);
  constexpr lead_a1::MemoryAccess event_enable{.address = 0x1030, .size = word_bytes};
  edma.write(event_enable, 12);
}

std::uint32_t exchange_mcasp_word(lead_a1::Mcasp &device,
                                  lead_a1::McaspPinReference &pins,
                                  std::uint32_t input,
                                  bool first_slot) {
  std::uint32_t result{};
  constexpr unsigned int word_bits = 32;
  for (unsigned int bit = 0; bit < word_bits; ++bit) {
    const bool frame = first_slot && bit == 0;
    const bool receive = (input & (1U << (word_bits - 1 - bit))) != 0;
    lead_a1::McaspSerialLines lines{.clock = true, .frame = frame, .receive = receive};
    const auto wire = pins.observe(device, lines);
    if (!wire) { throw std::runtime_error("McASP transmitter did not drive the data pin"); }
    result = (result << 1) | static_cast<std::uint32_t>(*wire);
    // Data can change during a held clock. Its next falling edge samples the
    // supplied value exactly once.
    lines.receive = !receive;
    if (bit != 0) {
      const auto held = pins.stable_serial_output(device, lines);
      require(held && held->data == wire, "McASP refused a settled transmit bit");
    }
    require(pins.observe(device, lines) == wire, "Held clock changed the transmitted bit");
    lines.clock = false;
    lines.receive = receive;
    static_cast<void>(pins.observe(device, lines));
    if (first_slot && bit + 1 == word_bits) {
      constexpr lead_a1::MemoryAccess receive_level{.address = 0x101c, .size = word_bytes};
      const auto before = device.read(receive_level);
      constexpr std::uint64_t capacity = 64;
      if (before < capacity) {
        require(!pins.stable_serial_output(device, lines), "McASP skipped a receive FIFO delivery");
        static_cast<void>(pins.observe(device, lines));
        require(device.read(receive_level) == before + 1, "Held clock lost a received word");
      }
    }
  }
  return result;
}

std::uint32_t transfer_mcasp_word(lead_a1::Mcasp &device, std::uint32_t input, bool first_slot) {
  constexpr lead_a1::MemoryAccess receive_level{.address = 0x101c, .size = word_bytes};
  constexpr lead_a1::MemoryAccess receive_status{.address = 0x80, .size = word_bytes};
  constexpr std::uint32_t frame_sync = 1U << 6;
  constexpr std::uint32_t ready = 1U << 5;
  if (first_slot) { device.write(receive_status, frame_sync); }
  if (device.serial_fifo_service_pending()) { device.service_serial_fifos(); }
  const auto buffered = device.buffered_tdm_word();
  const auto transmit = device.begin_tdm_word(first_slot);
  require(buffered == transmit, "McASP buffered word changed at launch");
  require(!device.buffered_tdm_word(), "An open McASP word was offered twice");
  if (!transmit) { throw std::runtime_error("McASP TDM word has no transmit lane"); }
  const auto before = device.read(receive_level);
  if (first_slot) {
    require((device.read(receive_status) & (frame_sync | ready)) == frame_sync,
            "McASP word start must publish frame sync before receive data");
    bool refused = false;
    try {
      device.complete_tdm_word({});
    } catch (const std::runtime_error &error) {
      refused = std::string_view(error.what()) == "Unresolved McASP TDM receive word";
    }
    require(refused, "McASP accepted an unresolved active receive word");
  }
  device.complete_tdm_word(input);
  require(device.read(receive_level) == before, "McASP published a FIFO word at serial completion");
  if (first_slot) {
    require((device.read(receive_status) & ready) != 0 && device.serial_fifo_service_pending(),
            "McASP receive completion did not request FIFO service");
  }
  if (device.serial_fifo_service_pending()) { device.service_serial_fifos(); }
  if (first_slot) {
    require(device.read(receive_level) == before + 1 && (device.read(receive_status) & ready) == 0,
            "McASP FIFO service did not publish the completed word");
  }
  return *transmit;
}

void check_frame_publication(lead_a1::Mcasp &device, unsigned frame, bool word_events) {
  if (!word_events) { return; }
  constexpr unsigned frame_slots = 12;
  constexpr unsigned active_slots = 8;
  constexpr unsigned frame_count = 4;
  if (frame == 0) {
    constexpr lead_a1::MemoryAccess rx_interrupts{.address = 0x7c, .size = word_bytes};
    constexpr std::uint32_t frame_irq = 1U << 7;
    device.write(rx_interrupts, frame_irq);
    require(!device.interrupt_pending() && device.private_tdm_words() == 0,
            "Frame-start IRQ must bound the ARM before the first word");
    device.write(rx_interrupts, 0);
  }
  if (frame == 1) {
    constexpr auto buffered = (2 * frame_slots) + (active_slots - 2);
    require(device.private_tdm_words() == buffered, "Expected two frames and six private refills");
  }
  if (frame == frame_count - 1) {
    require(device.private_tdm_words() == active_slots - 2,
            "Upcoming frame must stop before the TX refill reaches its DMA threshold");
  }
}

void check_refill_deadline(const lead_a1::Mcasp &device,
                           unsigned frame,
                           unsigned slot,
                           bool word_events) {
  if (!word_events) { return; }
  constexpr unsigned request = (3 * 12) + 6;
  const auto consumed = (frame * 12) + slot + 1;
  if (consumed <= request) {
    require(device.private_tdm_words() == request - consumed,
            "Projected DMA request moved across an active or inactive slot");
  }
}

void check_mcasp_tdm_dma(bool word_events) {
  lead_a1::Mcasp device;
  lead_a1::Edma edma;
  McaspDmaFixture bus{.device = device};
  configure_mcasp_tdm(device);
  configure_mcasp_edma(edma);
  constexpr std::uint32_t output_pattern = 0x80000001;
  for (std::size_t index = 0; index < bus.outgoing.size(); ++index) {
    bus.outgoing[index] = output_pattern | (static_cast<std::uint32_t>(index) << 16);
  }
  constexpr unsigned int transmit_channel = 3;
  constexpr unsigned int receive_channel = 2;
  constexpr lead_a1::MemoryAccess tx_source{.address = 0x4064, .size = word_bytes};
  require(device.dma_requested(true) &&
              edma.transfer_fifo(transmit_channel, &bus, McaspDmaFixture::transfer) &&
              edma.read(tx_source) == transmit_ram + dma_frame_bytes &&
              device.dma_requested(true) &&
              edma.transfer_fifo(transmit_channel, &bus, McaspDmaFixture::transfer) &&
              !device.dma_requested(true) && !device.dma_requested(false),
          "TX threshold, initial frame or linked frame lost");
  lead_a1::McaspPinReference pins;
  release_mcasp_tdm(device, pins);
  constexpr std::uint32_t input_pattern = 0xa5000041;
  constexpr unsigned int active_slots = 8;
  constexpr unsigned int frame_slots = 12;
  constexpr unsigned int frame_count = 4;
  std::array<std::uint32_t, dma_frame_words> expected{};
  for (unsigned int frame = 0; frame < frame_count; ++frame) {
    check_frame_publication(device, frame, word_events);
    for (unsigned int slot = 0; slot < frame_slots; ++slot) {
      const auto word = input_pattern ^ (frame << 24) ^ (slot << 8);
      const auto observed = word_events ? transfer_mcasp_word(device, word, slot == 0)
                                        : exchange_mcasp_word(device, pins, word, slot == 0);
      if (word_events && frame == 0 && slot == 0) {
        require(device.buffered_tdm_word(1) == bus.outgoing[2], "Incorrect FIFO lookahead");
        require(device.buffered_tdm_word(active_slots - 2) == bus.outgoing[active_slots - 1],
                "Incorrect final active transmit word");
        require(device.buffered_tdm_word(active_slots - 1) == 0, "Inactive slot leaked data");
        require(!device.buffered_tdm_word(frame_slots - 1), "Lookahead crossed frame end");
        constexpr auto before_refill = (3 * frame_slots) + (active_slots - 2);
        require(device.private_tdm_words() == before_refill - 1,
                "The ARM should cross frame boundaries until the TX threshold");
      }
      check_refill_deadline(device, frame, slot, word_events);
      if (word_events && frame == frame_count - 1 && slot == active_slots - 3) {
        require(device.private_tdm_words() == 0, "The next TX refill must publish a DMA request");
      }
      if (slot < active_slots) {
        const auto index = (frame * active_slots) + slot;
        require(observed == bus.outgoing[index], "McASP transmit word or order mismatch");
        expected[index] = word;
      } else {
        require(observed == 0, "McASP did not hold the disabled slots low");
      }
    }
  }
  constexpr lead_a1::MemoryAccess receive_level{.address = 0x101c, .size = word_bytes};
  require(device.read(receive_level) == dma_frame_words && device.dma_requested(false) &&
              edma.transfer_fifo(receive_channel, &bus, McaspDmaFixture::transfer),
          "RX threshold did not produce one DMA frame");
  constexpr lead_a1::MemoryAccess rx_destination{.address = 0x404c, .size = word_bytes};
  constexpr lead_a1::MemoryAccess rx_count{.address = 0x405c, .size = word_bytes};
  require(std::ranges::equal(std::span(bus.incoming).first<dma_frame_words>(), expected) &&
              edma.read(rx_destination) == receive_ram + dma_frame_bytes &&
              edma.read(rx_count) == 1 && device.read(receive_level) == 0 &&
              !device.dma_requested(false) && device.dma_requested(true),
          "RX frame lost active slots, PaRAM progression or FIFO occupancy");
  const lead_a1::McaspSerialLines unresolved{.clock = false, .frame = {}, .receive = false};
  for (unsigned int sample = 0; sample < 2; ++sample) {
    require(!pins.stable_serial_output(device, unresolved),
            "McASP certified unresolved frame timing");
    bool refused = false;
    try {
      static_cast<void>(pins.observe(device, unresolved));
    } catch (const std::runtime_error &error) {
      refused = std::string_view(error.what()) == "Unresolved McASP TDM timing pins";
    }
    require(refused, "McASP accepted unresolved frame timing");
  }
}

void check_mcasp_private_refills() {
  constexpr unsigned frame_slots = 12;
  constexpr unsigned active_slots = 8;
  constexpr unsigned fifo_capacity = 64;
  constexpr unsigned threshold = 32;
  // One initial buffer fill, eight refills and one word below the DMA threshold.
  constexpr unsigned full_frame = fifo_capacity - threshold + active_slots + 2;
  for (const auto count : {full_frame, full_frame - 1}) {
    lead_a1::Mcasp device;
    configure_mcasp_tdm(device);
    lead_a1::McaspPinReference pins;
    release_mcasp_tdm(device, pins);
    constexpr std::array<std::uint32_t, full_frame> words{};
    device.dma_write(std::span(words).first(count));
    device.service_serial_fifos();
    const auto limit = count == full_frame ? frame_slots : active_slots - 1;
    require(device.private_tdm_words() == limit, "Incorrect McASP frame DMA deadline");
    for (unsigned slot = 0; slot < frame_slots; ++slot) {
      require(device.begin_tdm_word(slot == 0) == 0, "Missing McASP slot");
      device.service_serial_fifos();
      if (slot == limit) {
        require(device.dma_requested(true), "Expected TX DMA on the final active refill");
        break;
      }
      require(!device.dma_requested(true) && device.private_tdm_words() == limit - slot,
              "McASP counted an already serviced TX refill");
      device.complete_tdm_word(0);
      device.service_serial_fifos();
      require(!device.dma_requested(false), "Unexpected RX DMA in one frame");
    }
  }
}

void check_mcasp_held_sample_after_dma() {
  lead_a1::Mcasp device;
  configure_mcasp_tdm(device);
  lead_a1::McaspPinReference pins;
  release_mcasp_tdm(device, pins);

  constexpr lead_a1::McaspSerialLines held{.clock = false, .frame = false, .receive = {}};
  require(pins.observe(device, held) == false && pins.stable_serial_output(device, held),
          "McASP did not settle before a transmit DMA write");
  constexpr std::array<std::uint32_t, 1> outgoing{0x80000000U};
  constexpr lead_a1::MemoryAccess write_level{.address = 0x1014, .size = word_bytes};
  device.dma_write(outgoing);
  require(device.read(write_level) == 1 && !pins.stable_serial_output(device, held) &&
              pins.observe(device, held) == false && device.read(write_level) == 0,
          "Held serial output reused the state before a transmit DMA write");

  constexpr unsigned int frame_slots = 12;
  constexpr unsigned int overflowing_frames = 9;
  for (unsigned int frame = 0; frame < overflowing_frames; ++frame) {
    for (unsigned int slot = 0; slot < frame_slots; ++slot) {
      const auto word = outgoing.front() | (frame << 8) | slot;
      static_cast<void>(exchange_mcasp_word(device, pins, word, slot == 0));
    }
  }
  constexpr lead_a1::MemoryAccess read_level{.address = 0x101c, .size = word_bytes};
  constexpr std::size_t capacity = 64;
  require(device.read(read_level) == capacity && pins.stable_serial_output(device, held),
          "McASP receive FIFO must hold its pending word while full");
  std::array<std::uint32_t, 1> first{};
  device.dma_read(first);
  require(first.front() == outgoing.front() && device.read(read_level) == capacity - 1 &&
              !pins.stable_serial_output(device, held),
          "McASP did not expose the receive FIFO space");
  static_cast<void>(pins.observe(device, held));
  require(device.read(read_level) == capacity, "Held serial output skipped the pending RX word");
  std::array<std::uint32_t, capacity> remaining{};
  device.dma_read(remaining);
  constexpr auto pending_word = 0x80000800U;
  require(remaining.back() == pending_word, "McASP delivered the wrong pending RX word");
}

void check_edma_fifo_refusal() {
  lead_a1::Edma edma;
  constexpr unsigned int transmit_channel = 3;
  const auto reject = [](void *, const lead_a1::EdmaFifoFrame &) {
    throw std::invalid_argument("Owned FIFO rejected the request");
  };
  require(!edma.transfer_fifo(transmit_channel, nullptr, reject),
          "An unarmed channel issued a transfer");
  configure_mcasp_edma(edma);
  constexpr lead_a1::MemoryAccess tx_source{.address = 0x4064, .size = word_bytes};
  constexpr lead_a1::MemoryAccess tx_count{.address = 0x407c, .size = word_bytes};
  bool refused{};
  try {
    static_cast<void>(edma.transfer_fifo(transmit_channel, nullptr, reject));
  } catch (const std::invalid_argument &) { refused = true; }
  require(refused && edma.read(tx_source) == transmit_ram && edma.read(tx_count) == 1,
          "Failed FIFO transfer changed PaRAM before completion");

  constexpr lead_a1::MemoryAccess array_index{.address = 0x4070, .size = word_bytes};
  constexpr lead_a1::MemoryAccess frame_index{.address = 0x4078, .size = word_bytes};
  constexpr std::uint32_t encoded_array_index = 0xffe0;
  constexpr std::uint32_t encoded_frame_index = 0xff80;
  constexpr std::uint32_t frame_stride = 128;
  edma.write(array_index, encoded_array_index);
  edma.write(frame_index, encoded_frame_index);
  edma.write(tx_count, 2);
  bool matched{};
  const auto inspect = [](void *owner, const lead_a1::EdmaFifoFrame &frame) {
    constexpr std::int16_t array_stride = -32;
    *static_cast<bool *>(owner) =
        frame.source.array_index == array_stride && frame.destination.array_index == 0;
  };
  require(edma.transfer_fifo(transmit_channel, &matched, inspect) && matched &&
              edma.read(tx_source) == transmit_ram - frame_stride && edma.read(tx_count) == 1,
          "EDMA lost the signed source strides");
}

void check_startup_bus() {
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(io.read(io.owner, rstype, word_bytes, value) && value == 1, "Lost power-on status");
  require(io.write(io.owner, aintc_control, word_bytes, 4), "Lost AINTC control write");
  require(!io.write(io.owner, aintc_control, word_bytes, 1), "Reserved AINTC bits accepted");
  const auto denied_write = board.fault();
  require(denied_write && denied_write->operation == "write" && denied_write->cause,
          "Reserved AINTC control bits did not preserve the device error");
  require(io.read(io.owner, aintc_control, word_bytes, value) && value == 4 && !board.fault(),
          "Rejected write changed AINTC state");
  require(io.read(io.owner, spi_control, word_bytes, value) && value == 0,
          "SPI0 module missing or outside its register reset state");
  require(!io.write(io.owner, unmapped_address, word_bytes, 0), "Unmapped device accepted a write");
  const auto missing_write = board.fault();
  require(missing_write && missing_write->operation == "write" &&
              missing_write->access.address == unmapped_address &&
              missing_write->access.size == word_bytes && !missing_write->cause,
          "Unmapped device did not preserve the failing write");
  require(board.completed() == 4, "Rejected access counted as completed");
}

void check_null_leaf_bus() {
  constexpr std::uint32_t read_address = 0x4c;
  constexpr std::uint32_t write_address = 0x50;
  constexpr std::uint32_t read_pc = 0xc001c9a0;
  constexpr std::uint32_t write_pc = 0xc001c9b8;
  constexpr std::uint32_t tree = 0xc0307c88;
  constexpr std::uint32_t leaf = 0xc0307c8c;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on,
                              lead_a1::PanelStartupInput::a1r_contact_scan);
  const auto io = board.callbacks();
  std::uint32_t value = ~0U;
  require(!io.read(io.owner, read_address, word_bytes, value) && board.fault(),
          "The low bus model accepted an access without an ARM context");

  armv5::Core mcu;
  mcu.reset(read_pc);
  board.bind_core(mcu);
  auto registers = mcu.registers();
  registers.r[7] = tree;
  mcu.set_registers(registers);
  require(!io.read(io.owner, read_address, word_bytes, value) && board.fault(),
          "The low bus model accepted a different tree state");
  registers.r[12] = leaf;
  mcu.set_registers(registers);
  require(!io.read(io.owner, read_address, 2, value) && board.fault(),
          "The low bus model accepted a halfword read");
  require(io.read(io.owner, read_address, word_bytes, value) && value == 0 && !board.fault(),
          "The original null-parent read did not get the VM response");
  require(!io.write(io.owner, write_address, word_bytes, 0) && board.fault(),
          "The low bus model accepted a store at the read PC");

  registers.r.back() = write_pc;
  registers.r[0] = write_address;
  mcu.set_registers(registers);
  require(!io.write(io.owner, write_address, word_bytes, 1) && board.fault(),
          "The low bus model accepted a nonzero store");
  require(io.write(io.owner, write_address, word_bytes, 0) && !board.fault() &&
              board.completed() == 2,
          "The original null-parent store did not complete exactly once");
  require(!io.read(io.owner, write_address, word_bytes, value),
          "The low bus model accepted an unrelated read");
  const auto denied_read = board.fault();
  require(denied_read && denied_read->operation == "read" &&
              denied_read->access.address == write_address,
          "An unassigned read after the store lost its fault location");

  lead_a1::McuStartupIo reference(lead_a1::PllResetCause::power_on);
  reference.bind_core(mcu);
  const auto reference_io = reference.callbacks();
  require(!reference_io.write(reference_io.owner, write_address, word_bytes, 0) &&
              reference.fault() && reference.completed() == 0,
          "The reference profile enabled the A1R low bus response");
}

constexpr std::uint32_t pwm_reset_control = 0x83;
constexpr std::uint32_t pwm_up_count_divide_two = 0x88;

void check_pwm_output() {
  constexpr lead_a1::MemoryAccess control{.address = 0, .size = 2};
  constexpr lead_a1::MemoryAccess counter{.address = 8, .size = 2};
  constexpr lead_a1::MemoryAccess period{.address = 0xa, .size = 2};
  constexpr lead_a1::MemoryAccess compare_control{.address = 0xe, .size = 2};
  constexpr lead_a1::MemoryAccess compare_b{.address = 0x14, .size = 2};
  constexpr lead_a1::MemoryAccess action_b{.address = 0x18, .size = 2};
  constexpr std::uint32_t immediate_compare = 0x50;
  constexpr std::uint32_t set_at_zero_clear_at_compare = 0x102;
  lead_a1::Ehrpwm pwm;
  require(pwm.read(control) == pwm_reset_control && pwm.read(counter) == 0 && !pwm.output_b(),
          "eHRPWM did not reset with a frozen counter and no output observation");
  pwm.write(control, pwm_up_count_divide_two);
  pwm.write(period, 3);
  pwm.write(compare_control, immediate_compare);
  pwm.write(compare_b, 2);
  pwm.write(action_b, set_at_zero_clear_at_compare);
  pwm.advance(7);
  require(pwm.read(counter) == 3 && pwm.output_b() == false, "Lost compare B clear edge");
  pwm.advance(1);
  require(pwm.read(counter) == 0 && pwm.output_b() == true, "Lost zero-count set edge");
  pwm.begin_instruction();
  pwm.write(compare_b, 1);
  pwm.abort_instruction();
  pwm.advance(3);
  require(pwm.read(counter) == 1 && pwm.output_b() == true, "Aborted PWM write changed its edge");
  pwm.advance(1);
  require(pwm.read(counter) == 2 && pwm.output_b() == false, "Lost prescaler phase at compare B");
  pwm.write(compare_b, 0);
  pwm.advance(4);
  require(pwm.read(counter) == 0 && pwm.output_b() == false,
          "Coincident compare B and zero edges lost the documented priority");
}

void check_pwm_clock_gate() {
  constexpr std::uint32_t pwm0 = 0x01f00000;
  constexpr std::uint32_t kick0 = 0x01c14038;
  constexpr std::uint32_t kick1 = 0x01c1403c;
  constexpr std::uint32_t clock_gate = 0x01c14180;
  constexpr std::uint32_t psc0_status = 0x01c10128;
  constexpr std::uint32_t psc0_module17 = 0x01c10a44;
  constexpr std::uint32_t psc_command = 0x01e27120;
  constexpr std::uint32_t psc_status = 0x01e27128;
  constexpr std::uint32_t pwm_power = 0x01e27a44;
  constexpr std::uint32_t key0 = 0x83e70b13;
  constexpr std::uint32_t key1 = 0x95a4f1e0;
  constexpr std::uint32_t pwm_sync = 1U << 12;
  constexpr std::uint64_t clock_opened_at = 16;
  constexpr std::uint64_t clock_closed_at = 24;
  constexpr std::uint64_t reset_requested_at = 40;
  constexpr auto reset_completed_at = reset_requested_at + 1;
  constexpr unsigned int halfword_bytes = 2;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  const auto at_counter = [&](std::uint64_t cycle, std::uint32_t expected) {
    board.arm_boundary(cycle);
    require(io.read(io.owner, pwm0 + 8, halfword_bytes, value) && value == expected,
            "eHRPWM counter did not follow the qualified SYSCLK2 and gate edges");
  };
  require(io.write(io.owner, pwm0, halfword_bytes, pwm_up_count_divide_two) &&
              io.write(io.owner, pwm0 + 0xa, halfword_bytes, 3),
          "eHRPWM time-base setup was not mapped");
  require(!io.write(io.owner, clock_gate, word_bytes, pwm_sync), "KICK lock allowed eHRPWM clocks");
  at_counter(clock_opened_at, 0);
  require(io.write(io.owner, kick0, word_bytes, key0) &&
              io.write(io.owner, kick1, word_bytes, key1) &&
              io.write(io.owner, clock_gate, word_bytes, pwm_sync),
          "The protected time-base clock gate did not open");
  at_counter(clock_closed_at, 2);
  require(io.write(io.owner, clock_gate, word_bytes, 0), "The time-base clock gate did not close");
  at_counter(reset_requested_at, 2);
  require(!io.write(io.owner, clock_gate, word_bytes, pwm_sync | 1U) &&
              !io.read(io.owner, pwm0, word_bytes, value),
          "Unsupported SYSCFG fields or eHRPWM width were accepted");
  require(!io.write(io.owner, psc0_module17, word_bytes, 0),
          "PSC0 accepted the eHRPWM module index");
  require(io.write(io.owner, pwm_power, word_bytes, 0) &&
              io.write(io.owner, psc_command, word_bytes, 1),
          "The eHRPWM PSC reset was not accepted");
  board.arm_boundary(reset_requested_at);
  require(io.read(io.owner, psc_status, word_bytes, value) && value == 1 &&
              io.read(io.owner, psc0_status, word_bytes, value) && value == 0,
          "The eHRPWM transition did not stay in PSC1");
  board.arm_boundary(reset_completed_at);
  require(!io.read(io.owner, pwm0, halfword_bytes, value), "PSC reset still allowed eHRPWM access");
  require(io.write(io.owner, pwm_power, word_bytes, 3) &&
              io.write(io.owner, psc_command, word_bytes, 1),
          "The eHRPWM PSC enable was not accepted");
  board.arm_boundary(reset_completed_at);
  board.arm_boundary(reset_completed_at + 1);
  require(io.read(io.owner, pwm0, halfword_bytes, value) && value == pwm_reset_control,
          "PSC enable did not restore the eHRPWM reset state");
}

void check_edma_configuration() {
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  const auto read = [&](std::uint32_t address) {
    std::uint32_t value = 0;
    require(io.read(io.owner, address, word_bytes, value), "EDMA3 read failed");
    return value;
  };
  const auto write = [&](std::uint32_t address, std::uint32_t value) {
    require(io.write(io.owner, address, word_bytes, value), "EDMA3 write failed");
  };
  constexpr std::uint32_t queue0 = 0x01c00240;
  constexpr std::uint32_t queue1 = 0x01c00244;
  constexpr std::uint32_t region0 = 0x01c00340;
  constexpr std::uint32_t region1 = 0x01c00348;
  constexpr std::uint32_t global_eer = 0x01c01020;
  constexpr std::uint32_t global_enable = 0x01c01030;
  constexpr std::uint32_t region0_eer = 0x01c02020;
  constexpr std::uint32_t region0_disable = 0x01c02028;
  constexpr std::uint32_t region1_eer = 0x01c02220;
  constexpr std::uint32_t region1_enable = 0x01c02230;
  constexpr std::uint32_t first_word = 0x01c04000;
  constexpr std::uint32_t last_word = 0x01c04ffc;
  constexpr std::uint32_t manual_trigger = 0x01c01010;
  constexpr std::uint32_t initially_enabled = 0x302;
  constexpr std::uint32_t region0_channels = 0x103;
  constexpr std::uint32_t region0_visible = 0x102;
  constexpr std::uint32_t region1_channel = 0x100;
  constexpr std::uint32_t disable_request = 0x202;
  constexpr std::uint32_t enabled_after_shadow_writes = 0x300;
  constexpr std::uint32_t other_channel = 4;
  constexpr std::uint32_t queue_choice = 0x10000010;
  constexpr std::uint32_t parameter_value = 0x3412;

  require(read(queue0) == 0 && read(region0) == 0 && read(global_eer) == 0,
          "EDMA3 configuration reset values");
  write(global_enable, initially_enabled);
  require(read(region0_eer) == 0, "EDMA3 unowned event visible in shadow region");
  write(region0, region0_channels);
  write(region1, region1_channel);
  require(read(region0_eer) == region0_visible && read(region1_eer) == region1_channel,
          "EDMA3 shadow read masks");
  write(region0_disable, disable_request);
  write(region1_enable, other_channel);
  require(read(global_eer) == enabled_after_shadow_writes, "EDMA3 shadow write masks");

  write(queue0, queue_choice);
  require(read(queue0) == queue_choice && read(queue1) == 0, "EDMA3 queue register isolation");
  require(!io.write(io.owner, queue0, word_bytes, 2) && read(queue0) == queue_choice,
          "Invalid EDMA3 queue modified state");
  std::uint32_t unknown = 0;
  require(!io.read(io.owner, first_word, word_bytes, unknown),
          "EDMA3 unknown PaRAM read succeeded");
  const auto read_fault = board.fault();
  require(read_fault && read_fault->cause, "EDMA3 PaRAM reset state must remain unknown");
  write(first_word, 0);
  write(last_word, parameter_value);
  require(read(first_word) == 0 && read(last_word) == parameter_value, "EDMA3 PaRAM word readback");
  require(!io.write(io.owner, last_word, 2, 1) && read(last_word) == parameter_value,
          "Malformed EDMA3 PaRAM write modified state");
  require(!io.write(io.owner, manual_trigger, word_bytes, 1),
          "Unqualified EDMA3 manual transfer was accepted");
  const auto trigger_fault = board.fault();
  require(trigger_fault && trigger_fault->cause, "EDMA3 manual transfer lost the device error");
}

void check_edma_transaction() {
  lead_a1::Edma edma;
  constexpr lead_a1::MemoryAccess access{.address = 0x4018, .size = 4};
  constexpr std::uint32_t committed = 0x1234;
  constexpr std::uint32_t staged = 0x5678;
  edma.begin_instruction();
  edma.write(access, committed);
  edma.commit_instruction();
  edma.begin_instruction();
  edma.write(access, staged);
  require(edma.read(access) == staged, "EDMA3 PaRAM staged readback");
  edma.abort_instruction();
  require(edma.read(access) == committed, "EDMA3 PaRAM rollback");
}

void check_usb_reset_and_phy() {
  constexpr std::uint32_t kick0 = 0x01c14038;
  constexpr std::uint32_t kick1 = 0x01c1403c;
  constexpr std::uint32_t cfgchip2 = 0x01c14184;
  constexpr std::uint32_t unlock0 = 0x83e70b13;
  constexpr std::uint32_t unlock1 = 0x95a4f1e0;
  constexpr std::uint32_t reset_config = 0xef00;
  constexpr std::uint32_t active_phy = 0x4b42;
  constexpr std::uint32_t powered_down_phy = 0x4f42;
  constexpr std::uint32_t clock_good = 0x20000;
  constexpr std::uint64_t reset_start = 100;
  constexpr std::uint64_t reset_done = 116;
  constexpr std::uint64_t first_lock = 200;
  constexpr std::uint64_t cancel_lock = 250;
  constexpr std::uint64_t second_lock = 300;
  constexpr std::uint64_t lock_done = 376;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(io.read(io.owner, usb_control, word_bytes, value) && value == 0 &&
              io.write(io.owner, usb_control, word_bytes, 1),
          "USB0 lost its reset request");
  board.arm_boundary(reset_start);
  require(board.next_event_cycle() == reset_done, "USB0 reset completion deadline mismatch");
  board.arm_boundary(reset_done - 1);
  require(io.read(io.owner, usb_control, word_bytes, value) && value == 1,
          "USB0 released reset early");
  board.arm_boundary(reset_done);
  require(io.read(io.owner, usb_control, word_bytes, value) && value == 0 &&
              !board.next_event_cycle(),
          "USB0 reset did not self-clear");

  require(io.read(io.owner, cfgchip2, word_bytes, value) && value == reset_config &&
              !io.write(io.owner, cfgchip2, word_bytes, active_phy),
          "USB PHY reset state or KICK protection missing");
  require(io.write(io.owner, kick0, word_bytes, unlock0) &&
              io.write(io.owner, kick1, word_bytes, unlock1) &&
              io.write(io.owner, cfgchip2, word_bytes, active_phy | clock_good),
          "USB PHY configuration rejected");
  board.arm_boundary(first_lock);
  require(board.next_event_cycle().has_value() && io.read(io.owner, cfgchip2, word_bytes, value) &&
              value == active_phy,
          "USB PHY accepted a software write to clock-good");
  require(io.write(io.owner, cfgchip2, word_bytes, powered_down_phy),
          "USB PHY power-down rejected");
  board.arm_boundary(cancel_lock);
  require(!board.next_event_cycle(), "USB PHY power-down left a pending lock");
  require(io.write(io.owner, cfgchip2, word_bytes, active_phy), "USB PHY restart rejected");
  board.arm_boundary(second_lock);
  require(board.next_event_cycle() == lock_done, "USB PHY lock deadline mismatch");
  board.arm_boundary(lock_done);
  require(io.read(io.owner, cfgchip2, word_bytes, value) && value == (active_phy | clock_good),
          "USB PHY did not publish the lock");
}

void check_usb_endpoints() {
  constexpr std::uint32_t index = 0x01e0040e;
  constexpr std::uint32_t tx_size = 0x01e00462;
  constexpr std::uint32_t tx_address = 0x01e00464;
  constexpr std::uint32_t tx_maximum = 0x01e00410;
  constexpr std::uint32_t ep2_csr = 0x01e00522;
  constexpr std::uint32_t irq_mask = 0x01e0002c;
  constexpr std::uint32_t set_mask = 0x01e00030;
  constexpr std::uint32_t clear_mask = 0x01e00034;
  constexpr std::uint32_t packet_bytes = 64;
  constexpr std::uint32_t double_banked_64 = 0x13;
  constexpr std::uint32_t fifo_start = 8;
  constexpr std::uint32_t index_with_upper_source_bits = 0xffffff02;
  constexpr unsigned int halfword_bytes = 2;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(io.write(io.owner, index, 1, index_with_upper_source_bits) &&
              io.write(io.owner, tx_size, 1, double_banked_64) &&
              io.write(io.owner, tx_address, halfword_bytes, fifo_start) &&
              io.write(io.owner, tx_maximum, halfword_bytes, packet_bytes) &&
              io.write(io.owner, index, 1, 1) &&
              io.read(io.owner, tx_address, halfword_bytes, value) && value == 0,
          "USB0 endpoint setup leaked across INDEX");
  require(io.write(io.owner, index, 1, 2) && io.read(io.owner, tx_size, 1, value) &&
              value == double_banked_64 && io.read(io.owner, tx_address, halfword_bytes, value) &&
              value == fifo_start && io.read(io.owner, tx_maximum, halfword_bytes, value) &&
              value == packet_bytes,
          "USB0 lost the programmed endpoint configuration");
  require(io.write(io.owner, set_mask, word_bytes, 3) &&
              io.write(io.owner, clear_mask, word_bytes, 1) &&
              io.read(io.owner, irq_mask, word_bytes, value) && value == 2,
          "USB0 endpoint IRQ mask set/clear mismatch");
  require(io.read(io.owner, ep2_csr, halfword_bytes, value) && value == 0 &&
              !io.write(io.owner, ep2_csr, halfword_bytes, 1),
          "USB0 detached endpoint accepted a packet transfer");
}

void check_i2c_handoff() {
  constexpr std::uint32_t status = 0x01e28008;
  constexpr std::uint32_t config = 0x01e28024;
  constexpr std::uint32_t vector = 0x01e28028;
  constexpr std::uint32_t prescaler = 0x01e28030;
  constexpr std::uint32_t pin_input = 0x01e28050;
  constexpr std::uint32_t release = 0x20;
  constexpr std::uint32_t start = 0x2000;
  constexpr std::uint32_t transmit_empty = 0x400;
  constexpr std::uint32_t transmit_ready = 0x10;
  constexpr std::uint32_t prescale_divisor = 10;
  constexpr std::uint32_t idle_lines = 3;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(io.read(io.owner, status, word_bytes, value) &&
              value == (transmit_empty | transmit_ready),
          "I2C1 lost its reset status");
  require(io.write(io.owner, prescaler, word_bytes, prescale_divisor) &&
              io.write(io.owner, config, word_bytes, release) &&
              io.write(io.owner, status, word_bytes, transmit_empty | transmit_ready) &&
              io.write(io.owner, prescaler, word_bytes, 1),
          "I2C1 startup configuration rejected");
  require(io.read(io.owner, status, word_bytes, value) && value == transmit_empty &&
              io.read(io.owner, prescaler, word_bytes, value) && value == prescale_divisor &&
              io.read(io.owner, pin_input, word_bytes, value) && value == idle_lines &&
              io.read(io.owner, vector, word_bytes, value) && value == 0,
          "I2C1 returned the wrong idle or configuration state");
  require(!io.write(io.owner, config, word_bytes, release | start),
          "I2C1 accepted a transfer without an EEPROM link");
  const auto denied_transfer = board.fault();
  require(denied_transfer && denied_transfer->cause, "I2C1 transfer lost its device fault");
  require(io.read(io.owner, config, word_bytes, value) && value == release,
          "I2C1 changed mode after a rejected transfer");
  require(io.write(io.owner, config, word_bytes, 0) &&
              io.read(io.owner, status, word_bytes, value) &&
              value == (transmit_empty | transmit_ready),
          "I2C1 software reset did not restore transmit-ready status");
}

class I2cFixture {
public:
  static constexpr std::uint32_t i2c0_base = 0x01c22000;
  static constexpr std::uint32_t i2c1_base = 0x01e28000;
  static constexpr std::uint32_t interrupt_mask = 0x04;
  static constexpr std::uint32_t status = 0x08;
  static constexpr std::uint32_t low_divider = 0x0c;
  static constexpr std::uint32_t high_divider = 0x10;
  static constexpr std::uint32_t count = 0x14;
  static constexpr std::uint32_t receive = 0x18;
  static constexpr std::uint32_t address = 0x1c;
  static constexpr std::uint32_t transmit = 0x20;
  static constexpr std::uint32_t mode = 0x24;
  static constexpr std::uint32_t vector = 0x28;
  static constexpr std::uint32_t prescaler = 0x30;

  explicit I2cFixture(std::uint32_t base, std::span<const std::byte> eeprom = {})
      : I2cFixture(base, lead_a1::EepromInput{.bytes = eeprom}) {}

  I2cFixture(std::uint32_t base, lead_a1::EepromInput eeprom)
      : base_(base),
        board_(lead_a1::PllResetCause::power_on,
               lead_a1::PanelStartupInput::reference,
               {.eeprom = eeprom, .firmware_bundle = {}}) {}

  void write(std::uint32_t offset, std::uint32_t value) {
    const auto io = board_.callbacks();
    require(io.write(io.owner, base_ + offset, word_bytes, value), "I2C write failed");
  }

  [[nodiscard]] std::uint32_t read(std::uint32_t offset) { return read_mmio(base_ + offset); }

  [[nodiscard]] std::uint32_t read_mmio(std::uint32_t mmio_address) {
    std::uint32_t value = 0;
    const auto io = board_.callbacks();
    require(io.read(io.owner, mmio_address, word_bytes, value), "MMIO read failed during I2C test");
    return value;
  }

  void grant(std::uint64_t duration) {
    clock(duration);
    require(!board_.fault(), "Scheduled I2C transfer failed");
  }

  void advance(std::uint64_t duration) {
    cycles_ += duration;
    board_.arm_boundary(cycles_);
    require(!board_.fault(), "I2C advance failed");
  }

  void clock(std::uint64_t duration) {
    board_.arm_boundary(cycles_);
    const auto deadline = cycles_ + duration;
    require(board_.next_event_cycle() == deadline, "Wrong I2C deadline");
    board_.arm_boundary(deadline - 1);
    require(board_.next_event_cycle() == deadline, "I2C byte completed early");
    board_.arm_boundary(deadline);
    cycles_ = deadline;
  }

  [[nodiscard]] const std::optional<lead_a1::McuIoFault> &fault() const { return board_.fault(); }

  [[nodiscard]] std::span<const std::byte> eeprom_image() const { return board_.eeprom_image(); }

  void start(std::uint32_t request) {
    write(count, 1);
    write(mode, request);
  }

private:
  std::uint32_t base_;
  lead_a1::McuStartupIo board_;
  std::uint64_t cycles_{};
};

void check_panel_adc_bus() {
  using Bus = I2cFixture;
  constexpr std::uint32_t release = 0x20;
  constexpr std::uint32_t enable_receive_irq = 0x08;
  constexpr std::uint32_t receive_event = 4;
  constexpr std::uint32_t busy = 0x1000;
  constexpr std::uint32_t register_ready = 4;
  constexpr std::uint32_t stopped = 0x20;
  constexpr std::uint32_t nack = 2;
  constexpr std::uint32_t write_and_stop = 0x2e20;
  constexpr std::uint32_t write_repeated_start = 0x2620;
  constexpr std::uint32_t read_and_stop = 0x2c20;
  constexpr std::uint32_t adc_address = 0x65;
  constexpr std::uint32_t adc_setup = 0xa8;
  constexpr std::uint32_t select_channel = 0x61;
  constexpr std::uint32_t midscale = 0x80;
  // AUXCLK/3/20 yields a 400 kHz SCL. A byte with ACK takes nine SCL periods.
  constexpr std::uint64_t scl_cycles = 1'140;
  constexpr std::uint64_t byte_cycles = 10'260;
  Bus bus(Bus::i2c0_base);
  bus.write(Bus::prescaler, 2);
  bus.write(Bus::low_divider, 5);
  bus.write(Bus::high_divider, 5);
  bus.write(Bus::mode, release);
  bus.write(Bus::interrupt_mask, enable_receive_irq);
  bus.write(Bus::address, adc_address);
  bus.start(write_and_stop);
  bus.write(Bus::transmit, adc_setup);
  bus.grant(byte_cycles);
  bus.grant(byte_cycles);
  bus.grant(scl_cycles);
  require((bus.read(Bus::status) & (busy | stopped | nack)) == stopped,
          "I2C0 setup did not finish without NACK");
  bus.write(Bus::status, stopped);

  bus.start(write_repeated_start);
  bus.write(Bus::transmit, select_channel);
  bus.grant(byte_cycles);
  bus.grant(byte_cycles);
  require((bus.read(Bus::status) & (busy | register_ready)) == (busy | register_ready),
          "I2C0 lost the bus before the repeated START");
  bus.start(read_and_stop);
  bus.grant(byte_cycles);
  bus.grant(byte_cycles);
  require(bus.read(Bus::vector) == receive_event && bus.read(Bus::receive) == midscale &&
              bus.read(Bus::vector) == 0,
          "I2C0 ADC byte or interrupt acknowledgement was incorrect");
  bus.grant(scl_cycles);
  bus.write(Bus::status, stopped);

  bus.write(Bus::address, adc_address + 1);
  bus.start(read_and_stop);
  bus.grant(byte_cycles);
  bus.grant(scl_cycles);
  require((bus.read(Bus::status) & (busy | stopped | nack)) == (stopped | nack),
          "I2C0 disconnected address was acknowledged");
}

void check_eeprom_bus() {
  using Bus = I2cFixture;
  constexpr std::uint32_t release = 0x20;
  constexpr std::uint32_t enable_receive_irq = 0x08;
  constexpr std::uint32_t receive_event = 4;
  constexpr std::uint32_t write_repeated_start = 0x2620;
  constexpr std::uint32_t write_and_stop = 0x2e20;
  constexpr std::uint32_t read_and_stop = 0x2c20;
  constexpr std::uint32_t stopped = 0x20;
  constexpr std::uint32_t nack = 0x02;
  constexpr std::uint32_t final_bank = 0x53;
  constexpr std::uint32_t other_bank = 0x51;
  constexpr std::uint32_t other_device = 0x54;
  constexpr std::uint32_t address_byte = 0xff;
  constexpr std::uint32_t aintc_pending_bank1 = 0xfffee204;
  constexpr unsigned int i2c1_pending_bit = 19; // Global source 51.
  constexpr std::uint8_t final_byte = 0x36;
  constexpr std::uint8_t first_byte = 0x8e;
  // SYSCLK4 is one tick per four ARM base cycles. The selected SCL period is 60 ticks.
  constexpr std::uint64_t scl_cycles = 240;
  constexpr std::uint64_t byte_cycles = 2'160;
  std::vector<std::byte> data(lead_a1::SerialEeprom::size);
  data.front() = std::byte{first_byte};
  data.back() = std::byte{final_byte};
  Bus bus(Bus::i2c1_base, data);
  bus.write(Bus::prescaler, 2);
  bus.write(Bus::low_divider, 5);
  bus.write(Bus::high_divider, 5);
  bus.write(Bus::mode, release);
  bus.write(Bus::interrupt_mask, enable_receive_irq);
  bus.write(Bus::address, final_bank);
  bus.write(Bus::count, 2);
  bus.write(Bus::mode, write_repeated_start);
  bus.write(Bus::transmit, address_byte);
  bus.grant(byte_cycles);
  bus.grant(byte_cycles);
  bus.write(Bus::transmit, address_byte);
  bus.grant(byte_cycles);

  bus.write(Bus::address, other_bank);
  bus.write(Bus::count, 2);
  bus.write(Bus::mode, read_and_stop);
  bus.grant(byte_cycles);
  bus.grant(byte_cycles);
  require(bus.read_mmio(aintc_pending_bank1) == (1U << i2c1_pending_bit),
          "I2C1 receive-ready did not pulse AINTC source 51");
  require(bus.read(Bus::vector) == receive_event && bus.read(Bus::receive) == final_byte,
          "I2C1 current-address read replaced the selected bank");
  bus.grant(byte_cycles);
  require(bus.read(Bus::vector) == receive_event && bus.read(Bus::receive) == first_byte,
          "I2C1 sequential read failed to wrap the device address");
  bus.grant(scl_cycles);
  bus.write(Bus::status, stopped);

  bus.write(Bus::address, other_device);
  bus.start(read_and_stop);
  bus.grant(byte_cycles);
  bus.grant(scl_cycles);
  require((bus.read(Bus::status) & nack) != 0, "I2C1 acknowledged a different A2 device");
  bus.write(Bus::status, nack | stopped);
  bus.write(Bus::address, final_bank);
  constexpr unsigned int incomplete_word_address = 1;
  bus.write(Bus::count, incomplete_word_address);
  bus.write(Bus::mode, write_and_stop);
  bus.clock(byte_cycles);
  const auto &fault = bus.fault();
  require(fault && fault->access.address == Bus::i2c1_base && fault->cause,
          "I2C1 lost the contextual fault for an incomplete EEPROM word address");
}

constexpr std::uint64_t eeprom_scl_cycles = 240;
constexpr std::uint64_t eeprom_byte_cycles = 2'160;

void require_eeprom_probe(I2cFixture &bus, bool acknowledged) {
  using Bus = I2cFixture;
  constexpr std::uint32_t transmit_probe = 0x26a0;
  constexpr std::uint32_t register_ready = 0x04;
  constexpr std::uint32_t stop = 0x0800;
  constexpr std::uint32_t busy = 0x1000;
  constexpr std::uint32_t nack = 0x02;
  constexpr std::uint32_t stopped = 0x20;
  bus.write(Bus::count, 0);
  bus.write(Bus::mode, transmit_probe);
  bus.grant(eeprom_byte_cycles);
  const auto result = bus.read(Bus::status) & (register_ready | busy | nack);
  require(result == (register_ready | busy | (acknowledged ? 0 : nack)),
          "I2C1 address probe completed with the wrong ACK status");
  bus.write(Bus::mode, bus.read(Bus::mode) | stop);
  bus.grant(eeprom_scl_cycles);
  require((bus.read(Bus::status) & (busy | stopped)) == stopped,
          "I2C1 address probe did not release on STOP");
  bus.write(Bus::status, nack | stopped);
}

std::uint32_t read_eeprom_byte(I2cFixture &bus, std::uint16_t address) {
  using Bus = I2cFixture;
  constexpr unsigned int address_shift = 8;
  constexpr std::uint16_t byte_mask = 0xff;
  constexpr std::uint32_t select_word = 0x2620;
  constexpr std::uint32_t read_and_stop = 0x2c20;
  bus.write(Bus::count, 2);
  bus.write(Bus::mode, select_word);
  bus.write(Bus::transmit, address >> address_shift);
  bus.grant(eeprom_byte_cycles);
  bus.grant(eeprom_byte_cycles);
  bus.write(Bus::transmit, address & byte_mask);
  bus.grant(eeprom_byte_cycles);
  bus.start(read_and_stop);
  bus.grant(eeprom_byte_cycles);
  bus.grant(eeprom_byte_cycles);
  const auto value = bus.read(Bus::receive);
  bus.grant(eeprom_scl_cycles);
  return value;
}

void configure_eeprom(I2cFixture &bus) {
  using Bus = I2cFixture;
  constexpr std::uint32_t release = 0x20;
  constexpr std::uint32_t eeprom_address = 0x50;
  bus.write(Bus::prescaler, 2);
  bus.write(Bus::low_divider, 5);
  bus.write(Bus::high_divider, 5);
  bus.write(Bus::mode, release);
  bus.write(Bus::address, eeprom_address);
}

void send_eeprom_page(I2cFixture &bus, std::span<const std::uint8_t> bytes) {
  using Bus = I2cFixture;
  constexpr std::uint32_t write_and_stop = 0x2e20;
  bus.write(Bus::count, static_cast<std::uint32_t>(bytes.size()));
  bus.write(Bus::mode, write_and_stop);
  bus.grant(eeprom_byte_cycles);
  for (const auto byte : bytes) {
    bus.write(Bus::transmit, byte);
    bus.grant(eeprom_byte_cycles);
  }
}

constexpr std::uint16_t end_of_eeprom_page = 0x00ff;
constexpr std::uint8_t untouched_eeprom = 0x71;
constexpr std::uint8_t first_eeprom_byte = 0x21;
constexpr std::uint8_t second_eeprom_byte = 0x3c;
constexpr std::uint8_t last_eeprom_byte = 0xa7;
constexpr std::uint64_t eeprom_write_cycles = 456'000;
constexpr std::array wrapped_page{
    std::uint8_t{0}, std::uint8_t{0xff}, last_eeprom_byte, first_eeprom_byte, second_eeprom_byte};

void check_eeprom_page_write() {
  using Bus = I2cFixture;
  const std::vector<std::byte> image(lead_a1::SerialEeprom::size, std::byte{untouched_eeprom});
  Bus bus(Bus::i2c1_base, image);
  configure_eeprom(bus);
  send_eeprom_page(bus, wrapped_page);
  require(std::ranges::equal(bus.eeprom_image(), image), "EEPROM page became visible before STOP");
  bus.grant(eeprom_scl_cycles);
  bus.advance(eeprom_write_cycles - 1);
  require(std::ranges::equal(bus.eeprom_image(), image),
          "EEPROM page became visible before write completion");
  bus.grant(1);
  auto expected = image;
  expected[0] = std::byte{first_eeprom_byte};
  expected[1] = std::byte{second_eeprom_byte};
  expected[end_of_eeprom_page] = std::byte{last_eeprom_byte};
  require(std::ranges::equal(bus.eeprom_image(), expected) &&
              image[end_of_eeprom_page] == std::byte{untouched_eeprom},
          "Idle EEPROM completion did not publish exactly the page writes");
  Bus restarted(Bus::i2c1_base, bus.eeprom_image());
  configure_eeprom(restarted);
  require(read_eeprom_byte(restarted, end_of_eeprom_page) == last_eeprom_byte &&
              read_eeprom_byte(restarted, 0) == first_eeprom_byte &&
              read_eeprom_byte(restarted, 1) == second_eeprom_byte &&
              read_eeprom_byte(restarted, end_of_eeprom_page + 1) == untouched_eeprom,
          "A fresh board did not read the committed page contents");
}

void check_eeprom_ack_boundary() {
  using Bus = I2cFixture;
  const std::vector<std::byte> image(lead_a1::SerialEeprom::size, std::byte{untouched_eeprom});
  Bus bus(Bus::i2c1_base, image);
  configure_eeprom(bus);
  send_eeprom_page(bus, wrapped_page);
  bus.grant(eeprom_scl_cycles);
  // The first probe and its STOP occur while busy. The second address byte
  // completes at the exact clock that the EEPROM becomes ready.
  bus.advance(eeprom_write_cycles - (2 * eeprom_byte_cycles) - eeprom_scl_cycles);
  require_eeprom_probe(bus, false);
  require_eeprom_probe(bus, true);
}

void verify_eeprom_working_copy(const std::filesystem::path &path, bool hold_after_write) {
  using Bus = I2cFixture;
  lead_a1::EepromFile file(path);
  bool locked = false;
  try {
    const lead_a1::EepromFile duplicate(path);
  } catch (const std::runtime_error &error) {
    locked = std::string_view(error.what()) == "The EEPROM working copy is already open";
  }
  require(locked, "Two VM owners acquired the same EEPROM working copy");
  const auto image = file.load();
  Bus bus(Bus::i2c1_base,
          lead_a1::EepromInput{
              .bytes = image,
              .publication = {.owner = &file,
                              .write = [](void *owner, std::span<const std::byte> data) {
                                static_cast<lead_a1::EepromFile *>(owner)->publish(data);
                              }}});
  configure_eeprom(bus);
  send_eeprom_page(bus, wrapped_page);
  bus.grant(eeprom_scl_cycles);
  bus.advance(eeprom_write_cycles - 1);
  require(file.load() == image, "The EEPROM working copy exposed an unfinished page");
  bus.grant(1);
  require(std::ranges::equal(file.load(), bus.eeprom_image()),
          "The scheduled page was not published to the EEPROM working copy");
  if (hold_after_write) {
    std::cout << "EEPROM page published\n";
    std::cout.flush();
    static_cast<void>(std::cin.get());
  }
}

void verify_reopened_eeprom(const std::filesystem::path &path) {
  using Bus = I2cFixture;
  const lead_a1::EepromFile reopened(path);
  const auto image = reopened.load();
  Bus bus(Bus::i2c1_base, image);
  configure_eeprom(bus);
  require(read_eeprom_byte(bus, 0) == first_eeprom_byte &&
              read_eeprom_byte(bus, 1) == second_eeprom_byte &&
              read_eeprom_byte(bus, end_of_eeprom_page) == last_eeprom_byte,
          "A fresh VM board did not reload the saved EEPROM page through I2C1");
}

void verify_eeprom_rename_failure(const std::filesystem::path &path) {
  const lead_a1::EepromFile file(path);
  const auto original = file.load();
  auto backup = path;
  backup += ".saved";
  std::filesystem::rename(path, backup);
  require(std::filesystem::create_directory(path), "Prepare a blocked EEPROM replacement");
  auto image = original;
  image[0] = std::byte{0x01};
  bool refused = false;
  try {
    file.publish(image);
  } catch (const std::runtime_error &) { refused = true; }
  require(refused && std::filesystem::is_directory(path) &&
              lead_a1::read_eeprom_image(backup) == original,
          "Failed EEPROM publication lost or overwrote a working-copy file");
  require(std::filesystem::remove(path), "Remove the empty EEPROM replacement blocker");
  std::filesystem::rename(backup, path);
}

void check_eeprom_publication_failure() {
  using Bus = I2cFixture;
  const std::vector<std::byte> image(lead_a1::SerialEeprom::size, std::byte{untouched_eeprom});
  unsigned attempts = 0;
  Bus bus(
      Bus::i2c1_base,
      lead_a1::EepromInput{
          .bytes = image,
          .publication = {.owner = &attempts, .write = [](void *owner, std::span<const std::byte>) {
                            ++*static_cast<unsigned *>(owner);
                            throw std::runtime_error("Owned EEPROM publication failure");
                          }}});
  configure_eeprom(bus);
  send_eeprom_page(bus, wrapped_page);
  bus.grant(eeprom_scl_cycles);
  bus.clock(eeprom_write_cycles);
  const auto &fault = bus.fault();
  require(fault && fault->operation == "I2C1 EEPROM page completion" &&
              fault->access.address == Bus::i2c1_base && attempts == 1,
          "A failed EEPROM publication did not stop at its owning event");
}

void check_uart_handoff() {
  constexpr std::uint32_t buffer = 0x01d0c000;
  constexpr std::uint32_t ier = 0x01d0c004;
  constexpr std::uint32_t fifo = 0x01d0c008;
  constexpr std::uint32_t lcr = 0x01d0c00c;
  constexpr std::uint32_t lsr = 0x01d0c014;
  constexpr std::uint32_t dll = 0x01d0c020;
  constexpr std::uint32_t dlh = 0x01d0c024;
  constexpr std::uint32_t power = 0x01d0c030;
  constexpr std::uint32_t fifo_reset_enable = 7;
  constexpr std::uint32_t fifo_enabled = 0xc1;
  constexpr std::uint32_t transmitter_empty = 0x60;
  constexpr std::uint32_t divisor_low = 0xc8;
  constexpr std::uint32_t latch_access = 0x80;
  constexpr std::uint32_t startup_power = 0xe001;
  constexpr std::uint32_t startup_power_readback = 0x6003;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(io.write(io.owner, power, word_bytes, 0) &&
              io.write(io.owner, dll, word_bytes, divisor_low) &&
              io.write(io.owner, dlh, word_bytes, 1) &&
              io.write(io.owner, fifo, word_bytes, fifo_reset_enable) &&
              io.read(io.owner, fifo, word_bytes, value) && value == fifo_enabled,
          "UART1 rejected the divisor or FIFO setup");
  require(io.write(io.owner, fifo, word_bytes, 0) &&
              io.write(io.owner, lcr, word_bytes, latch_access) &&
              io.read(io.owner, buffer, word_bytes, value) && value == divisor_low &&
              io.read(io.owner, ier, word_bytes, value) && value == 1,
          "UART1 lost the divisor aliases");
  require(io.write(io.owner, lcr, word_bytes, 3) &&
              io.write(io.owner, power, word_bytes, startup_power) &&
              io.read(io.owner, power, word_bytes, value) && value == startup_power_readback &&
              io.read(io.owner, buffer, word_bytes, value) && value == 0 &&
              io.read(io.owner, lsr, word_bytes, value) && value == transmitter_empty &&
              io.read(io.owner, fifo, word_bytes, value) && value == 1,
          "UART1 did not expose an idle, non-FIFO port");
  require(io.write(io.owner, fifo, word_bytes, fifo_reset_enable) &&
              !io.write(io.owner, buffer, word_bytes, 0),
          "UART1 accepted an unqualified FIFO transmission");
  const auto denied_transmit = board.fault();
  require(denied_transmit && denied_transmit->cause, "UART1 transmit lost its device fault");
}

void check_uart1_transmit() {
  constexpr std::uint32_t data = 0x01d0c000;
  constexpr std::uint32_t lcr = 0x01d0c00c;
  constexpr std::uint32_t lsr = 0x01d0c014;
  constexpr std::uint32_t dll = 0x01d0c020;
  constexpr std::uint32_t dlh = 0x01d0c024;
  constexpr std::uint32_t power = 0x01d0c030;
  constexpr auto transmitter_enabled = 1U << 14;
  constexpr std::uint32_t divisor_low = 0xc8;
  constexpr std::uint32_t transmitter_empty = 0x60;
  constexpr std::uint32_t holding_empty = 0x20;
  constexpr std::uint64_t byte_cycles = 145'920;
  constexpr std::uint64_t start = 101;
  constexpr auto first = start + byte_cycles;
  constexpr auto second = first + byte_cycles;
  constexpr std::uint8_t first_byte = 0xb0;
  constexpr std::uint8_t second_byte = 0x40;
  constexpr std::uint8_t extra_byte = 0x7f;
  constexpr std::uint8_t held_on_reset = 0xfe;

  struct Capture {
    std::array<lead_a1::Uart::TransmittedByte, 3> bytes{};
    std::size_t count{};
  };

  Capture capture;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  board.bind_uart1_transmit(&capture,
                            [](void *owner, const lead_a1::Uart::TransmittedByte &byte) noexcept {
                              auto &output = *static_cast<Capture *>(owner);
                              if (output.count < output.bytes.size()) {
                                output.bytes[output.count] = byte;
                              }
                              ++output.count;
                            });
  const auto io = board.callbacks();
  const auto status = [&] {
    std::uint32_t value{};
    require(io.read(io.owner, lsr, word_bytes, value), "UART transmit status read failed");
    return value;
  };
  const auto write = [&](std::uint32_t address, std::uint32_t value) {
    require(io.write(io.owner, address, word_bytes, value), "UART transmit write failed");
  };
  require(!io.write(io.owner, data, word_bytes, first_byte),
          "UART transmitted while held in reset");
  write(dll, divisor_low);
  write(dlh, 1);
  write(lcr, 3);
  write(power, transmitter_enabled);
  require(status() == transmitter_empty, "Enabled UART transmitter was not empty");
  write(data, first_byte);
  require(status() == 0, "Writing THR did not clear THRE and TEMT");
  board.arm_boundary(start);
  require(board.next_event_cycle() == first && status() == holding_empty,
          "UART did not start the first shift or release THR");
  write(data, second_byte);
  require(status() == 0 && !io.write(io.owner, data, word_bytes, extra_byte),
          "UART accepted a third byte in non-FIFO mode");
  board.arm_boundary(first - 1);
  require(capture.count == 0 && status() == 0, "UART completed before the first stop bit");
  board.arm_boundary(first);
  require(capture.count == 1 && capture.bytes[0].value == first_byte &&
              capture.bytes[0].completed_at == first && board.next_event_cycle() == second &&
              status() == holding_empty,
          "UART did not publish the first byte and shift the held byte");
  board.arm_boundary(second);
  require(capture.count == 2 && capture.bytes[1].value == second_byte &&
              capture.bytes[1].completed_at == second && !board.next_event_cycle() &&
              status() == transmitter_empty,
          "UART did not publish the second byte and return to idle");

  write(data, extra_byte);
  board.arm_boundary(second);
  write(data, held_on_reset);
  write(power, 0);
  board.arm_boundary(second + byte_cycles);
  require(capture.count == 2 && !board.next_event_cycle() && status() == transmitter_empty,
          "Transmitter reset left an active shift or held byte");
}

struct UartReads {
  std::array<std::uint8_t, 4> bytes{};
  std::size_t count{};

  static void observe(void *owner, std::uint8_t byte) noexcept {
    auto &reads = *static_cast<UartReads *>(owner);
    if (reads.count < reads.bytes.size()) { reads.bytes[reads.count] = byte; }
    ++reads.count;
  }
};

void check_uart_read_commit() {
  UartReads reads;
  lead_a1::Uart uart(2);
  uart.bind_receive_read(&reads, UartReads::observe);
  constexpr lead_a1::MemoryAccess power{.address = 0x30, .size = word_bytes};
  constexpr lead_a1::MemoryAccess data{.address = 0, .size = word_bytes};
  constexpr std::uint32_t receiver_enabled = 1U << 13;
  constexpr std::uint8_t on = 0x90;
  constexpr std::uint8_t off = 0x80;
  uart.write(power, receiver_enabled);
  require(uart.receive(on), "The UART rejected a byte with the receiver enabled");
  uart.begin_instruction();
  require(uart.read(data) == on && reads.count == 0, "UART tracing published an uncommitted read");
  uart.abort_instruction();
  require(reads.count == 0, "UART tracing published an aborted read");
  uart.begin_instruction();
  require(uart.read(data) == on && reads.count == 0, "UART abort lost the unread byte");
  uart.commit_instruction();
  require(reads.count == 1 && reads.bytes.front() == on, "UART commit lost the consumed byte");
  require(uart.read(data) == on && reads.count == 1, "UART tracing repeated an empty RBR read");
  require(uart.receive(off) && uart.read(data) == off && reads.count == 2 && reads.bytes[1] == off,
          "A direct read did not publish the consumed byte");
}

void check_uart1_receive() {
  constexpr std::uint32_t data = 0x01d0c000;
  constexpr std::uint32_t ier = 0x01d0c004;
  constexpr std::uint32_t iir = 0x01d0c008;
  constexpr std::uint32_t lsr = 0x01d0c014;
  constexpr std::uint32_t power = 0x01d0c030;
  constexpr std::uint32_t raw_source = 0xfffee204;
  constexpr std::uint32_t clear = 0xfffee024;
  constexpr std::uint32_t uart1 = 53;
  constexpr std::uint32_t uart1_mask = 1U << (uart1 - 32);
  UartReads reads;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  board.bind_uart1_read(&reads, UartReads::observe);
  const auto io = board.callbacks();
  const auto read = [&](std::uint32_t address) {
    std::uint32_t value{};
    require(io.read(io.owner, address, word_bytes, value), "UART receive read failed");
    return value;
  };
  const auto write = [&](std::uint32_t address, std::uint32_t value) {
    require(io.write(io.owner, address, word_bytes, value), "UART receive write failed");
  };
  constexpr auto receiver_enabled = 1U << 13;
  write(power, receiver_enabled);
  write(ier, 1);
  require(read(ier) == 1 && read(iir) == 1 && (read(raw_source) & uart1_mask) == 0,
          "An idle UART with receiver interrupts enabled pulsed the controller");
  write(ier, 0);
  constexpr std::array<std::uint8_t, 2> bytes{0x90, 0x40};
  constexpr auto start = 100U;
  constexpr auto byte_cycles = 320U;
  constexpr auto first = start + byte_cycles;
  constexpr auto second = first + byte_cycles;
  board.queue_uart1_receive({.start = start, .cycles_per_byte = byte_cycles}, bytes);
  require(board.next_event_cycle() == first, "UART omitted the first stop-bit deadline");
  board.arm_boundary(first - 1);
  require(read(iir) == 1 && (read(raw_source) & uart1_mask) == 0,
          "UART signaled a byte before its stop bit");
  board.arm_boundary(first);
  require(read(iir) == 1 && (read(raw_source) & uart1_mask) == 0,
          "UART pulsed the controller with its receiver interrupt disabled");
  write(ier, 1);
  require(read(iir) == 4 && (read(raw_source) & uart1_mask) != 0,
          "Enabling an already-ready receiver lost the UART1 interrupt");
  require(read(data) == bytes.front() && read(iir) == 1,
          "Reading the UART byte failed to clear the receiver interrupt");
  write(clear, uart1);
  board.arm_boundary(second - 1);
  require((read(raw_source) & uart1_mask) == 0, "UART bytes overlapped on the serial wire");
  board.arm_boundary(second);
  require((read(raw_source) & uart1_mask) != 0 && read(data) == bytes.back(),
          "The second UART byte did not pulse the controller at its stop bit");

  constexpr auto ready_with_overrun = 0x63U;
  constexpr auto ready_after_status_read = 0x61U;
  write(clear, uart1);
  board.queue_uart1_receive({.start = second, .cycles_per_byte = byte_cycles}, bytes);
  board.arm_boundary(second + (2 * byte_cycles));
  const auto status_before_read = read(lsr);
  require(status_before_read == ready_with_overrun && read(lsr) == ready_after_status_read &&
              read(data) == bytes.back(),
          "UART overrun did not replace the unread byte and clear on status read");
  require(reads.count == 3 && reads.bytes[0] == bytes.front() && reads.bytes[1] == bytes.back() &&
              reads.bytes[2] == bytes.back(),
          "Board UART tracing did not follow the committed RBR reads");
}

void check_mcasp_clock_gpio() {
  constexpr lead_a1::MemoryAccess pin_function{.address = 0x10, .size = word_bytes};
  constexpr lead_a1::MemoryAccess pin_direction{.address = 0x14, .size = word_bytes};
  constexpr lead_a1::MemoryAccess pin_input{.address = 0x1c, .size = word_bytes};
  constexpr std::uint32_t aclkx_pin = 1U << 26;
  constexpr std::uint32_t reserved_pin = 1U << 24;
  lead_a1::Mcasp port;
  port.begin_instruction();
  port.write(pin_function, aclkx_pin | reserved_pin);
  require(port.read(pin_function) == aclkx_pin, "McASP PFUNC did not mask its reserved field");
  port.abort_instruction();
  require(port.read(pin_function) == 0, "Aborted PFUNC write changed the physical pin function");
  port.write(pin_function, aclkx_pin);
  try {
    static_cast<void>(port.read(pin_input));
    require(false, "McASP accepted a sample with no ACLKX input");
  } catch (const std::runtime_error &error) {
    require(std::string_view(error.what()) ==
                "McASP pin sample requires the supplied ACLKX GPIO input",
            "McASP lost the reason for refusing the missing clock sample");
  }
  port.publish_aclkx_level(false);
  require(port.read(pin_input) == 0, "McASP did not expose the low ACLKX sample");
  port.publish_aclkx_level(true);
  require(port.read(pin_input) == aclkx_pin && port.read(pin_direction) == 0,
          "McASP did not expose the high ACLKX GPIO input");
}

void check_mcasp_handoff() {
  constexpr std::uint32_t global_control = 0x01d04044;
  constexpr std::uint32_t write_fifo = 0x01d05010;
  constexpr std::uint32_t write_fifo_status = 0x01d05014;
  constexpr std::uint32_t read_fifo = 0x01d05018;
  constexpr std::uint32_t read_fifo_status = 0x01d0501c;
  constexpr std::uint32_t unsupported_fifo_register = 0x01d05020;
  constexpr std::uint32_t data_port = 0x01d06000;
  constexpr std::uint32_t fifo_reset = 0x1004;
  constexpr std::uint32_t fifo_configuration = 0x2001;
  constexpr std::uint32_t reserved_bits = 0xa0000000;
  constexpr std::uint32_t fifo_enable = 0x10000;
  constexpr std::uint32_t priming_words = 32;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value{};
  require(io.read(io.owner, global_control, word_bytes, value) && value == 0 &&
              io.read(io.owner, write_fifo, word_bytes, value) && value == fifo_reset &&
              io.read(io.owner, read_fifo, word_bytes, value) && value == fifo_reset &&
              io.read(io.owner, read_fifo_status, word_bytes, value) && value == 0,
          "McASP1 configuration registers lost their reset values");
  require(io.write(io.owner, write_fifo, word_bytes, reserved_bits | fifo_configuration) &&
              io.read(io.owner, write_fifo, word_bytes, value) && value == fifo_configuration &&
              io.read(io.owner, read_fifo, word_bytes, value) && value == fifo_reset,
          "McASP1 lost its transmit settings or changed the receive settings");
  require(io.write(io.owner, write_fifo, word_bytes, fifo_enable | fifo_configuration) &&
              io.read(io.owner, write_fifo_status, word_bytes, value) && value == 0,
          "McASP1 did not expose the enabled transmit FIFO");
  for (std::uint32_t level = 1; level <= priming_words; ++level) {
    require(io.write(io.owner, data_port, word_bytes, 0) &&
                io.read(io.owner, write_fifo_status, word_bytes, value) && value == level,
            "McASP1 did not retain a priming write");
  }
  const auto completed = board.completed();
  require(!io.write(io.owner, global_control, word_bytes, 1) &&
              !io.write(io.owner, write_fifo, word_bytes, fifo_enable | fifo_reset) &&
              !io.read(io.owner, read_fifo, 2, value) &&
              !io.read(io.owner, unsupported_fifo_register, word_bytes, value),
          "McASP1 accepted an unsupported access");
  const auto fault = board.fault();
  require(fault && fault->operation == "read" &&
              fault->access.address == unsupported_fifo_register &&
              fault->access.size == word_bytes && fault->cause && board.completed() == completed,
          "McASP1 fault lost the failing access");
  require(io.read(io.owner, global_control, word_bytes, value) && value == 0 &&
              io.read(io.owner, write_fifo, word_bytes, value) &&
              value == (fifo_enable | fifo_configuration) &&
              io.read(io.owner, write_fifo_status, word_bytes, value) && value == priming_words,
          "McASP1 fault changed the committed configuration");
}

void check_mcasp_transaction() {
  constexpr lead_a1::MemoryAccess receive_fifo{.address = 0x1018, .size = word_bytes};
  constexpr std::uint32_t fifo_reset = 0x1004;
  constexpr std::uint32_t fifo_configuration = 0x0502;
  lead_a1::Mcasp device;
  const lead_a1::McaspPinReference pins{};
  const lead_a1::McaspSerialLines reset_lines{};
  const auto reset_output = pins.stable_serial_output(device, reset_lines);
  require(reset_output && !reset_output->data, "Held reset pins should leave the output undriven");
  device.begin_instruction();
  device.write(receive_fifo, fifo_configuration);
  require(!pins.stable_serial_output(device, reset_lines),
          "McASP certified a staged CPU transaction");
  require(device.read(receive_fifo) == fifo_configuration, "McASP lost the staged settings");
  device.abort_instruction();
  require(device.read(receive_fifo) == fifo_reset, "Aborted McASP settings survived");
  device.begin_instruction();
  device.write(receive_fifo, fifo_configuration);
  device.commit_instruction();
  require(device.read(receive_fifo) == fifo_configuration, "Committed McASP settings were lost");
}

void check_mcasp_priming_and_format() {
  constexpr lead_a1::MemoryAccess write_fifo{.address = 0x1010, .size = word_bytes};
  constexpr lead_a1::MemoryAccess write_level{.address = 0x1014, .size = word_bytes};
  constexpr lead_a1::MemoryAccess data_port{.address = 0x2000, .size = word_bytes};
  constexpr lead_a1::MemoryAccess rx_bit_clock{.address = 0x70, .size = word_bytes};
  constexpr lead_a1::MemoryAccess tx_bit_clock{.address = 0xb0, .size = word_bytes};
  constexpr lead_a1::MemoryAccess serializer{.address = 0x18c, .size = word_bytes};
  constexpr std::uint32_t fifo_configuration = 0x2001;
  constexpr std::uint32_t enabled = 0x10000;
  constexpr std::uint32_t capacity = 64;
  constexpr std::uint32_t receive_clock_reset = 0x20;
  constexpr std::uint32_t transmit_clock_reset = 0x60;
  constexpr std::uint32_t clock_polarity = 0x80;
  constexpr std::uint32_t all_bits = 0xffffffff;
  constexpr std::uint32_t transmit_mode = 9;
  lead_a1::Mcasp device;
  device.write(write_fifo, fifo_configuration);
  device.write(write_fifo, fifo_configuration | enabled);
  device.begin_instruction();
  device.write(data_port, all_bits);
  require(device.read(write_level) == 1, "McASP lost a staged FIFO write");
  device.abort_instruction();
  require(device.read(write_level) == 0, "Aborted FIFO write survived");
  for (std::uint32_t value = 0; value <= capacity; ++value) { device.write(data_port, value); }
  require(device.read(write_level) == capacity, "McASP FIFO accepted more words than its capacity");
  device.write(write_fifo, fifo_configuration);
  require(device.read(write_level) == 0, "Disabling McASP FIFO did not flush the FIFO");

  require(device.read(rx_bit_clock) == receive_clock_reset &&
              device.read(tx_bit_clock) == transmit_clock_reset,
          "McASP bit clock registers lost their distinct reset configurations");
  device.begin_instruction();
  device.write(rx_bit_clock, all_bits);
  device.write(tx_bit_clock, clock_polarity);
  device.write(serializer, transmit_mode);
  constexpr std::uint32_t receive_clock_mask = 0xbf;
  require(device.read(rx_bit_clock) == receive_clock_mask &&
              device.read(tx_bit_clock) == clock_polarity &&
              device.read(serializer) == transmit_mode,
          "McASP changed valid clock and serializer bits or retained reserved bits");
  device.abort_instruction();
  require(device.read(rx_bit_clock) == receive_clock_reset &&
              device.read(tx_bit_clock) == transmit_clock_reset && device.read(serializer) == 0,
          "Aborted clock and serializer settings survived");
}

void check_mcasp_serializer_release() {
  constexpr lead_a1::MemoryAccess global{.address = 0x44, .size = word_bytes};
  constexpr lead_a1::MemoryAccess receive{.address = 0x60, .size = word_bytes};
  constexpr lead_a1::MemoryAccess transmit{.address = 0xa0, .size = word_bytes};
  constexpr lead_a1::MemoryAccess transmit_clock{.address = 0xb0, .size = word_bytes};
  constexpr lead_a1::MemoryAccess receive_status{.address = 0x80, .size = word_bytes};
  constexpr lead_a1::MemoryAccess transmit_status{.address = 0xc0, .size = word_bytes};
  constexpr lead_a1::MemoryAccess rx_serializer{.address = 0x1a8, .size = word_bytes};
  constexpr lead_a1::MemoryAccess tx_serializer{.address = 0x1ac, .size = word_bytes};
  constexpr lead_a1::MemoryAccess write_fifo{.address = 0x1010, .size = word_bytes};
  constexpr lead_a1::MemoryAccess write_level{.address = 0x1014, .size = word_bytes};
  constexpr lead_a1::MemoryAccess read_fifo{.address = 0x1018, .size = word_bytes};
  constexpr lead_a1::MemoryAccess data_port{.address = 0x2000, .size = word_bytes};
  constexpr std::uint32_t serializer_receive = 2;
  constexpr std::uint32_t serializer_transmit_idle_low = 9;
  constexpr std::uint32_t fifo_configuration = 0x2001;
  constexpr std::uint32_t fifo_enabled = 0x12001;
  constexpr std::uint32_t release_receive = 0x7;
  constexpr std::uint32_t release_transmit = 0x700;
  constexpr std::uint32_t status_bits = 0xffff;
  constexpr std::uint32_t data_ready = 0x20;
  constexpr std::uint32_t buffer_ready = 0x10;
  lead_a1::Mcasp device;
  device.write(transmit_clock, 0);
  device.write(rx_serializer, serializer_receive);
  device.write(tx_serializer, serializer_transmit_idle_low);
  device.write(write_fifo, fifo_configuration);
  device.write(write_fifo, fifo_enabled);
  device.write(read_fifo, fifo_configuration);
  device.write(read_fifo, fifo_enabled);
  device.write(data_port, 1);
  device.write(data_port, 2);
  device.write(receive_status, status_bits);
  device.write(transmit_status, status_bits);
  lead_a1::McaspPinReference pins;
  lead_a1::McaspPinReference::sample_aclkx(device, false);
  device.write(receive, release_receive);
  device.write(transmit, release_transmit);
  const lead_a1::McaspSerialLines held_low{.clock = false, .frame = {}, .receive = {}};
  require(!pins.stable_serial_output(device, held_low),
          "McASP skipped the control synchronization");
  require(device.read(receive) == release_receive && device.read(transmit) == release_transmit &&
              device.read(global) == 0,
          "McASP alias readback must precede the synchronized release");
  for (const auto level : {true, false, true, true, false}) {
    lead_a1::McaspPinReference::sample_aclkx(device, level);
  }
  require(device.read(global) == (release_receive | release_transmit) &&
              device.read(transmit_status) == data_ready && device.read(receive_status) == 0 &&
              device.read(tx_serializer) == (serializer_transmit_idle_low | buffer_ready) &&
              device.read(write_level) == 2,
          "Serializer release must report the initially empty transmit buffer");
  device.begin_instruction();
  device.write(transmit_status, data_ready);
  require(device.read(transmit_status) == 0 &&
              device.read(tx_serializer) == (serializer_transmit_idle_low | buffer_ready),
          "Clearing status must preserve the serializer buffer state");
  device.abort_instruction();
  require(device.read(transmit_status) == data_ready, "Aborted status clear survived");
  require(!pins.stable_serial_output(device, held_low), "McASP skipped a transmit FIFO refill");
  static_cast<void>(pins.observe(device, held_low));
  lead_a1::McaspPinReference::sample_aclkx(device, true);
  require(device.read(transmit_status) == 0 &&
              device.read(tx_serializer) == serializer_transmit_idle_low &&
              device.read(write_level) == 1,
          "FIFO priming must service just one word before state-machine release");
}

void check_spi_handoff() {
  constexpr std::uint32_t spi_psc_status = 0x01c10810;
  constexpr std::uint32_t enabled_status = 0x1f03;
  constexpr std::uint32_t pin_function = 0x14;
  constexpr std::uint32_t serial_pads = 0xe01;
  constexpr std::uint32_t format0 = 0x50;
  constexpr std::uint32_t flash_format = 0x14010408;
  constexpr std::uint32_t delay = 0x48;
  constexpr std::uint32_t flash_delay = 0x01010000;
  constexpr std::uint32_t gcr1 = 4;
  constexpr std::uint32_t enabled_master = 0x01000003;
  constexpr std::uint32_t data0 = 0x38;
  constexpr std::uint32_t data1 = 0x3c;
  constexpr std::uint32_t buffer = 0x40;
  constexpr std::uint32_t rx_empty = 0x80000000;
  constexpr std::uint32_t id_command = 0x1000009f;
  constexpr std::uint32_t byte_mask = 0xff;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  const auto write = [&](std::uint32_t offset, std::uint32_t value) {
    require(io.write(io.owner, spi_control + offset, word_bytes, value), "SPI0 write rejected");
  };
  const auto read = [&](std::uint32_t address) {
    std::uint32_t value = 0;
    require(io.read(io.owner, address, word_bytes, value), "SPI0 test read rejected");
    return value;
  };
  require(read(spi_psc_status) == enabled_status, "SPI0 handoff PSC state changed");
  write(0, 1);
  write(pin_function, serial_pads);
  write(format0, flash_format);
  write(delay, flash_delay);
  write(gcr1, enabled_master);

  struct Exchange {
    std::uint32_t reg;
    std::uint32_t transmit;
    std::uint32_t receive;
  };

  constexpr std::array exchanges{Exchange{.reg = data1, .transmit = id_command, .receive = 0xff},
                                 Exchange{.reg = data0, .transmit = 0x7f, .receive = 0x20},
                                 Exchange{.reg = data0, .transmit = 0x76, .receive = 0xba},
                                 Exchange{.reg = data1, .transmit = 0xc0, .receive = 0x16}};
  constexpr std::uint64_t first_edge_delay = 11;
  constexpr std::uint64_t before_last_sample = 80;
  constexpr std::uint64_t end_of_command = 100;
  std::uint64_t retired = 1;
  for (const auto &exchange : exchanges) {
    write(exchange.reg, exchange.transmit);
    board.arm_boundary(retired);
    if (exchange.transmit == id_command) {
      require(board.next_event_cycle() == retired + first_edge_delay, "Wrong SPI0 first edge");
      board.arm_boundary(retired + before_last_sample);
      require((read(spi_control + buffer) & rx_empty) != 0, "Early SPI0 command completion");
    }
    board.arm_boundary(retired + end_of_command);
    require(!board.fault() && !board.next_event_cycle(), "SPI0 exchange did not drain");
    const auto response = read(spi_control + buffer);
    require((response & rx_empty) == 0 && (response & byte_mask) == exchange.receive,
            "SPI0 NOR readback mismatch");
    retired += end_of_command + 1;
  }
  write(data1, id_command);
  board.arm_boundary(retired);
  require(board.next_event_cycle() == retired + first_edge_delay, "SPI0 did not rearm");
  board.arm_boundary(retired + first_edge_delay);
  write(0, 0);
  board.arm_boundary(retired + first_edge_delay + 1);
  require(!board.next_event_cycle() && !board.fault(), "SPI0 reset left a stale edge");
}

void check_psc_transition() {
  constexpr std::uint32_t psc_command = 0x01c10120;
  constexpr std::uint32_t psc_status = 0x01c10128;
  constexpr std::uint32_t pru_control = 0x01c10a34;
  constexpr std::uint32_t pru_status = 0x01c10834;
  constexpr std::uint32_t pru_global_enable = 0x01c34010;
  constexpr std::uint32_t pru0_control = 0x01c37000;
  constexpr std::uint32_t pru1_control = 0x01c37800;
  constexpr std::uint32_t pru1_status = 0x01c37804;
  constexpr std::uint32_t released = 1;
  constexpr std::uint32_t reserved_control_bit = 1U << 4;
  constexpr std::uint32_t counter_enable = 8;
  constexpr std::uint32_t enabled_status = 0x1f03;
  constexpr std::uint64_t command_retirement = 100;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(!io.read(io.owner, pru_global_enable, word_bytes, value), "PRUSS was not reset gated");
  require(!io.write(io.owner, pru1_control, word_bytes, 0),
          "PRU software reset bypassed PSC gating");
  require(io.read(io.owner, psc_status, word_bytes, value) && value == 0, "PSC reset busy");
  require(io.write(io.owner, pru_control, word_bytes, 3) &&
              io.write(io.owner, psc_command, word_bytes, 1),
          "PSC transition command rejected");
  board.arm_boundary(command_retirement);
  require(board.next_event_cycle() == command_retirement + 1, "Wrong PSC completion deadline");
  require(io.read(io.owner, psc_status, word_bytes, value) && value == 1, "PSC busy state lost");
  require(!io.read(io.owner, pru_global_enable, word_bytes, value), "PRUSS enabled too early");
  board.arm_boundary(command_retirement + 1);
  require(!board.next_event_cycle(), "PSC completion remained queued");
  require(io.read(io.owner, psc_status, word_bytes, value) && value == 0, "PSC remained busy");
  require(io.read(io.owner, pru_status, word_bytes, value) && value == enabled_status,
          "PSC did not apply the requested module state");
  require(io.read(io.owner, pru_global_enable, word_bytes, value) && value == 0,
          "PRUSS did not expose its reset value after enable");
  require(io.read(io.owner, pru1_control, word_bytes, value) && value == released &&
              io.read(io.owner, pru1_status, word_bytes, value) && value == 0 &&
              io.write(io.owner, pru0_control, word_bytes, released | counter_enable),
          "PRU reset state or counter control missing");
  require(io.write(io.owner, pru1_control, word_bytes, 0), "PRU1 soft reset rejected");
  board.arm_boundary(command_retirement + 2);
  require(board.next_event_cycle() == command_retirement + 3 &&
              io.read(io.owner, pru1_control, word_bytes, value) && value == 0,
          "PRU1 soft reset cleared before a clock edge");
  board.arm_boundary(command_retirement + 3);
  require(!board.next_event_cycle() && io.read(io.owner, pru1_control, word_bytes, value) &&
              value == released && io.read(io.owner, pru0_control, word_bytes, value) &&
              value == (released | counter_enable),
          "PRU1 reset did not self-clear or changed PRU0");
  require(!io.write(io.owner, pru1_status, word_bytes, 1) &&
              !io.write(io.owner, pru1_control, word_bytes, reserved_control_bit) &&
              io.read(io.owner, pru1_control, word_bytes, value) && value == released,
          "Rejected PRU control or status write changed control state");
}

void check_pru_memory() {
  constexpr std::uint32_t psc_command = 0x01c10120;
  constexpr std::uint32_t psc_pru_control = 0x01c10a34;
  constexpr std::uint32_t pru1_control = 0x01c37800;
  constexpr std::uint32_t pru0_data = 0x01c30000;
  constexpr std::uint32_t pru1_data = 0x01c32000;
  constexpr std::uint32_t pru0_instructions = 0x01c38000;
  constexpr std::uint32_t pru1_instructions = 0x01c3c000;
  constexpr std::uint32_t data_bytes = 0x200;
  constexpr std::uint32_t instruction_bytes = 0x1000;
  constexpr std::uint32_t instruction_word = 0x12345678;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(!io.write(io.owner, pru1_data, word_bytes, 0) &&
              !io.write(io.owner, pru1_instructions, word_bytes, instruction_word),
          "ARM reached PRU RAM while PSC held it in reset");
  require(io.write(io.owner, psc_pru_control, word_bytes, 3) &&
              io.write(io.owner, psc_command, word_bytes, 1),
          "PSC did not accept the PRU RAM fixture's enable request");
  board.arm_boundary(1);
  board.arm_boundary(2);
  require(!io.read(io.owner, pru1_data, word_bytes, value) &&
              !io.read(io.owner, pru1_instructions, word_bytes, value),
          "Unwritten PRU RAM became known when the clock started");
  require(io.write(io.owner, pru1_data, word_bytes, 0) &&
              io.write(io.owner, pru1_data + word_bytes, word_bytes, 0) &&
              io.write(io.owner, pru1_instructions, word_bytes, instruction_word) &&
              io.read(io.owner, pru1_data, word_bytes, value) && value == 0 &&
              io.read(io.owner, pru1_data + word_bytes, word_bytes, value) && value == 0,
          "PRU1 lost the original client initialization writes");

  constexpr std::uint32_t third_byte = pru1_data + 2;
  constexpr std::uint32_t last_byte = pru1_data + data_bytes - 1;
  constexpr std::uint8_t lane_value = 0xa5;
  constexpr std::uint8_t last_value = 0x5a;
  constexpr std::uint32_t expected_word = 0x00a50000;
  require(io.write(io.owner, third_byte, 1, lane_value) &&
              io.read(io.owner, third_byte, 1, value) && value == lane_value &&
              io.read(io.owner, pru1_data, word_bytes, value) && value == expected_word &&
              io.write(io.owner, last_byte, 1, last_value) &&
              io.read(io.owner, last_byte, 1, value) && value == last_value &&
              !io.read(io.owner, pru1_data + data_bytes - word_bytes, word_bytes, value),
          "ARM byte access lost the addressed lane or initialized neighboring PRU bytes");
  require(!io.read(io.owner, pru0_data, word_bytes, value) &&
              !io.read(io.owner, pru0_instructions, word_bytes, value) &&
              !io.write(io.owner, pru1_data + data_bytes, word_bytes, 0) &&
              !io.write(io.owner, pru1_instructions + instruction_bytes, word_bytes, 0) &&
              !io.write(io.owner, pru1_instructions, 1, 0),
          "PRU RAM apertures overlap or accepted an unsupported access size");
  require(io.write(io.owner, pru1_control, word_bytes, 0), "PRU1 software reset rejected");
  board.arm_boundary(3);
  board.arm_boundary(4);
  require(io.read(io.owner, pru1_instructions, word_bytes, value) && value == instruction_word &&
              io.read(io.owner, pru1_data + word_bytes, word_bytes, value) && value == 0,
          "PRU1 software reset discarded uploaded RAM");
}

void check_pru_clocked_host_event() {
  constexpr std::uint32_t psc_command = 0x01c10120;
  constexpr std::uint32_t psc_pru_control = 0x01c10a34;
  constexpr std::uint32_t pru1_control = 0x01c37800;
  constexpr std::uint32_t pru1_status = 0x01c37804;
  constexpr std::uint32_t pru1_iram = 0x01c3c000;
  constexpr std::uint32_t pru0_status = 0x01c37004;
  constexpr std::uint32_t global_enable = 0x01c34010;
  constexpr std::uint32_t set_event = 0x01c34020;
  constexpr std::uint32_t enable_event = 0x01c34028;
  constexpr std::uint32_t enable_host = 0x01c34034;
  constexpr std::uint32_t channel_event7 = 0x01c34407;
  constexpr std::uint32_t host_channel1 = 0x01c34801;
  constexpr std::uint32_t hipir1 = 0x01c34904;
  constexpr std::uint32_t ddr_base = 0xc0000000;
  constexpr std::uint32_t shared_base = 0x80000000;
  constexpr std::uint32_t no_pending = 0x80000000;
  constexpr std::uint32_t running = 0x8003;
  constexpr std::array code{
      0xd11fff02U, // QBBS 2, r31, 31
      0x21000000U, // JMP 0
      0x240007e0U, // LDI r0, 7
      0x81242080U, // SBCO &r0, c0, 0x24, 4
      0x24c000c1U, // LDI r1.w2, 0xc000
      0xf1002182U, // LBBO &r2, r1, 0, 4
      0x248000c1U, // LDI r1.w2, 0x8000
      0xe1002182U, // SBBO &r2, r1, 0, 4
      0x2a000000U, // HALT
  };
  constexpr std::array pattern{std::byte{0x78}, std::byte{0x56}, std::byte{0x34}, std::byte{0x12}};
  auto ddr = pattern;
  std::array<std::byte, pattern.size()> shared{};
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  board.bind_pru_system_ram(
      {{{.base = ddr_base, .bytes = ddr}, {.base = shared_base, .bytes = shared}}});
  const auto io = board.callbacks();
  const auto read = [&io](std::uint32_t address) {
    std::uint32_t value{};
    require(io.read(io.owner, address, word_bytes, value), "Missing PRU register read");
    return value;
  };
  require(io.write(io.owner, psc_pru_control, word_bytes, 3) &&
              io.write(io.owner, psc_command, word_bytes, 1),
          "PSC did not accept PRU fixture enable");
  board.arm_boundary(0);
  board.arm_boundary(1);
  for (unsigned int i = 0; i < code.size(); ++i) {
    require(io.write(io.owner, pru1_iram + (i * word_bytes), word_bytes, code[i]),
            "ARM could not upload PRU1 fixture");
  }
  require(io.write(io.owner, global_enable, word_bytes, 1) &&
              io.write(io.owner, channel_event7, 1, 1) && io.write(io.owner, host_channel1, 1, 1) &&
              io.write(io.owner, enable_event, word_bytes, 7) &&
              io.write(io.owner, enable_host, word_bytes, 1) &&
              io.write(io.owner, pru1_control, word_bytes, 3),
          "PRU clock fixture configuration failed");
  board.arm_boundary(2);
  require(read(pru1_control) == 3 && read(pru1_status) == 0 && board.next_event_cycle() == 3,
          "PRU ran before its first scheduled clock");
  board.arm_boundary(3);
  require(read(pru1_control) == running && read(pru1_status) == 1 &&
              !io.write(io.owner, pru1_iram, word_bytes, 0),
          "PRU1 did not sample its low host line or lock instruction RAM");
  const auto running_pcs = board.pru_running_pcs();
  require(!running_pcs.front() && running_pcs.back() == 1, "PRU1 running PC was not reported");
  board.arm_boundary(4);
  require(read(pru1_status) == 0, "PRU1 did not return to its wait instruction");
  constexpr std::uint64_t wake_after = 1'000'261;
  const auto active_dispatches = board.periodic_dispatches().pru;
  board.arm_boundary(wake_after);
  require(read(pru1_status) == 1 && !board.next_event_cycle() &&
              board.periodic_dispatches().pru == active_dispatches &&
              io.write(io.owner, set_event, word_bytes, 7),
          "PRU1 changed its wait phase or refused event publication");
  require(board.next_event_cycle() == wake_after + 4, "PRU1 wake missed the first bus publication");
  board.arm_boundary(wake_after + 1);
  require(read(pru1_status) == 0 && read(hipir1) == 7,
          "The event reached the PRU before its next input test");
  board.arm_boundary(wake_after + 2);
  require(read(pru1_status) == 2 && read(hipir1) == 7, "PRU1 did not take the pending host event");
  board.arm_boundary(wake_after + 4);
  require(read(hipir1) == no_pending && shared == decltype(shared){},
          "PRU1 did not acknowledge before processing the sample");
  board.arm_boundary(wake_after + 8);
  require(shared == pattern && ddr == pattern && read(pru1_status) == 8,
          "PRU1 did not copy DDR output into ARM shared SRAM");
  board.arm_boundary(wake_after + 9);
  require(read(pru1_control) == 1 && read(pru0_status) == 0 && !board.next_event_cycle() &&
              !board.fault() && !board.pru_running_pcs().back(),
          "PRU1 HALT or independent PRU0 state differs");
  require(read(pru1_iram) == code.front(), "ARM access did not resume after HALT");
}

void check_pru_instruction_ram_end() {
  constexpr std::uint32_t psc_command = 0x01c10120;
  constexpr std::uint32_t psc_pru_control = 0x01c10a34;
  constexpr std::uint32_t pru1_control = 0x01c37800;
  constexpr std::uint32_t pru1_iram = 0x01c3c000;
  constexpr std::uint32_t instruction_bytes = 0x1000;
  constexpr auto first_outside = instruction_bytes / word_bytes;
  constexpr auto last_pc = first_outside - 1;
  constexpr auto last_word = pru1_iram + (last_pc * word_bytes);
  constexpr auto jump_last = 0x21000000U | (last_pc << 8);
  constexpr auto ldi_r2 = 0x24002ae2U;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();

  require(io.write(io.owner, psc_pru_control, word_bytes, 3) &&
              io.write(io.owner, psc_command, word_bytes, 1),
          "PSC did not accept the instruction boundary fixture");
  board.arm_boundary(1);
  board.arm_boundary(2);
  require(io.write(io.owner, pru1_iram, word_bytes, jump_last) &&
              io.write(io.owner, last_word, word_bytes, ldi_r2) &&
              io.write(io.owner, pru1_control, word_bytes, 3),
          "ARM could not configure the PRU instruction boundary fixture");
  board.arm_boundary(2);
  board.arm_boundary(3);
  require(!board.fault() && board.pru_running_pcs().back() == last_pc,
          "PRU did not reach the last complete instruction");
  board.arm_boundary(4);
  require(!board.fault() && board.pru_running_pcs().back() == first_outside,
          "PRU stopped before retiring the last complete instruction");
  board.arm_boundary(5);
  const auto &fault = board.fault();
  if (!fault) { throw std::runtime_error("PRU1 ran outside instruction RAM"); }
  require(fault->operation == "PRU publication" && fault->access.address == pru1_iram &&
              fault->cause != nullptr,
          "The first out-of-range fetch was not attributed to PRU1");
  try {
    std::rethrow_exception(fault->cause);
  } catch (const std::runtime_error &error) {
    const std::string_view message(error.what());
    require(message.contains("PRU word PC 0x400") &&
                message.contains("fetch address=0x1000 pc=0x400 width=4"),
            "The first out-of-range word lost its issuing PC or byte address");
  }
}

void check_separate_timer_registers() {
  constexpr std::uint32_t timer0_period34 = 0x01c2001c;
  constexpr std::uint32_t timer1_period34 = 0x01c2101c;
  constexpr std::uint32_t timer0_period = 1000;
  constexpr std::uint32_t timer1_period = 24'000'000;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(io.write(io.owner, timer0_period34, word_bytes, timer0_period) &&
              io.write(io.owner, timer1_period34, word_bytes, timer1_period),
          "Timer period programming failed");
  require(io.read(io.owner, timer0_period34, word_bytes, value) && value == timer0_period &&
              io.read(io.owner, timer1_period34, word_bytes, value) && value == timer1_period,
          "The two timer instances share register state");
}

void check_clocked_contact_scan() {
  constexpr std::uint32_t psc_command = 0x01c10120;
  constexpr std::uint32_t psc_pru_control = 0x01c10a34;
  constexpr std::uint32_t pru0_control = 0x01c37000;
  constexpr std::uint32_t pru0_iram = 0x01c38000;
  constexpr std::uint32_t sample_slot = 0x01c30010;
  constexpr std::uint32_t global_enable = 0x01c34010;
  constexpr std::uint32_t enable_event = 0x01c34028;
  constexpr std::uint32_t enable_host = 0x01c34034;
  constexpr std::uint32_t priority = 0x01c34900;
  constexpr std::uint32_t timer_period = 0x01c20018;
  constexpr std::uint32_t timer_control = 0x01c20020;
  constexpr std::uint32_t timer_global = 0x01c20024;
  constexpr std::uint32_t contact_port = 0x62004000;
  constexpr std::uint32_t no_pending = 0x80000000;
  constexpr std::uint32_t continuous12 = 0x80;
  constexpr std::uint64_t first_match = 38;
  constexpr unsigned int halfword_bytes = 2;
  constexpr std::uint16_t sample0 = 0x75d2;
  constexpr std::uint16_t sample1 = 0x3c96;
  constexpr std::array code{
      0xd11eff02U, // QBBS 2, r31, 30
      0x21000000U, // JMP 0
      0x240003e0U, // LDI r0, 3
      0x81242080U, // SBCO &r0, c0, 0x24, 4
      0x246200c1U, // LDI r1.w2, 0x6200
      0x24400081U, // LDI r1.w0, 0x4000
      0x240000e3U, // LDI r3, 0
      0xf1000183U, // LBBO &r3.b0, r1, 0, 2
      0x81102383U, // SBCO &r3.b0, c3, 16, 4
      0x24008002U, // LDI r2.b0, 0x80
      0xe1000102U, // SBBO &r2.b0, r1, 0, 1
      0x2a000000U, // HALT
  };
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  const auto wr = [&](std::uint32_t addr, std::uint32_t value) {
    require(io.write(io.owner, addr, word_bytes, value), "Contact fixture write failed");
  };
  std::uint32_t result{};
  require(io.write(io.owner, contact_port, 1, 0) &&
              !io.read(io.owner, contact_port, halfword_bytes, result),
          "Unsupplied contact sample became known");
  board.sample_contact(0, sample0);
  board.sample_contact(0x80, sample1);
  require(!io.write(io.owner, contact_port, 1, 3) &&
              io.read(io.owner, contact_port, halfword_bytes, result) && result == sample0,
          "Invalid selector changed the ARM contact sample");

  wr(psc_pru_control, 3);
  wr(psc_command, 1);
  board.arm_boundary(0);
  board.arm_boundary(1);
  for (unsigned int index = 0; index < code.size(); ++index) {
    wr(pru0_iram + (index * word_bytes), code[index]);
  }
  wr(global_enable, 1);
  wr(enable_event, 3);
  wr(enable_host, 0);
  wr(timer_global, 5);
  wr(timer_period, 2);
  wr(timer_control, continuous12);
  wr(pru0_control, 3);
  board.arm_boundary(2);
  board.arm_boundary(first_match - 1);
  require(io.read(io.owner, priority, word_bytes, result) && result == no_pending &&
              board.pru_running_pcs().front() == 1 && board.next_event_cycle() == first_match,
          "Contact PRU did not preserve its wait phase before the Timer0 compare");
  board.arm_boundary(first_match);
  require(io.read(io.owner, priority, word_bytes, result) && result == 3 &&
              board.pru_running_pcs().front() == 0,
          "The Timer0 compare did not wake the PRU at the tied instruction clock");
  board.arm_boundary(first_match + 12);
  require(!board.pru_running_pcs().front() && io.read(io.owner, priority, word_bytes, result) &&
              result == no_pending && io.read(io.owner, sample_slot, word_bytes, result) &&
              result == sample0 && io.read(io.owner, contact_port, halfword_bytes, result) &&
              result == sample1,
          "PRU0 did not acknowledge the timer, copy the sample and select the next phase");
}

void check_timer_edges() {
  constexpr std::uint32_t timer0_counter34 = 0x01c20014;
  constexpr std::uint32_t timer0_period34 = 0x01c2001c;
  constexpr std::uint32_t timer0_control = 0x01c20020;
  constexpr std::uint32_t timer0_global = 0x01c20024;
  constexpr std::uint32_t timer34_continuous = 1U << 23;
  constexpr std::uint32_t aintc_pending = 0xfffee200;
  constexpr std::uint32_t timer0_interrupt34 = 1U << 22;
  constexpr std::uint64_t first_edge = 19;
  constexpr std::uint64_t second_edge = 38;
  constexpr std::uint64_t next_compare = 95;
  constexpr std::uint64_t rewritten_compare = 114;
  constexpr std::uint32_t unsupported_global_bits = 0xffff;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(io.write(io.owner, timer0_global, word_bytes, 6) &&
              io.write(io.owner, timer0_period34, word_bytes, 2) &&
              io.write(io.owner, timer0_control, word_bytes, timer34_continuous),
          "Timer channel did not start");
  board.arm_boundary(2);
  require(board.next_event_cycle() == second_edge, "The calendar must start at the first compare");
  board.arm_boundary(first_edge - 1);
  require(io.read(io.owner, timer0_counter34, word_bytes, value) && value == 0,
          "Timer advanced before its first edge");
  board.arm_boundary(first_edge);
  require(io.read(io.owner, timer0_counter34, word_bytes, value) && value == 1 &&
              io.read(io.owner, aintc_pending, word_bytes, value) && value == 0,
          "Timer matched before reaching its period");
  board.arm_boundary(second_edge);
  require(io.read(io.owner, timer0_counter34, word_bytes, value) && value == 2 &&
              io.read(io.owner, aintc_pending, word_bytes, value) && value == timer0_interrupt34 &&
              board.next_event_cycle() == next_compare && board.periodic_dispatches().auxclk == 0,
          "Timer compare did not deliver the IRQ and rearm at the next match");
  require(!io.write(io.owner, timer0_global, word_bytes, unsupported_global_bits) &&
              board.next_event_cycle() == next_compare,
          "An unsupported timer change moved the compare deadline");
  require(io.write(io.owner, timer0_counter34, word_bytes, 0) &&
              io.write(io.owner, timer0_period34, word_bytes, 0) && !board.next_event_cycle(),
          "A zero-period timer left periodic work in the calendar");
  board.arm_boundary(second_edge + first_edge);
  require(io.read(io.owner, timer0_counter34, word_bytes, value) && value == 0 &&
              io.write(io.owner, timer0_period34, word_bytes, 3) &&
              board.next_event_cycle() == rewritten_compare,
          "A rewritten period did not rearm from the current timer phase");
}

void check_a1r_inputs(lead_a1::PanelStartupInput panel, std::uint32_t panel_bits) {
  constexpr std::uint32_t gpio_inputs = 0x01e26070;
  constexpr std::uint32_t panel_sample = 0x60000000;
  constexpr std::uint32_t panel_selector = 0x60000007;
  constexpr std::uint32_t contact_port = 0x62004000;
  constexpr std::uint32_t rack_pin = 0x0040;
  const bool contact_scan = panel == lead_a1::PanelStartupInput::a1r_contact_scan;
  const auto gpio_sample = contact_scan ? 0U : rack_pin;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on, panel);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(io.read(io.owner, gpio_inputs, 2, value) && value == gpio_sample,
          "A1R GPIO model input changed");
  require(!io.read(io.owner, panel_sample, 1, value), "Panel accepted an unknown selector");
  require(io.write(io.owner, panel_selector, 1, 1) && io.read(io.owner, panel_sample, 1, value) &&
              value == panel_bits,
          "Panel sample did not follow the selected A1R profile");
  constexpr std::array<std::uint8_t, 4> alternate_rows{2, 4, 8, 16};
  for (const auto row : alternate_rows) {
    require(io.write(io.owner, panel_selector, 1, row), "Select a panel scan row");
    const bool resolved = io.read(io.owner, panel_sample, 1, value);
    if (panel != lead_a1::PanelStartupInput::reference) {
      require(resolved && value == 0, "Alternate A1R scan row differs from its idle sample");
    } else {
      require(!resolved, "Reference panel unexpectedly supplied another scan row");
    }
  }
  for (const auto selector : std::array{0U, 1U, 2U, 4U, 8U, 16U, 32U, 64U, 128U}) {
    require(io.write(io.owner, contact_port, 1, selector), "Select a contact scan row");
    const bool resolved = io.read(io.owner, contact_port, 2, value);
    require(resolved == contact_scan && (!resolved || value == 0),
            "Contact scan row differs from the supplied idle model");
  }
}

void check_cs3_port_words() {
  constexpr lead_a1::MemoryAccess first_word{.address = 0, .size = word_bytes};
  constexpr lead_a1::MemoryAccess second_word{.address = 4, .size = word_bytes};
  constexpr lead_a1::MemoryAccess idle{.address = 4, .size = 1};
  constexpr std::uint8_t idle_byte = 0x5a;
  constexpr std::uint32_t dsp1_value = 0x01020304;
  constexpr std::uint32_t dsp0_value = 0x08070005;
  lead_a1::Cs3CommandPort port(idle_byte);
  port.begin_instruction();
  port.write(second_word, dsp1_value);
  require(!port.next_word(), "Uncommitted CS3 write became visible");
  port.abort_instruction();
  require(!port.next_word(), "Aborted CS3 write reached the wire");
  port.begin_instruction();
  port.write(second_word, dsp1_value);
  port.commit_instruction();
  port.begin_instruction();
  port.write(first_word, dsp0_value);
  port.commit_instruction();
  const auto first = port.next_word();
  require(first && first->transport == 1 && first->value == dsp1_value &&
              port.remaining_words() == 2,
          "First CS3 word lost its value or destination");
  port.complete_word();
  const auto second = port.next_word();
  require(second && second->transport == 0 && second->value == dsp0_value &&
              port.remaining_words() == 1,
          "Second CS3 word lost its value or destination");
  port.complete_word();
  require(!port.next_word() && port.read(idle) == idle_byte,
          "CS3 bus did not return to its supplied idle state");
}

void check_cs3_board_schedule() {
  constexpr std::uint32_t second_port = 0x62000004;
  constexpr std::uint64_t boundary = 100;
  constexpr std::uint64_t word_duration = 64;
  constexpr std::uint16_t halfword = 0xbeef;
  constexpr std::uint32_t word = 0xdeadbeef;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value{};
  require(io.read(io.owner, second_port, 1, value) && value == 0 &&
              !io.write(io.owner, second_port, sizeof(halfword), halfword),
          "CS3 accepted an unsupported width or lost the supplied idle byte");
  require(io.write(io.owner, second_port, word_bytes, word),
          "CS3 did not accept an aligned ARM word");
  require(!io.read(io.owner, second_port, 1, value),
          "CS3 returned idle data during an active write");
  require(!io.read(io.owner, second_port + 1, 1, value), "CS3 accepted an unsupported address");
  require(io.read(io.owner, rstype, word_bytes, value), "CS3 responses disturbed unrelated MMIO");
  board.arm_boundary(boundary);
  require(board.next_event_cycle() == boundary + word_duration &&
              board.cs3_write_completion() == boundary + word_duration,
          "CS3 did not schedule a complete word after ARM retirement");
  board.arm_boundary(boundary + word_duration - 1);
  require(!board.fault(), "CS3 tried to drive the DSP before word completion");
  board.arm_boundary(boundary + word_duration);
  const auto &failure = board.fault();
  require(failure && failure->access.address == second_port &&
              failure->operation == "EMIFA CS3 word",
          "CS3 accepted an absent DSP receiver or lost the failing address");
}

struct Cs3Expectation {
  std::uint32_t mask;
  std::uint32_t word;
};

void check_cs3_sharc_receiver(Cs3Expectation expected) {
  constexpr std::uint32_t dai_clock2 = 0x2432;
  constexpr std::uint32_t dai_frame2 = 0x2452;
  constexpr std::uint32_t dai_enable2 = 0x247a;
  constexpr std::uint32_t dai_enable3 = 0x247b;
  constexpr std::uint32_t ppen = 0x24b0;
  constexpr std::uint32_t ppctl = 0x24b1;
  constexpr std::uint32_t ppchan = 0x24b2;
  constexpr std::uint32_t ppfifo = 0x24d0;
  constexpr std::uint32_t pdap_global_enable = 0x80;
  constexpr std::uint32_t pdap_receive_enable = 0x80000000;
  constexpr unsigned int timing_field_shift = 15;
  constexpr unsigned int pb11 = 10;
  constexpr unsigned int pb12 = 11;
  constexpr unsigned int dai_enable_width = 6;
  constexpr unsigned int sport3a_enable = 22;
  constexpr unsigned int sport3b_enable = 23;
  constexpr auto sport3_strobes = sport3a_enable | (sport3b_enable << dai_enable_width);
  constexpr std::uint32_t synthetic_instruction_pc = 0x90000;
  constexpr std::uint32_t register_settle_clocks = 11;
  lead_a1::SharcMemory memory;
  lead_a1::SharcSpi spi{lead_a1::SharcSpiSlaveBootReference{}};
  lead_a1::SharcSpiPort spi_port(spi);
  lead_a1::SharcApplicationIo receiver(memory, spi_port);
  using Cycle = lead_a1::SharcApplicationIo::Cycle;
  const auto access = [&](std::uint32_t address, bool write) {
    const std::array accesses{sharc::AbsoluteDataAccess{
        .pc = synthetic_instruction_pc, .address = address, .write = write}};
    receiver.bind_accesses(accesses);
    memory.set_pc(synthetic_instruction_pc);
    return receiver.before_instruction(synthetic_instruction_pc);
  };
  const auto configure = [&](std::uint32_t address, std::uint32_t value) {
    require(access(address, true) == Cycle::instruction, "Receiver IOP write did not issue");
    memory.begin_instruction();
    memory.write({.address = address}, value);
    memory.commit_instruction();
    receiver.advance(register_settle_clocks);
  };
  // Both SPORT3 output enables resolve low while the SPORT is a receiver.
  configure(dai_enable2, sport3_strobes);
  configure(dai_enable3, 0);
  configure(dai_clock2, pb11 << timing_field_shift);
  configure(dai_frame2, pb12 << timing_field_shift);
  configure(ppctl, pdap_receive_enable | expected.mask);
  configure(ppchan, 1);
  configure(ppen, pdap_global_enable);

  constexpr std::uint32_t command = 0x78563412;
  configure(dai_clock2, pb12 << timing_field_shift);
  bool rejected = false;
  try {
    receiver.receive_cs3_word(command);
  } catch (const std::runtime_error &error) {
    rejected =
        std::string_view(error.what()) == "The live PDAP routes do not select CS3 word acquisition";
  }
  require(rejected, "CS3 accepted a word before the clock route was qualified");
  configure(dai_clock2, pb11 << timing_field_shift);
  receiver.receive_cs3_word(command);
  constexpr unsigned int iop_read_clocks = 8;
  require(access(ppfifo, false) == Cycle::waiting, "PDAP FIFO completed before the IOP response");
  for (unsigned int cycle = 1; cycle < iop_read_clocks - 1; ++cycle) {
    require(receiver.before_instruction(synthetic_instruction_pc) == Cycle::waiting,
            "PDAP FIFO response arrived early");
  }
  require(receiver.before_instruction(synthetic_instruction_pc) == Cycle::read_response,
          "PDAP FIFO response did not arrive at eight clocks");
  memory.begin_instruction();
  require(memory.read({.address = ppfifo}) == expected.word, "PDAP mask or CS3 word order differs");
  memory.commit_instruction();
}

}

int main(int argc, char **argv) {
  try {
    if (argc == 3 && std::string_view(argv[1]) == "--eeprom-state-test") {
      verify_eeprom_working_copy(argv[2], false);
      verify_eeprom_rename_failure(argv[2]);
      return 0;
    }
    if (argc == 3 && std::string_view(argv[1]) == "--eeprom-hold-test") {
      verify_eeprom_working_copy(argv[2], true);
      return 0;
    }
    if (argc == 3 && std::string_view(argv[1]) == "--eeprom-reopen-test") {
      verify_reopened_eeprom(argv[2]);
      return 0;
    }
    check_startup_bus();
    check_null_leaf_bus();
    check_pwm_output();
    check_pwm_clock_gate();
    check_edma_configuration();
    check_edma_transaction();
    check_usb_reset_and_phy();
    check_usb_endpoints();
    check_i2c_handoff();
    check_eeprom_bus();
    check_eeprom_page_write();
    check_eeprom_ack_boundary();
    check_eeprom_publication_failure();
    check_panel_adc_bus();
    check_uart_handoff();
    check_uart1_receive();
    check_uart_read_commit();
    check_uart1_transmit();
    check_mcasp_handoff();
    check_mcasp_clock_gpio();
    check_mcasp_transaction();
    check_mcasp_priming_and_format();
    check_mcasp_serializer_release();
    check_mcasp_tdm_dma(false);
    check_mcasp_tdm_dma(true);
    check_mcasp_private_refills();
    check_mcasp_held_sample_after_dma();
    check_edma_fifo_refusal();
    check_spi_handoff();
    check_psc_transition();
    check_pru_memory();
    check_pru_clocked_host_event();
    check_pru_instruction_ram_end();
    check_clocked_contact_scan();
    check_separate_timer_registers();
    check_timer_edges();
    constexpr std::uint32_t reference_panel = 0x3f;
    constexpr std::uint32_t alternate_panel = 0x40;
    check_a1r_inputs(lead_a1::PanelStartupInput::reference, reference_panel);
    check_a1r_inputs(lead_a1::PanelStartupInput::a1r_alternate, alternate_panel);
    check_a1r_inputs(lead_a1::PanelStartupInput::a1r_contact_scan, alternate_panel);
    check_cs3_port_words();
    check_cs3_board_schedule();
    constexpr Cs3Expectation full{.mask = 0x000ff000, .word = 0x78563412};
    constexpr Cs3Expectation high_nibbles{.mask = 0x000f0000, .word = 0x70503010};
    check_cs3_sharc_receiver(full);
    check_cs3_sharc_receiver(high_nibbles);
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
