// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/mcu_startup_io.hpp"
#include "vi/mcu/pll_reset_status.hpp"

#include <array>
#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>

namespace {

constexpr std::uint32_t rstype = 0x01c110e4;
constexpr std::uint32_t aintc_control = 0xfffee004;
constexpr std::uint32_t spi_control = 0x01c41000;
constexpr std::uint32_t usb_control = 0x01e00004;
constexpr unsigned int word_bytes = 4;

void require(bool condition, const char *message) {
  if (!condition) { throw std::runtime_error(message); }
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
  require(!io.write(io.owner, usb_control, word_bytes, 0),
          "Missing USB controller accepted a write");
  const auto missing_write = board.fault();
  require(missing_write && missing_write->operation == "write" &&
              missing_write->access.address == usb_control &&
              missing_write->access.size == word_bytes && !missing_write->cause,
          "Missing USB controller did not preserve the failing write");
  require(board.completed() == 4, "Rejected access counted as completed");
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
  require(!io.write(io.owner, buffer, word_bytes, 0),
          "UART1 accepted a byte without a transmit link");
  const auto denied_transmit = board.fault();
  require(denied_transmit && denied_transmit->cause, "UART1 transmit lost its device fault");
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
  constexpr std::uint32_t enabled_status = 0x1f03;
  constexpr std::uint64_t command_retirement = 100;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(!io.read(io.owner, pru_global_enable, word_bytes, value), "PRUSS was not reset gated");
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
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(io.write(io.owner, timer0_global, word_bytes, 6) &&
              io.write(io.owner, timer0_period34, word_bytes, 2) &&
              io.write(io.owner, timer0_control, word_bytes, timer34_continuous),
          "Timer channel did not start");
  board.arm_boundary(2);
  require(board.next_event_cycle() == first_edge, "Timer AUXCLK phase changed");
  board.arm_boundary(first_edge - 1);
  require(io.read(io.owner, timer0_counter34, word_bytes, value) && value == 0,
          "Timer advanced before its first edge");
  board.arm_boundary(first_edge);
  require(io.read(io.owner, timer0_counter34, word_bytes, value) && value == 1 &&
              io.read(io.owner, aintc_pending, word_bytes, value) && value == 0,
          "Timer matched before reaching its period");
  board.arm_boundary(second_edge);
  require(io.read(io.owner, timer0_counter34, word_bytes, value) && value == 2 &&
              io.read(io.owner, aintc_pending, word_bytes, value) && value == timer0_interrupt34,
          "Timer match did not pulse its AINTC source");
}

void check_a1r_inputs() {
  constexpr std::uint32_t gpio_inputs = 0x01e26070;
  constexpr std::uint32_t panel_sample = 0x60000000;
  constexpr std::uint32_t panel_selector = 0x60000007;
  constexpr std::uint32_t rack_pin = 0x0040;
  constexpr std::uint32_t panel_bits = 0x3f;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(io.read(io.owner, gpio_inputs, 2, value) && value == rack_pin,
          "A1R GPIO model input changed");
  require(!io.read(io.owner, panel_sample, 1, value), "Panel accepted an unknown selector");
  require(io.write(io.owner, panel_selector, 1, 1) && io.read(io.owner, panel_sample, 1, value) &&
              value == panel_bits,
          "Panel sample did not follow the selected A1R profile");
}

}

int main() {
  try {
    check_startup_bus();
    check_i2c_handoff();
    check_uart_handoff();
    check_spi_handoff();
    check_psc_transition();
    check_separate_timer_registers();
    check_timer_edges();
    check_a1r_inputs();
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
