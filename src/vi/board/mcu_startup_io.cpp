// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/mcu_startup_io.hpp"

#include "vi/mcu/pll_reset_status.hpp"
#include "vi/mcu/psc.hpp"
#include "vi/mcu/timer64p.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <armv5/core.hpp>
#include <armv5/memory.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <optional>
#include <stdexcept>
#include <string_view>

namespace lead_a1 {
namespace {

constexpr unsigned int psc_event = 0;
constexpr unsigned int auxclk_event = 1;
constexpr unsigned int spi_event = 2;
constexpr std::uint64_t auxclk_period = 19;
constexpr unsigned int timer0_source12 = 21;
constexpr unsigned int timer1_source12 = 23;
constexpr unsigned int model_gpio_bank = 4;
constexpr std::uint16_t model_gpio_inputs = 0x0040;
constexpr std::uint16_t model_gpio_known = 0xffff;
constexpr std::uint8_t model_panel_selector = 1;
constexpr std::uint8_t model_panel_inputs = 0x3f;
constexpr std::array flash_id{std::byte{0x20}, std::byte{0xba}, std::byte{0x16}};

}

McuStartupIo::McuStartupIo(PllResetCause cause) : spi_nor_(spi0_, {}, true, flash_id) {
  pll_.latch(cause);
  gpio_.sample(model_gpio_bank, {.value = model_gpio_inputs, .known = model_gpio_known});
  panel_.sample(model_panel_selector, model_panel_inputs);
}

armv5::Io McuStartupIo::callbacks() {
  return {.owner = this, .read = read, .write = write, .swap = swap};
}

std::optional<std::uint64_t> McuStartupIo::next_event_cycle() const {
  const auto event = scheduler_.next();
  return event ? std::optional{event->timestamp} : std::nullopt;
}

void McuStartupIo::arm_boundary(std::uint64_t cycles) {
  if (!scheduler_.state().sources[psc_event].next && psc_.transitioning()) {
    // The VM startup profile uses a one-base-cycle PSC delay after retirement
    // of the command write. Deliver completion at the next ARM boundary.
    scheduler_.rearm(psc_event, cycles + 1);
  }
  if (!scheduler_.state().sources[auxclk_event].next && timer_clock_enabled()) {
    scheduler_.rearm(auxclk_event, cycles + (auxclk_period - (cycles % auxclk_period)));
  }
  schedule_spi(cycles);
  while (const auto next = scheduler_.next()) {
    if (next->timestamp > cycles) { break; }
    const auto pending = scheduler_.claim();
    if (!pending) { throw std::logic_error("Board event disappeared"); }
    dispatch(pending->event);
    if (next->source == spi_event && fault_) { return; }
  }
}

void McuStartupIo::dispatch(BoardEvent event) {
  std::optional<std::uint64_t> following;
  if (event.source == psc_event) {
    psc_.complete_transition();
    const auto pru = psc_.pru_state();
    if (!pru) { throw std::logic_error("PSC0 lacks its PRU module"); }
    pruss_.set_module_state(*pru);
    const auto spi = psc_.spi_state();
    spi0_.set_module_power(
        {.clock_enabled = spi == ModuleState::enabled || spi == ModuleState::sync_reset,
         .reset_asserted = spi == ModuleState::reset_disabled || spi == ModuleState::sync_reset});
  } else if (event.source == spi_event) {
    if (const auto delay = advance_spi()) { following = event.timestamp + *delay; }
    if (fault_) { return; }
  } else {
    pulse_timer(timer0_.clock(), timer0_source12);
    pulse_timer(timer1_.clock(), timer1_source12);
    if (timer_clock_enabled()) { following = event.timestamp + auxclk_period; }
  }
  scheduler_.retire(event);
  scheduler_.complete(event, following);
  if (event.source == psc_event) { schedule_spi(event.timestamp); }
}

void McuStartupIo::schedule_spi(std::uint64_t cycles) {
  const auto delay = spi0_.next_event();
  if (!delay) {
    if (scheduler_.state().sources[spi_event].next) { scheduler_.park(spi_event); }
    // Observe CS changes caused by an idle controller or reset.
    if (spi_nor_.selected()) { spi_bus_.observe(); }
  } else if (!scheduler_.state().sources[spi_event].next) {
    // The VM profile uses SYSCLK2 at ARM/2, so each SPI half-module period
    // occupies one ARM base cycle.
    scheduler_.rearm(spi_event, cycles + *delay);
  }
}

std::optional<unsigned int> McuStartupIo::advance_spi() {
  try {
    std::optional<unsigned int> delay;
    spi_bus_.observe();
    do {
      spi0_.advance(spi_bus_.input(true));
      spi_bus_.observe();
      delay = spi0_.next_event();
    } while (delay == 0);
    return delay;
  } catch (...) {
    fault_ = McuIoFault{.operation = "SPI clock event",
                        .access = {.address = spi0_base, .size = 0},
                        .cause = std::current_exception()};
    return {};
  }
}

bool McuStartupIo::timer_clock_enabled() const noexcept {
  return timer0_.clock_enabled() || timer1_.clock_enabled();
}

void McuStartupIo::pulse_timer(TimerMatches matches, unsigned int source12) {
  if (matches.timer12) { aintc_.pulse(source12); }
  if (matches.timer34) { aintc_.pulse(source12 + 1); }
}

bool McuStartupIo::interrupt_pending() const {
  const auto [fiq, irq] = aintc_.outputs();
  return fiq || irq;
}

std::optional<armv5::InterruptRequest> McuStartupIo::ready_interrupt() const {
  if (mcu_ == nullptr) { return {}; }
  const auto [fiq, irq] = aintc_.outputs();
  constexpr armv5::InterruptRequest fast{.kind = armv5::InterruptRequest::Kind::fiq};
  constexpr armv5::InterruptRequest normal{.kind = armv5::InterruptRequest::Kind::irq};
  if (fiq && mcu_->interrupt_ready(fast)) { return fast; }
  if (irq && mcu_->interrupt_ready(normal)) { return normal; }
  return {};
}

bool McuStartupIo::read(void *owner,
                        std::uint32_t address,
                        unsigned int width,
                        std::uint32_t &value) noexcept {
  return static_cast<McuStartupIo *>(owner)->access(
      {.address = address, .size = width}, false, value);
}

bool McuStartupIo::write(void *owner,
                         std::uint32_t address,
                         unsigned int width,
                         std::uint32_t value) noexcept {
  return static_cast<McuStartupIo *>(owner)->access(
      {.address = address, .size = width}, true, value);
}

bool McuStartupIo::swap(void *owner,
                        std::uint32_t address,
                        unsigned int width,
                        std::uint32_t & /*value*/) noexcept {
  static_cast<McuStartupIo *>(owner)->fault_ =
      McuIoFault{.operation = "swap", .access = {.address = address, .size = width}, .cause = {}};
  return false;
}

bool McuStartupIo::access(MemoryAccess access, bool writing, std::uint32_t &value) noexcept {
  fault_.reset();
  const std::string_view operation = writing ? "write" : "read";
  auto *const device = std::ranges::find_if(devices_, [access](const Device &mapping) {
    return access.address >= mapping.base && access.address - mapping.base < mapping.size &&
           access.size <= mapping.size - (access.address - mapping.base);
  });
  if (device == devices_.end()) {
    fault_ = McuIoFault{.operation = operation, .access = access, .cause = {}};
    return false;
  }
  auto &registers = *device->registers;
  const MemoryAccess offset{.address = access.address - device->base, .size = access.size};
  try {
    // The core delivers each completed ARM bus access in program order.
    registers.begin_instruction();
    try {
      if (writing) {
        registers.write(offset, value);
        if (mcu_ != nullptr &&
            (&registers == &psc_ || &registers == &aintc_ || &registers == &timer0_ ||
             &registers == &timer1_ || &registers == &spi0_)) {
          mcu_->request_yield();
        }
      } else {
        value = static_cast<std::uint32_t>(registers.read(offset));
      }
    } catch (...) {
      registers.abort_instruction();
      throw;
    }
    registers.commit_instruction();
    ++completed_;
    return true;
  } catch (...) {
    fault_ =
        McuIoFault{.operation = operation, .access = access, .cause = std::current_exception()};
    return false;
  }
}

}
