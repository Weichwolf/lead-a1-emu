// SPDX-License-Identifier: GPL-3.0-only
#include "sharc/core/sharc.hpp"
#include "sharc/core/sharc_internal.hpp"
#include "sharc/memory/sharc_memory.hpp"
#include "sharc/pipeline/sharc_fetch.hpp"
#include "sharc/pipeline/sharc_fetch_internal.hpp"
#include "sharc/pipeline/sharc_fetch_mode.hpp"

#include <cstdint>
#include <exception>
#include <ios>
#include <optional>
#include <sstream>
#include <stdexcept>

namespace lead_a1::detail {

SharcFetchHolds sharc_fetch_holds(const SharcState &cpu,
                                  const SharcFetchState &state,
                                  SharcFetchBus bus,
                                  bool sequenced) {
  if (state.pending_fetch2 && (!state.lookup || !state.lookup->wait)) {
    throw std::runtime_error("SHARC F2 memory response must arrive before advancing Decode");
  }
  SharcFetchHolds hold;
  if (sequenced && sharc_fetch_dag_stall(cpu, state, bus)) {
    hold.dag = true;
    return hold;
  }
  hold.interlock = sequenced ? sharc_fetch_interlock(cpu, state) : SharcFetchInterlock::none;
  const bool interlocked = hold.interlock != SharcFetchInterlock::none;
  hold.interrupt_mode = sequenced && sharc_fetch_interrupt_mode(cpu);
  if (hold.interrupt_mode) {
    if (interlocked) {
      throw std::runtime_error("SHARC MODE1 with simultaneous control stall not qualified");
    }
    sharc_fetch_interrupt_mode_guard(cpu, state);
  }
  hold.cache = state.lookup && state.lookup->wait;
  hold.loop = sequenced && sharc_fetch_loop_stall(state);
  if (hold.interrupt_mode) { hold.loop = false; }
  if (hold.loop && (interlocked || hold.cache || bus != SharcFetchBus::available)) {
    throw std::runtime_error("SHARC simultaneous loop/bus/control stall not qualified");
  }
  const bool control = interlocked || hold.interrupt_mode;
  if (control && hold.cache) {
    throw std::runtime_error("SHARC simultaneous cache/control stalls not qualified");
  }
  if (control && (bus != SharcFetchBus::available || state.lookup || state.fill)) {
    throw std::runtime_error("SHARC control stall with PM/cache phases not qualified");
  }
  if (hold.cache && bus != SharcFetchBus::available) {
    throw std::runtime_error("SHARC pending fetch stall requires an empty Address phase");
  }
  return hold;
}

}

namespace lead_a1 {

std::optional<SharcAccess> SharcFetch::instruction_ram_request(const Sharc &cpu,
                                                               SharcFetchBus bus) const try {
  if (&cpu.memory_ != &memory_ || memory_.active() || state_.execute) {
    throw std::logic_error(
        "SHARC instruction request requires its idle bound core and retired Execute");
  }
  if (bus != SharcFetchBus::available && bus != SharcFetchBus::pm_data) {
    throw std::invalid_argument("Invalid SHARC instruction request bus input");
  }
  if (cpu.state_.idle_pc ||
      (cpu.state_.spi_boot && cpu.state_.spi_boot != SharcSpiBootPhase::interrupt)) {
    return {};
  }
  if (detail::sharc_fetched_arithmetic(cpu.state_) && !state_.flow) {
    throw std::runtime_error("SHARC fetched arithmetic state requires its sequenced transport");
  }
  if (state_.flow) {
    detail::sharc_fetch_flow_guard(cpu.state_, state_);
    detail::sharc_fetch_multiplier_guard(state_);
  }
  detail::sharc_validate_cache(cpu.state_.cache);
  detail::sharc_fetch_mode(state_, cpu.state_.effective[4]);
  const auto hold = detail::sharc_fetch_holds(cpu.state_, state_, bus, state_.flow.has_value());
  if (hold.dag || hold.interrupt_mode || hold.cache || hold.loop ||
      hold.interlock != detail::SharcFetchInterlock::none) {
    return {};
  }
  constexpr std::uint32_t first_short = 0x100000;
  if (state_.visa || state_.visa_fetch_aborted ||
      (state_.fetch1 && *state_.fetch1 >= first_short) ||
      (state_.flow && state_.flow->next >= first_short)) {
    throw std::runtime_error("SHARC VISA instruction RAM request not qualified");
  }
  if (bus == SharcFetchBus::pm_data &&
      (!state_.decode || !detail::sharc_cache_pm_encoding(state_.decode->opcode))) {
    throw std::runtime_error("SHARC PM request requires an Address-stage PM instruction");
  }
  if (!state_.fetch1 || detail::sharc_fetch_cache_source(cpu.state_.cache, state_)) { return {}; }
  return SharcAccess{.address = *state_.fetch1, .width = SharcWidth::wide48};
} catch (const std::exception &error) {

  std::ostringstream message;
  message << "SHARC instruction RAM request pc=0x" << std::hex << cpu.state_.pc
          << " operation=fetch bits=48 F1=";
  if (state_.fetch1) {
    message << "0x" << *state_.fetch1;
  } else {
    message << "absent";
  }
  message << ": " << error.what();
  throw std::runtime_error(message.str());
}

}
