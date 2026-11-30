// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/memory.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <optional>
#include <sharc/core.hpp>
#include <sharc/memory.hpp>
#include <vector>

namespace lead_a1 {

struct SharcAccess;
class SharcControl;
class SharcDaiEnable;
class SharcIopBridge;
class SharcMemory;
class SharcPower;

class SharcStartup {
public:
  static constexpr std::uint8_t spi_interrupt_source = 12;

  SharcStartup(SharcMemory &memory,
               SharcControl &control,
               SharcIopBridge &iop,
               SharcPower &power,
               SharcDaiEnable &dai_enable)
      : memory_(memory), control_(control), iop_(iop), power_(power), dai_enable_(dai_enable) {}

  [[nodiscard]] bool started() const noexcept { return stage_ != Stage::reset; }

  [[nodiscard]] std::uint64_t advance(sharc::Core &core, unsigned int transport);

private:
  enum class Stage : std::uint8_t {
    reset,
    boot,
    loader_setup,
    loader,
    finalizer,
    finalizer_irq,
    foreground,
    visa,
    application
  };
  enum class ApplicationIo : std::uint8_t { instruction, waiting, read_response };
  void start(sharc::Core &core);
  void enter_loader(sharc::Core &core);
  void prepare_foreground(sharc::Core &core);
  void prepare_visa(sharc::Core &core, unsigned int transport);
  void prepare_at_pc(sharc::Core &core, unsigned int transport);
  [[nodiscard]] std::optional<AccessKind> issue_application_access(std::uint32_t pc);
  [[nodiscard]] ApplicationIo advance_application_access(std::uint32_t pc);
  void advance_application_devices(std::uint32_t cycles);
  void bind_memory(sharc::Core &core);
  [[nodiscard]] std::uint64_t enter_spi_interrupt(sharc::Core &core, unsigned int transport);
  [[nodiscard]] std::uint64_t bound_word(std::uint32_t address) const;

  struct InstructionWord {
    std::uint32_t address;
    std::uint64_t value;
  };

  void bind_word(InstructionWord word);
  void check_bound_data_width(SharcAccess access) const;
  static bool read(void *owner,
                   sharc::MemorySpace space,
                   sharc::MemoryView view,
                   std::uint32_t address,
                   std::uint64_t &value) noexcept;
  bool write(sharc::MemorySpace space, SharcAccess access, std::uint64_t value) noexcept;

  static constexpr std::size_t kernel_bytes = 1536;
  SharcMemory &memory_;
  SharcControl &control_;
  SharcIopBridge &iop_;
  SharcPower &power_;
  SharcDaiEnable &dai_enable_;
  std::array<std::byte, kernel_bytes> code_{};
  std::vector<std::byte> visa_code_;
  std::vector<sharc::AbsoluteDataAccess> application_accesses_;
  SharcClock clock_{{.configuration = 0, .input_stable = true, .reset_settled = true}};
  std::exception_ptr device_fault_;
  std::optional<sharc::DeferredArithmeticLoop> foreground_loop_;
  std::uint32_t application_entry_{};
  Stage stage_{Stage::reset};
  bool clock_access_{};
};

}
