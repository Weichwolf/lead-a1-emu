// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/sport_image_cache.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <optional>
#include <sharc/core.hpp>
#include <sharc/memory.hpp>
#include <span>
#include <vector>

namespace lead_a1 {

class SharcApplicationIo;
class SharcControl;

class SharcStartup {
public:
  static constexpr std::uint8_t spi_interrupt_source = 12;

  SharcStartup(SharcMemory &memory, SharcControl &control, SharcApplicationIo &application)
      : memory_(memory), control_(control), application_(application) {}

  [[nodiscard]] bool started() const noexcept { return stage_ != Stage::reset; }

  [[nodiscard]] bool loader_active(const sharc::Core &core) const noexcept;

  struct LocalDmaBoundary {
    std::uint32_t deadline, settled;
  };

  struct LocalDmaFence {
    void *context;
    std::uint32_t limit;
    std::uint32_t (*deliver)(void *, LocalDmaBoundary);
  };

  struct InterruptSample {
    bool dai;
    bool sport;
  };

  struct Window {
    unsigned int transport;
    std::uint64_t cycles;
    bool delivered_read_response{};
    bool control_pending{};
    // Valid only until the next state change on this owner.
    std::optional<InterruptSample> resume_requests = std::nullopt;
    // Only the installed SRAM path may cross a buffered launch.
    std::uint32_t native_limit{};
    const LocalDmaFence *local_dma{};
  };

  enum class ReadDelivery : std::uint8_t { deferred, waiting, ready };

  [[nodiscard]] ReadDelivery advance_held_read(const sharc::Core &core, unsigned int transport);
  [[nodiscard]] std::uint64_t advance(sharc::Core &core, Window window);
  [[nodiscard]] std::uint32_t owner_window_limit(const sharc::Core &core, Window window) const;
  [[nodiscard]] std::uint32_t application_window_limit(const sharc::Core &core,
                                                       Window window) const;

  struct ApplicationProgress {
    std::uint32_t clocks{};
    std::uint32_t instructions{};
    std::uint32_t ram_packets{};
    std::uint32_t aged{};
    bool preserves_dma_schedule{};
    bool needs_effect{};
    bool control_pending{};
  };

  [[nodiscard]] ApplicationProgress run_native_until(sharc::Core &core, Window grant);
  [[nodiscard]] ApplicationProgress execute_private_interval(sharc::Core &core, Window grant);
  [[nodiscard]] std::optional<InterruptSample> native_resume_requests(const sharc::Core &core,
                                                                      unsigned transport) const;
  void age_application_foreground(std::uint32_t clocks);
  [[nodiscard]] bool can_age_before_serial_poll(const sharc::Core &core, Window window) const;
  void age_before_serial_poll(std::uint32_t clocks);
  [[nodiscard]] bool local_dma_preserves_code(SharcAccess access, AccessKind kind) const;

private:
  friend struct SharcOwnerFixture;

  [[nodiscard]] ApplicationProgress execute_native(sharc::Core &core, Window grant, bool installed);
  [[nodiscard]] bool section_transfer(std::uint32_t pc, unsigned transport) const;
  [[nodiscard]] bool stable_application_io() const;
  [[nodiscard]] InterruptSample application_requests(unsigned transport) const;
  [[nodiscard]] static bool interrupt_window_clear(const sharc::Core &core,
                                                   unsigned transport,
                                                   InterruptSample pending,
                                                   bool sample_requests);
  [[nodiscard]] bool settled_application_core(const sharc::Core &core,
                                              unsigned int transport,
                                              bool sample_requests) const;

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
  void start(sharc::Core &core);
  void enter_loader(sharc::Core &core);
  void prepare_foreground(sharc::Core &core);
  void prepare_dai_handler(sharc::CodeVariant &variant);
  void prepare_visa(sharc::Core &core, unsigned int transport);
  void prepare_sport_handler(sharc::Core &core,
                             unsigned int transport,
                             std::optional<std::uint32_t> body_end = std::nullopt);
  void prepare_at_pc(sharc::Core &core, unsigned int transport);
  void application_boundaries(sharc::CodeImage &image,
                              unsigned int transport,
                              std::optional<std::uint32_t> sport_entry) const;
  [[nodiscard]] bool restore_sport_handler(sharc::Core &core, SportImageCache::Binding binding);
  void bind_memory(sharc::Core &core);
  [[nodiscard]] sharc::RegionLayout visa_layout(const sharc::CodeSpan &span,
                                                std::size_t offset) const;
  [[nodiscard]] std::vector<std::byte> map_visa(sharc::CodeVariant &variant) const;
  void add_application_sram(sharc::VariantLayout &layout,
                            std::optional<unsigned> stream = {}) const;
  void check_sram_width_change(std::uint32_t sysctl) const;
  [[nodiscard]] std::uint64_t enter_spi_interrupt(sharc::Core &core, unsigned int transport);
  [[nodiscard]] std::uint64_t advance_finalizer_foreground(sharc::Core &core, Window window);
  [[nodiscard]] std::uint64_t service_interrupt(sharc::Core &core, unsigned int transport);
  [[nodiscard]] std::uint64_t enter_application_interrupt(sharc::Core &core,
                                                          unsigned int transport,
                                                          sharc::InterruptRequest request,
                                                          std::uint32_t vector_end);
  [[nodiscard]] std::uint64_t bound_word(std::uint32_t address) const;

  struct InstructionWord {
    std::uint32_t address;
    std::uint64_t value;
  };

  struct RamPacket {
    const sharc::Core &core;
    std::optional<sharc::IoInstruction> packet;
    std::uint32_t packets{};
  };

  struct NativeDmaGrant {
    SharcStartup &owner;
    RamPacket &packet;
    const LocalDmaFence &fence;
    std::uint64_t start;
    std::uint32_t aged{};
    std::exception_ptr fault;
  };

  static std::uint64_t deliver_local_dma(void *context,
                                         std::uint64_t deadline_clock,
                                         std::uint64_t settled_clock) noexcept;
  void bind_word(InstructionWord word);
  [[nodiscard]] sharc::RunResult
  run_effect(sharc::Core &core, std::uint64_t interval, bool control_pending);
  void begin_clock_access();
  [[nodiscard]] bool prepare_ram_access(std::uint32_t address);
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
  SharcApplicationIo &application_;
  std::array<std::byte, kernel_bytes> code_{};
  std::vector<std::byte> visa_code_;
  SportImageCache sport_images_;
  std::vector<SharcWordBank> native_banks_;
  SharcClock clock_{{.configuration = 0, .input_stable = true, .reset_settled = true}};
  std::exception_ptr device_fault_;
  RamPacket *ram_packet_{};
  sharc::Core *effect_core_{};
  std::uint64_t effect_start_{};
  std::optional<sharc::DeferredArithmeticLoop> foreground_loop_;
  std::optional<unsigned int> application_transport_;
  std::uint32_t sport_entry_{};
  bool sport_fences_{};
  Stage stage_{Stage::reset};
  bool clock_access_{};
};

}
