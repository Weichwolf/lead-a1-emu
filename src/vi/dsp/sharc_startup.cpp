// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/sharc_startup.hpp"

#include "host/sharc_native.hpp"
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/memory/sharc_memory_view.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_spi_port.hpp"
#include "vi/dsp/sport_image_cache.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <initializer_list>
#include <ios>
#include <limits>
#include <optional>
#include <sharc/core.hpp>
#include <sharc/memory.hpp>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

namespace lead_a1 {
namespace {

constexpr std::uint32_t code_base = 0x8c000;
constexpr auto foreground_entry = code_base + 3;
constexpr auto foreground_end = foreground_entry + 2;
constexpr auto boot_idle_successor = code_base + 5;
constexpr auto loader_entry = code_base + 8;
constexpr auto stream_entry = code_base + 0x15;
constexpr auto finalizer_entry = code_base + 0x7c;
constexpr auto clock_entry = code_base + 0x91;
constexpr auto ram_clear_return = code_base + 0xc3;
constexpr sharc::InterruptRequest spi_interrupt{.source = SharcStartup::spi_interrupt_source,
                                                .vector = code_base + 0x30};
constexpr sharc::InterruptRequest dai_interrupt{.source = 13, .vector = code_base + 0x34};
constexpr std::array sport_interrupts{
    sharc::InterruptRequest{.source = 14, .vector = code_base + 0x38},
    sharc::InterruptRequest{.source = 17, .vector = code_base + 0x44}};
constexpr std::uint32_t pmctl = 0x2000;
constexpr std::uint32_t normal_ram_first = sharc_normal_ram_first;
constexpr std::uint32_t normal_ram_end = 0x100000;
constexpr std::uint32_t ram_bank_size = sharc_normal_bank_words;
constexpr std::uint32_t short_ram_end = 0x200000;
constexpr std::uint32_t pll_bypass = 1U << 15;
constexpr std::uint32_t boot_mode1 = 1U << 12;
constexpr unsigned int bytes_per_word = 6;
constexpr unsigned int bits_per_byte = 8;
constexpr std::uint32_t code_storage = 0;
constexpr std::uint32_t io_storage = 1;
constexpr std::uint32_t visa_storage = 2;
constexpr std::uint32_t first_sram_storage = 3;
constexpr MemoryAccess clock_register{.address = 0, .size = 4};
constexpr std::uint32_t visa_second_call = 0x1c47d4;
constexpr std::uint32_t visa_application_foreground = 0x1c47d7;
constexpr std::uint32_t visa_application_call_end = 0x1c47da;
// The startup profile uses eight ARM cycles per CLKIN cycle during PLL bypass.
constexpr unsigned int arm_cycles_per_clkin = 8;

struct CodeRange {
  std::uint32_t first;
  std::uint32_t end;
};

constexpr std::array visa_application_code{CodeRange{.first = 0x1c5b8d, .end = 0x1c5f76},
                                           CodeRange{.first = 0x1c5b15, .end = 0x1c5f2e}};
constexpr std::array application_mode_entries{std::array{0x1c5ef9U, 0x1c5f0fU},
                                              std::array{0x1c5ec3U, 0x1c5ed9U}};
constexpr CodeRange visa_jump{.first = foreground_end, .end = foreground_end + 1};
constexpr std::array boot_spans{
    CodeRange{.first = boot_idle_successor, .end = loader_entry},
    CodeRange{.first = spi_interrupt.vector, .end = spi_interrupt.vector + 1},
    CodeRange{.first = clock_entry, .end = ram_clear_return + 1}};
constexpr std::array setup_spans{CodeRange{.first = loader_entry, .end = stream_entry}};
constexpr std::array stream_spans{CodeRange{.first = stream_entry, .end = code_base + 0x30},
                                  CodeRange{.first = code_base + 0x31, .end = code_base + 0x3d},
                                  CodeRange{.first = code_base + 0x48, .end = code_base + 0x60},
                                  CodeRange{.first = code_base + 0x7b, .end = code_base + 0x7c}};
constexpr std::array finalizer_spans{boot_spans[1],
                                     CodeRange{.first = finalizer_entry, .end = clock_entry}};
constexpr std::array visa_spans{CodeRange{.first = 0x1c47d1, .end = visa_second_call},
                                CodeRange{.first = 0x1c0528, .end = 0x1c058c}};
constexpr CodeRange dai_vector{.first = dai_interrupt.vector, .end = dai_interrupt.vector + 4};
constexpr CodeRange dai_handler{.first = 0x1c03db, .end = 0x1c0411};
constexpr std::uint32_t dai_handler_mode1 = 0x000014fc;
constexpr std::array sport_vectors{
    CodeRange{.first = sport_interrupts[0].vector, .end = sport_interrupts[0].vector + 1},
    CodeRange{.first = sport_interrupts[1].vector, .end = sport_interrupts[1].vector + 1}};
constexpr std::uint32_t sport_handler_mode1 = 0x01001cfc;
constexpr std::uint32_t sport_handler_simd_bits = 0x00e04000;
constexpr std::uint32_t sport_handler_simd_start = 0x1c487b;
constexpr std::uint32_t sport_handler_alusat = 0x2000;
constexpr CodeRange visa_foreground_loop{.first = visa_application_foreground,
                                         .end = visa_application_call_end};
constexpr std::array sport_handlers{CodeRange{.first = 0x1c47da, .end = 0x1c4885},
                                    CodeRange{.first = 0x1c47da, .end = sport_handler_simd_start}};
constexpr std::uint32_t idp_block_setup = 0x1c0379;
constexpr std::uint32_t idp_block_count = 0x1c03af;
constexpr CodeRange idp_block_callbacks{.first = idp_block_setup, .end = 0x1c03b3};
constexpr std::uint32_t sport_handler_pey = 0x200000;
constexpr std::array sport_phase_entries{
    0x1c058cU, 0x1c05adU, 0x1c05c9U, 0x1c05e3U, 0x1c05ffU, 0x1c0620U, 0x1c0656U, 0x1c0677U,
    0x1c0693U, 0x1c06adU, 0x1c06c9U, 0x1c06eaU, 0x1c070dU, 0x1c073cU, 0x1c0768U, 0x1c0797U,
    0x1c07c7U, 0x1c07fdU, 0x1c0833U, 0x1c0848U, 0x1c085eU, 0x1c0884U, 0x1c08a7U, 0x1c08beU,
    0x1c08f5U, 0x1c093fU, 0x1c09acU, 0x1c0a3eU, 0x1c0a95U, 0x1c0af1U, 0x1c0b4eU, 0x1c0bb0U,
    0x1c0bc1U, 0x1c0c16U, 0x1c0c59U, 0x1c0cf7U, 0x1c0d54U, 0x1c0dadU, 0x1c0e17U, 0x1c0e83U,
    0x1c0eecU, 0x1c0f57U, 0x1c0fc4U, 0x1c1032U, 0x1c104cU, 0x1c109fU, 0x1c1129U, 0x1c1179U,
    0x1c11a4U, 0x1c11bcU, 0x1c1218U,
};
constexpr CodeRange sport_phase_bank{.first = sport_phase_entries.front(), .end = 0x1c126f};
constexpr std::array sport_shaper_entries{
    0x1c126fU, 0x1c12d2U, 0x1c1335U, 0x1c1377U, 0x1c13dcU, 0x1c1446U, 0x1c14abU, 0x1c14f3U,
    0x1c1559U, 0x1c15c0U, 0x1c160eU, 0x1c1661U, 0x1c1694U, 0x1c16cfU, 0x1c1706U, 0x1c1730U,
    0x1c1761U, 0x1c17b0U, 0x1c17c2U, 0x1c17c5U, 0x1c17c8U, 0x1c181cU, 0x1c18a2U, 0x1c18f6U,
    0x1c1949U, 0x1c19ceU, 0x1c1a21U, 0x1c1a71U, 0x1c1af8U, 0x1c1b48U, 0x1c1b98U, 0x1c1be8U,
    0x1c1c38U, 0x1c1cbfU, 0x1c1d46U, 0x1c1dcdU, 0x1c1e1dU, 0x1c1e6dU, 0x1c1ebdU, 0x1c1f05U,
    0x1c1f84U, 0x1c1fccU, 0x1c2014U, 0x1c205cU, 0x1c20a4U, 0x1c2123U, 0x1c21a2U, 0x1c2221U,
    0x1c2269U, 0x1c22b1U, 0x1c22f9U, 0x1c2366U, 0x1c23beU, 0x1c242bU, 0x1c2498U, 0x1c2538U,
    0x1c25d8U, 0x1c2678U, 0x1c26c8U, 0x1c2718U,
};
constexpr CodeRange sport_shaper_bank{.first = sport_shaper_entries.front(), .end = 0x1c2768};
constexpr CodeRange sport_setup_callback{.first = 0x1c4495, .end = 0x1c44be};
constexpr CodeRange sport_level_callback{.first = 0x1c4772, .end = 0x1c47b7};
constexpr CodeRange sport_transport0_mix{.first = 0x1c648f, .end = 0x1c6490};
constexpr CodeRange sport_transport1_mix{.first = 0x1c6447, .end = 0x1c6448};
constexpr std::array sport_table_callbacks{CodeRange{.first = 0x1c424c, .end = 0x1c4309},
                                           CodeRange{.first = 0x1c4309, .end = 0x1c43c4},
                                           CodeRange{.first = 0x1c43c4, .end = 0x1c448e},
                                           CodeRange{.first = 0x1c448e, .end = 0x1c4495}};
constexpr std::array sport_phase_loop_targets{CodeRange{.first = 0x1c3c7b, .end = 0x1c3c7c},
                                              CodeRange{.first = 0x1c3c7c, .end = 0x1c3e14},
                                              CodeRange{.first = 0x1c33e5, .end = 0x1c33e6},
                                              CodeRange{.first = 0x1c33fc, .end = 0x1c33fd},
                                              CodeRange{.first = 0x1c34ec, .end = 0x1c3502},
                                              CodeRange{.first = 0x1c366b, .end = 0x1c3713},
                                              CodeRange{.first = 0x1c3abc, .end = 0x1c3bd9}};
constexpr CodeRange sport_transport0_delay_prepare{.first = 0x1c6100, .end = 0x1c614a};
constexpr CodeRange sport_transport0_delay_process{.first = 0x1c614a, .end = 0x1c61b5};
constexpr std::array sport_transport0_effects{
    sport_level_callback, sport_transport0_mix, sport_transport0_delay_prepare};
constexpr CodeRange sport_transport1_delay_prepare{.first = 0x1c60b8, .end = 0x1c6102};
constexpr CodeRange sport_transport1_delay_process{.first = 0x1c6102, .end = 0x1c616d};
constexpr std::array sport_transport1_effects{
    sport_level_callback, sport_transport1_mix, sport_transport1_delay_prepare};
constexpr std::array sport_shared_output_targets{
    CodeRange{.first = 0x1c2768, .end = 0x1c2791}, CodeRange{.first = 0x1c2791, .end = 0x1c27ba},
    CodeRange{.first = 0x1c27ba, .end = 0x1c2808}, CodeRange{.first = 0x1c2808, .end = 0x1c283f},
    CodeRange{.first = 0x1c283f, .end = 0x1c2868}, CodeRange{.first = 0x1c2868, .end = 0x1c28a6},
    CodeRange{.first = 0x1c28a6, .end = 0x1c28e7}, CodeRange{.first = 0x1c28e7, .end = 0x1c28fd},
    CodeRange{.first = 0x1c28fd, .end = 0x1c2913}, CodeRange{.first = 0x1c2913, .end = 0x1c29af},
    CodeRange{.first = 0x1c29af, .end = 0x1c2a4e}, CodeRange{.first = 0x1c2a4e, .end = 0x1c2b16},
    CodeRange{.first = 0x1c2b16, .end = 0x1c2b29}, CodeRange{.first = 0x1c3e1b, .end = 0x1c3e4e},
    CodeRange{.first = 0x1c3e8a, .end = 0x1c3edc}, CodeRange{.first = 0x1c3edc, .end = 0x1c3f48},
    CodeRange{.first = 0x1c3f48, .end = 0x1c3fc3}, CodeRange{.first = 0x1c3fc3, .end = 0x1c401c},
    CodeRange{.first = 0x1c401c, .end = 0x1c408e}, CodeRange{.first = 0x1c408e, .end = 0x1c40e0},
    CodeRange{.first = 0x1c40e0, .end = 0x1c414c}, CodeRange{.first = 0x1c414c, .end = 0x1c41c9},
    CodeRange{.first = 0x1c41c9, .end = 0x1c424c}, CodeRange{.first = 0x1c452d, .end = 0x1c4530},
    CodeRange{.first = 0x1c47b7, .end = 0x1c47d0}, CodeRange{.first = 0x1c47d0, .end = 0x1c47d1}};

constexpr auto sport_output_targets(CodeRange mix, CodeRange delay) {
  std::array<CodeRange, sport_shared_output_targets.size() + 2> targets{};
  std::ranges::copy(sport_shared_output_targets, targets.begin());
  targets[sport_shared_output_targets.size()] = mix;
  targets.back() = delay;
  return targets;
}

constexpr auto sport_transport0_output =
    sport_output_targets(sport_transport0_mix, sport_transport0_delay_process);
constexpr auto sport_transport1_output =
    sport_output_targets(sport_transport1_mix, sport_transport1_delay_process);

struct SportSection {
  CodeRange code;
  std::span<const CodeRange> targets;
  std::uint32_t set_mode{};
  std::uint32_t clear_mode{};
  bool phase_callbacks{};
  bool shaper_callbacks{};
};

constexpr SportSection
sport_section(std::uint32_t first, std::uint32_t end, std::span<const CodeRange> targets = {}) {
  return {.code = {.first = first, .end = end}, .targets = targets};
}

constexpr SportSection sport_phase_section(std::uint32_t first, std::uint32_t end) {
  return {.code = {.first = first, .end = end}, .targets = {}, .phase_callbacks = true};
}

constexpr std::array transport0_sport_body{
    SportSection{.code = {.first = 0x1c4885, .end = 0x1c499c},
                 .targets = {},
                 .set_mode = sport_handler_simd_bits},
    sport_section(0x1c499c, 0x1c4ad1),
    sport_section(0x1c4ad1, 0x1c4c06),
    sport_section(0x1c4c06, 0x1c4d3b),
    sport_section(0x1c4d3b, 0x1c4e3a),
    sport_phase_section(0x1c4e3a, 0x1c502e),
    sport_phase_section(0x1c502e, 0x1c5222),
    sport_phase_section(0x1c5222, 0x1c5416),
    sport_phase_section(0x1c5416, 0x1c5493),
    SportSection{.code = {.first = 0x1c5493, .end = 0x1c550b},
                 .targets = sport_table_callbacks,
                 .set_mode = sport_handler_simd_bits | sport_handler_alusat},
    sport_section(0x1c550b, 0x1c5589),
    sport_section(0x1c5589, 0x1c55bd, sport_phase_loop_targets),
    SportSection{.code = {.first = 0x1c55bd, .end = 0x1c56ff},
                 .targets = sport_transport0_effects,
                 .clear_mode = sport_handler_alusat},
    sport_section(0x1c56ff, 0x1c572b, {&sport_setup_callback, 1}),
    SportSection{.code = {.first = 0x1c572b, .end = 0x1c5b7e},
                 .targets = sport_transport0_output,
                 .set_mode = sport_handler_alusat,
                 .clear_mode = sport_handler_pey | sport_handler_alusat,
                 .phase_callbacks = true,
                 .shaper_callbacks = true},
    SportSection{.code = {.first = 0x1c5b7e, .end = 0x1c5b82},
                 .targets = {&visa_foreground_loop, 1},
                 .clear_mode = sport_handler_simd_bits}};
constexpr std::array transport1_sport_body{
    SportSection{.code = {.first = sport_handler_simd_start, .end = 0x1c4982},
                 .targets = {},
                 .set_mode = sport_handler_simd_bits},
    sport_section(0x1c4982, 0x1c4ab7),
    sport_section(0x1c4ab7, 0x1c4bec),
    sport_section(0x1c4bec, 0x1c4d21),
    sport_section(0x1c4d21, 0x1c4e06),
    sport_phase_section(0x1c4e06, 0x1c4efc),
    sport_phase_section(0x1c4efc, 0x1c50f0),
    sport_phase_section(0x1c50f0, 0x1c52e4),
    sport_phase_section(0x1c52e4, 0x1c54d8),
    SportSection{.code = {.first = 0x1c54d8, .end = 0x1c54ea},
                 .targets = {},
                 .set_mode = sport_handler_alusat},
    sport_section(0x1c54ea, 0x1c5550, sport_table_callbacks),
    sport_section(0x1c5550, 0x1c556a),
    sport_section(0x1c556a, 0x1c55ce),
    sport_section(0x1c55ce, 0x1c55e8),
    sport_section(0x1c55e8, 0x1c5602, sport_phase_loop_targets),
    SportSection{.code = {.first = 0x1c5602, .end = 0x1c5704},
                 .targets = sport_transport1_effects,
                 .clear_mode = sport_handler_alusat},
    sport_section(0x1c5704, 0x1c5730, {&sport_setup_callback, 1}),
    SportSection{.code = {.first = 0x1c5730, .end = 0x1c5b08},
                 .targets = sport_transport1_output,
                 .set_mode = sport_handler_alusat,
                 .phase_callbacks = true,
                 .shaper_callbacks = true},
    SportSection{.code = {.first = 0x1c5b08, .end = 0x1c5b0c},
                 .targets = {&visa_foreground_loop, 1},
                 .clear_mode = sport_handler_simd_bits}};

// A DMA continuation usually resumes inside the installed section. Index
// exact entry PCs, leaving interior instructions and callbacks unmarked.
template <const auto &Body> consteval auto section_index() {
  constexpr auto first = Body.front().code.first;
  constexpr auto last = Body.back().code.first;
  static_assert(Body.size() <= std::numeric_limits<std::uint8_t>::max());
  std::array<std::uint8_t, last - first + 1> entries{};
  for (std::size_t index = 0; index < Body.size(); ++index) {
    auto &entry = entries.at(Body[index].code.first - first);
    if (entry != 0) { throw std::logic_error("Duplicate SHARC section entry"); }
    entry = static_cast<std::uint8_t>(index + 1);
  }
  return entries;
}

struct SportProgram {
  std::span<const SportSection> body;
  std::span<const std::uint8_t> entries;

  [[nodiscard]] constexpr const SportSection *section_at(std::uint32_t address) const {
    const auto first = body.front().code.first;
    if (address < first) { return nullptr; }
    const auto offset = address - first;
    if (offset >= entries.size() || entries[offset] == 0) { return nullptr; }
    return &body[entries[offset] - 1U];
  }
};

template <const auto &Body> constexpr auto section_entries = section_index<Body>();
template <const auto &Body>
constexpr SportProgram sport_program{.body = Body, .entries = section_entries<Body>};
constexpr std::array sport_programs{sport_program<transport0_sport_body>,
                                    sport_program<transport1_sport_body>};

auto visa_application_spans(CodeRange body) {
  return std::array{CodeRange{.first = visa_second_call, .end = visa_application_call_end}, body};
}

sharc::CodeSpan code_span(const SharcMemory &memory, CodeRange range) {
  sharc::CodeSpan span{.address = range.first, .parcels = {}};
  for (auto address = range.first; address < range.end; ++address) {
    const auto word =
        memory.read({.address = address, .width = SharcWidth::wide48}, AccessKind::fetch);
    for (const unsigned int shift : {32U, 16U, 0U}) {
      span.parcels.push_back(static_cast<std::uint16_t>(word >> shift));
    }
  }
  return span;
}

void append_visa_span(const SharcMemory &memory, CodeRange range, sharc::CodeVariant &variant) {
  auto &span = variant.spans.emplace_back(
      range.first, sharc::InstructionSet::visa, std::vector<std::uint16_t>{});
  span.parcels.resize(range.end - range.first);
  memory.fetch_visa(range.first, span.parcels);
}

sharc::VariantLayout startup_layout(std::size_t word_count, bool finalizer = false) {
  sharc::VariantLayout layout{
      .regions = {{.space = sharc::MemorySpace::program,
                   .view = sharc::MemoryView::instruction,
                   .first = code_base,
                   .count = word_count,
                   .storage_id = code_storage,
                   .byte_stride = bytes_per_word,
                   .writable = false,
                   .initialized = true},
                  {.first = pmctl, .count = 1, .storage_id = io_storage, .byte_stride = 4},
                  {.first = sharc_sysctl_word,
                   .count = 1,
                   .storage_id = io_storage,
                   .byte_stride = 4,
                   .writable = finalizer},
                  {.first = sharc_spi_first_word,
                   .count = sharc_spi_word_count,
                   .storage_id = io_storage,
                   .byte_stride = 4},
                  {.view = sharc::MemoryView::short_word,
                   .first = normal_ram_end,
                   .count = short_ram_end - normal_ram_end,
                   .storage_id = io_storage,
                   .byte_stride = 2},
                  {.first = normal_ram_first,
                   .count = normal_ram_end - normal_ram_first,
                   .storage_id = io_storage,
                   .byte_stride = 4},
                  {.space = sharc::MemorySpace::program,
                   .first = normal_ram_first,
                   .count = normal_ram_end - normal_ram_first,
                   .storage_id = io_storage,
                   .byte_stride = 4}},
      .ordinary_regions = true};
  if (finalizer) {
    // The combined PX move reads three columns of live RAM after header DMA.
    layout.regions.push_back({.space = sharc::MemorySpace::program,
                              .view = sharc::MemoryView::packed_48,
                              .first = normal_ram_first,
                              .count = normal_ram_end - normal_ram_first,
                              .storage_id = io_storage,
                              .byte_stride = bytes_per_word,
                              .writable = false});
  }
  return layout;
}

sharc::VariantLayout foreground_layout(std::size_t word_count, const SharcControl &control) {
  auto layout = startup_layout(word_count, true);
  std::erase_if(layout.regions, [](const auto &region) {
    return region.first == normal_ram_first && region.view == sharc::MemoryView::normal_word;
  });
  for (auto &region : layout.regions) {
    if (region.view == sharc::MemoryView::packed_48) { region.writable = true; }
  }
  for (auto bank = normal_ram_first; bank < normal_ram_end; bank += ram_bank_size) {
    const bool extended = control.data_width(bank) == SharcWidth::extended40;
    for (const auto space : {sharc::MemorySpace::data, sharc::MemorySpace::program}) {
      layout.regions.push_back(
          {.space = space,
           .view = extended ? sharc::MemoryView::extended : sharc::MemoryView::normal_word,
           .first = bank,
           .count = ram_bank_size,
           .storage_id = io_storage,
           .byte_stride = extended ? 5U : 4U});
    }
  }
  return layout;
}

bool pmctl_access(sharc::MemorySpace space, std::uint32_t address) {
  return space == sharc::MemorySpace::data && address == pmctl;
}

bool normal_ram_address(std::uint32_t address) {
  return address >= normal_ram_first && address < normal_ram_end;
}

[[noreturn]] void fail_execution(unsigned int transport,
                                 const sharc::State &state,
                                 std::string_view detail,
                                 const std::exception_ptr &device_fault) {
  std::ostringstream message;
  message << "OS 1.36 SHARC transport " << transport << " at PC 0x" << std::hex
          << state.registers.pc << std::dec << " after " << state.progress.instructions
          << " instructions";
  if (state.has_fault && state.fault.instruction_bits != 0) {
    message << " (" << static_cast<unsigned>(state.fault.instruction_bits) << "-bit instruction)";
  }
  if (!detail.empty()) { message << ": " << detail; }
  if (device_fault) {
    try {
      std::rethrow_exception(device_fault);
    } catch (const std::exception &error) { message << ": " << error.what(); }
  }
  throw std::runtime_error(message.str());
}

std::optional<SharcAccess> startup_access(const SharcApplicationIo &application,
                                          sharc::MemorySpace space,
                                          sharc::MemoryView view,
                                          std::uint32_t address) {
  if (view == sharc::MemoryView::packed_48 && space == sharc::MemorySpace::program &&
      normal_ram_address(address)) {
    return SharcAccess{.address = address, .width = SharcWidth::wide48};
  }
  if (view == sharc::MemoryView::extended && normal_ram_address(address)) {
    return SharcAccess{.address = address, .width = SharcWidth::extended40};
  }
  if (view == sharc::MemoryView::short_word && space == sharc::MemorySpace::data &&
      address >= normal_ram_end && address < short_ram_end) {
    return SharcAccess{.address = address, .width = SharcWidth::short16};
  }
  if (view != sharc::MemoryView::normal_word) { return {}; }
  if (!normal_ram_address(address)) {
    const bool spi_port =
        address >= sharc_spi_first_word && address - sharc_spi_first_word < sharc_spi_word_count;
    if (space != sharc::MemorySpace::data || (address != pmctl && address != sharc_sysctl_word &&
                                              !spi_port && !application.mapped(address))) {
      return {};
    }
  }
  return SharcAccess{.address = address, .width = SharcWidth::normal32};
}

class CodeAliases {
public:
  void add(CodeRange range, SharcWidth width) {
    const auto first = sharc_memory_view({.address = range.first, .width = width});
    const auto last = sharc_memory_view({.address = range.end - 1, .width = width});
    if (first.bank != last.bank) { throw std::logic_error("Prepared SHARC range crosses a bank"); }
    auto &bank = banks_.at(first.bank);
    const auto end = last.cell + last.cells;
    if (bank.size() < end) { bank.resize(end); }
    std::fill(bank.begin() + first.cell, bank.begin() + end, true);
  }

  void add(std::span<const CodeRange> ranges, SharcWidth width) {
    for (const auto range : ranges) { add(range, width); }
  }

  [[nodiscard]] bool overlaps(SharcAccess access) const {
    const auto target = sharc_memory_view(access);
    const auto &bank = banks_.at(target.bank);
    if (target.cell >= bank.size()) { return false; }
    // A wide PM word can start or end in either half of a DM word.
    const auto end = std::min<std::size_t>(target.cell + target.cells, bank.size());
    for (auto cell = target.cell; cell < end; ++cell) {
      if (bank[cell]) { return true; }
    }
    return false;
  }

private:
  static constexpr auto bank_count = 4U;
  std::array<std::vector<bool>, bank_count> banks_{};
};

CodeAliases boot_code_aliases(bool visa) {
  CodeAliases aliases;
  if (visa) {
    aliases.add(visa_jump, SharcWidth::wide48);
    aliases.add(visa_spans, SharcWidth::short16);
  } else {
    aliases.add(boot_spans, SharcWidth::wide48);
    aliases.add(setup_spans, SharcWidth::wide48);
    aliases.add(stream_spans, SharcWidth::wide48);
    aliases.add(finalizer_spans, SharcWidth::wide48);
  }
  return aliases;
}

CodeAliases application_code_aliases(unsigned int transport, bool sport) {
  CodeAliases aliases;
  aliases.add(dai_vector, SharcWidth::wide48);
  aliases.add(dai_handler, SharcWidth::short16);
  if (sport) {
    aliases.add(sport_vectors.at(transport), SharcWidth::wide48);
    aliases.add(visa_foreground_loop, SharcWidth::short16);
    aliases.add(idp_block_callbacks, SharcWidth::short16);
    aliases.add(sport_handlers.at(transport), SharcWidth::short16);
    aliases.add(sport_phase_bank, SharcWidth::short16);
    aliases.add(sport_shaper_bank, SharcWidth::short16);
    const auto body = sport_programs.at(transport).body;
    aliases.add(CodeRange{.first = body.front().code.first, .end = body.back().code.end},
                SharcWidth::short16);
    for (const auto &section : body) { aliases.add(section.targets, SharcWidth::short16); }
  } else {
    aliases.add(visa_application_spans(visa_application_code.at(transport)), SharcWidth::short16);
  }
  return aliases;
}

const CodeAliases &
prepared_code_aliases(bool visa, std::optional<unsigned int> transport, bool sport) {
  if (transport) {
    if (sport) {
      static const std::array aliases{application_code_aliases(0, true),
                                      application_code_aliases(1, true)};
      return aliases.at(*transport);
    }
    static const std::array aliases{application_code_aliases(0, false),
                                    application_code_aliases(1, false)};
    return aliases.at(*transport);
  }
  static const std::array aliases{boot_code_aliases(false), boot_code_aliases(true)};
  return aliases.at(static_cast<std::size_t>(visa));
}

// Keep a single contiguous direct view per bank and bus. A prepared PM
// instruction can overlap either half of a normal word. Other ranges use
// the checked mapping, including data gaps between code sections.
CodeRange direct_words(const SharcWordBank &bank, unsigned transport) {
  const auto &code = prepared_code_aliases(false, transport, true);
  auto first = bank.first;
  CodeRange longest{.first = first, .end = first};
  for (auto word = first; word - bank.first < bank.words.size(); ++word) {
    if (code.overlaps({.address = word, .width = SharcWidth::normal32})) {
      first = word + 1;
    } else if (word + 1 - first > longest.end - longest.first) {
      longest = {.first = first, .end = word + 1};
    }
  }
  return longest;
}

void check_code_alias(SharcAccess access,
                      bool visa,
                      std::optional<unsigned int> transport,
                      bool sport) {
  if (!prepared_code_aliases(visa, transport, sport).overlaps(access)) { return; }
  std::ostringstream message;
  message << "SHARC RAM write to word 0x" << std::hex << access.address
          << " aliases prepared instructions";
  throw std::runtime_error(message.str());
}

}

std::uint64_t SharcStartup::bound_word(std::uint32_t address) const {
  std::uint64_t result{};
  const auto offset = (address - code_base) * bytes_per_word;
  for (unsigned int byte = 0; byte < bytes_per_word; ++byte) {
    result |= static_cast<std::uint64_t>(code_.at(offset + byte)) << (byte * bits_per_byte);
  }
  return result;
}

void SharcStartup::bind_word(InstructionWord word) {
  const auto offset = (word.address - code_base) * bytes_per_word;
  for (unsigned int byte = 0; byte < bytes_per_word; ++byte) {
    code_.at(offset + byte) = static_cast<std::byte>(word.value >> (byte * bits_per_byte));
  }
}

void SharcStartup::add_application_sram(sharc::VariantLayout &layout,
                                        std::optional<unsigned> stream) const {
  layout.journal_mixed_stores = stream.has_value();
  for (std::uint32_t index = 0; index < native_banks_.size(); ++index) {
    const auto &bank = native_banks_[index];
    const auto [first, end] =
        stream ? direct_words(bank, *stream)
               : CodeRange{.first = bank.first,
                           .end = bank.first + static_cast<std::uint32_t>(bank.words.size())};
    if (first == end) { continue; }
    for (const auto space : {sharc::MemorySpace::data, sharc::MemorySpace::program}) {
      auto region = std::ranges::find_if(layout.regions, [&](const auto &candidate) {
        return candidate.space == space && candidate.view == sharc::MemoryView::normal_word &&
               first >= candidate.first && end <= candidate.first + candidate.count;
      });
      if (region == layout.regions.end()) {
        throw std::logic_error("SHARC word bank lacks an application view");
      }
      auto before = *region;
      auto after = before;
      before.count = first - before.first;
      after.first = end;
      after.count = region->first + region->count - end;
      *region = {.space = space,
                 .first = first,
                 .count = end - first,
                 .storage_id = first_sram_storage + index,
                 .byte_offset = (first - bank.first) * sizeof(std::uint32_t),
                 .byte_stride = sizeof(std::uint32_t),
                 .writable = bank.writable,
                 .initialized = true,
                 .write_via_io = bank.writable && !stream};
      if (before.count != 0) { layout.regions.push_back(before); }
      if (after.count != 0) { layout.regions.push_back(after); }
    }
  }
}

sharc::RegionLayout SharcStartup::visa_layout(const sharc::CodeSpan &span,
                                              std::size_t offset) const {
  sharc::RegionLayout layout{.space = sharc::MemorySpace::program,
                             .view = sharc::MemoryView::short_instruction,
                             .first = span.address,
                             .count = span.parcels.size(),
                             .storage_id = visa_storage,
                             .byte_offset = offset,
                             .byte_stride = sizeof(std::uint16_t),
                             .writable = false,
                             .initialized = true};
  // Two consecutive VISA parcels share one initialized SRAM word. Preserve
  // odd starts and use the same storage ID as both normal-word views.
  for (std::uint32_t index = 0; index < native_banks_.size(); ++index) {
    const auto &bank = native_banks_[index];
    const auto first = bank.first * 2;
    if (span.address < first) { continue; }
    const auto start = span.address - first;
    const auto count = bank.words.size() * 2;
    if (start > count || span.parcels.size() > count - start) { continue; }
    layout.storage_id = first_sram_storage + index;
    layout.byte_offset = start * sizeof(std::uint16_t);
    break;
  }
  return layout;
}

std::vector<std::byte> SharcStartup::map_visa(sharc::CodeVariant &variant) const {
  std::vector<std::byte> packed;
  for (const auto &span : variant.spans) {
    if (span.instruction_set != sharc::InstructionSet::visa) { continue; }
    const auto layout = visa_layout(span, packed.size());
    variant.layout.regions.push_back(layout);
    if (layout.storage_id != visa_storage) { continue; }
    // Early startup and split mappings have no contiguous native bank.
    for (const auto parcel : span.parcels) {
      packed.push_back(static_cast<std::byte>(parcel));
      packed.push_back(static_cast<std::byte>(parcel >> bits_per_byte));
    }
  }
  return packed;
}

void SharcStartup::bind_memory(sharc::Core &core) {
  const sharc::Io io{.owner = this,
                     .read = read,
                     .write = [](void *owner,
                                 sharc::MemorySpace space,
                                 sharc::MemoryView view,
                                 auto address,
                                 auto value) noexcept {
                       auto &dsp = *static_cast<SharcStartup *>(owner);
                       const auto access = startup_access(dsp.application_, space, view, address);
                       if (!access || !dsp.write(space, *access, value)) { return false; }
                       if (dsp.effect_core_ != nullptr &&
                           (dsp.ram_packet_ == nullptr || address < normal_ram_first)) {
                         dsp.effect_core_->request_yield();
                       }
                       return true;
                     }};
  sharc::Memory memory{.regions = {{.storage_id = code_storage, .bytes = code_},
                                   {.storage_id = visa_storage, .bytes = visa_code_}},
                       .io = io};
  for (std::uint32_t index = 0; index < native_banks_.size(); ++index) {
    memory.regions.push_back({.storage_id = first_sram_storage + index,
                              .bytes = std::as_writable_bytes(native_banks_[index].words)});
  }
  core.set_memory(std::move(memory));
}

void SharcStartup::start(sharc::Core &core) {
  for (auto address = code_base; address < code_base + code_.size() / bytes_per_word; ++address) {
    bind_word({.address = address,
               .value = memory_.read({.address = address, .width = SharcWidth::wide48})});
  }
  const sharc::CodeVariant boot{.spans = {code_span(memory_, boot_spans[0]),
                                          code_span(memory_, boot_spans[1]),
                                          code_span(memory_, boot_spans[2])},
                                .entries = {boot_idle_successor},
                                .interrupt_vectors = {spi_interrupt},
                                .layout = startup_layout(code_.size() / bytes_per_word),
                                .owner_boundaries = {loader_entry}};
  const auto image =
      prepare_sharc({.variants = {boot}, .transitions = {}},
                    {.callbacks = {}, .mode1_context = boot_mode1, .owner_io_boundaries = true});
  bind_memory(core);
  core.reset(boot_idle_successor);
  // The VM supplies the selected boot IRQ enables at the DMA handoff.
  auto registers = core.registers();
  registers.mode1 = boot_mode1;
  registers.imask |= 1U << spi_interrupt.source;
  core.set_registers(registers);
  static_cast<void>(core.install(image, boot.id));
  core.latch_interrupt(spi_interrupt.source);
  core.interrupt(spi_interrupt);
  stage_ = Stage::boot;
}

void SharcStartup::enter_loader(sharc::Core &core) {
  const auto entry = core.state().registers.pc;
  auto next = Stage::loader;
  std::span<const CodeRange> ranges = stream_spans;
  if (entry == loader_entry) {
    next = Stage::loader_setup;
    ranges = setup_spans;
  }
  if (entry == finalizer_entry) {
    next = Stage::finalizer;
    ranges = finalizer_spans;
  }
  sharc::CodeVariant loader{
      .spans = {},
      .entries = {entry},
      .interrupt_vectors = {},
      .layout = startup_layout(code_.size() / bytes_per_word, next == Stage::finalizer),
      .owner_boundaries = {}};
  for (const auto range : ranges) { loader.spans.push_back(code_span(memory_, range)); }
  if (next == Stage::finalizer) {
    loader.interrupt_vectors.push_back(spi_interrupt);
    loader.owner_boundaries.push_back(foreground_entry);
  } else {
    loader.owner_boundaries.push_back(next == Stage::loader_setup ? stream_entry : finalizer_entry);
  }
  const auto image = prepare_sharc({.variants = {loader}, .transitions = {}},
                                   {.callbacks = {},
                                    .mode1_context = core.state().registers.mode1,
                                    .owner_io_boundaries = true});
  static_cast<void>(core.install(image, loader.id));
  stage_ = next;
}

std::uint64_t SharcStartup::enter_spi_interrupt(sharc::Core &core, unsigned int transport) {
  memory_.set_pc(core.state().registers.pc);
  const auto word = memory_.read({.address = spi_interrupt.vector, .width = SharcWidth::wide48});
  if (bound_word(spi_interrupt.vector) != word) {
    std::ostringstream message;
    message << "OS 1.36 SHARC transport " << transport << " SPI vector fetch at 0x" << std::hex
            << spi_interrupt.vector << " from PC 0x" << core.state().registers.pc
            << " differs from the installed image";
    throw std::runtime_error(message.str());
  }
  const auto previous = core.state().progress.base_cycles;
  core.interrupt(spi_interrupt);
  const auto clocks = static_cast<std::uint32_t>(core.state().progress.base_cycles - previous);
  clock_.advance({.core_cycles = clocks});
  control_.advance_internal_clocks(clocks);
  control_.advance_half_pclk(clocks);
  stage_ = Stage::finalizer_irq;
  return clocks;
}

void SharcStartup::prepare_foreground(sharc::Core &core) {
  const auto &registers = core.state().registers;
  memory_.set_pc(registers.pc);
  constexpr auto last = foreground_end - 1;
  const auto start =
      memory_.read({.address = foreground_entry, .width = SharcWidth::wide48}, AccessKind::fetch);
  const auto end = memory_.read({.address = last, .width = SharcWidth::wide48}, AccessKind::fetch);
  if (foreground_loop_ && start == bound_word(foreground_entry) && end == bound_word(last)) {
    return;
  }
  if (!foreground_loop_) {
    if (registers.loop_address_depth == 0) {
      throw std::runtime_error("SHARC foreground entry has no live arithmetic DO");
    }
    constexpr unsigned condition_shift = 24;
    const auto loop = registers.loop_address_stack.at(registers.loop_address_depth - 1);
    foreground_loop_ = {.start = foreground_entry,
                        .condition = static_cast<std::uint8_t>(loop >> condition_shift),
                        .program_store_before_fetch = true};
  }
  const sharc::CodeVariant variant{
      .spans = {code_span(memory_, {.first = foreground_entry, .end = foreground_end})},
      .entries = {foreground_entry},
      .interrupt_vectors = {},
      .layout = foreground_layout(code_.size() / bytes_per_word, control_),
      .deferred_loop = foreground_loop_,
      .owner_boundaries = {foreground_end}};
  const auto image = prepare_sharc(
      {.variants = {variant}, .transitions = {}},
      {.callbacks = {}, .mode1_context = registers.mode1, .owner_io_boundaries = true});
  bind_word({.address = foreground_entry, .value = start});
  bind_word({.address = last, .value = end});
  static_cast<void>(core.install(image, variant.id));
  stage_ = Stage::foreground;
}

void SharcStartup::prepare_dai_handler(sharc::CodeVariant &variant) {
  auto span = code_span(memory_, dai_vector);
  for (auto pc = dai_vector.first; pc < dai_vector.end; ++pc) {
    const auto index = (pc - dai_vector.first) * 3;
    const auto word = (std::uint64_t{span.parcels[index]} << 32) |
                      (std::uint64_t{span.parcels[index + 1]} << 16) | span.parcels[index + 2];
    bind_word({.address = pc, .value = word});
  }
  variant.spans.push_back(std::move(span));
  variant.interrupt_vectors.push_back(dai_interrupt);
  append_visa_span(memory_, dai_handler, variant);
}

void SharcStartup::application_boundaries(sharc::CodeImage &image,
                                          unsigned int transport,
                                          std::optional<std::uint32_t> sport_entry) const {
  auto &variant = image.variants.front();
  // On the already-bound SPORT wait image the foreground branch returns to
  // this same binding. The core can retire it in a grant until the board's
  // interrupt boundary. The vector still requires ordinary dispatch.
  auto &boundaries = variant.owner_boundaries;
  const auto scalar_entry = sport_entry == visa_application_foreground
                                ? sport_vectors.at(transport).first
                                : variant.entries.front();
  boundaries.push_back(scalar_entry);
  for (const auto &access : sharc::Core::absolute_data_accesses(image)) {
    if (application_.timed_access(access.address)) { boundaries.push_back(access.pc); }
  }
  const auto declare = [&](std::uint32_t pc) {
    if (std::ranges::any_of(variant.spans, [pc](const auto &span) {
          return span.instruction_set == sharc::InstructionSet::visa && pc >= span.address &&
                 pc - span.address < span.parcels.size();
        })) {
      boundaries.push_back(pc);
    }
  };
  if (!sport_entry) {
    declare(visa_application_foreground);
    for (const auto entry : application_mode_entries.at(transport)) { declare(entry); }
  } else {
    if (*sport_entry != visa_application_foreground) { declare(visa_application_foreground); }
    for (const auto &section : sport_programs.at(transport).body) {
      if (section.code.first != *sport_entry) { declare(section.code.first); }
    }
  }
  std::ranges::sort(boundaries);
  boundaries.erase(std::ranges::unique(boundaries).begin(), boundaries.end());
}

void SharcStartup::prepare_visa(sharc::Core &core, unsigned int transport) {
  const bool application = stage_ >= Stage::visa;
  const auto application_code = application ? visa_application_code.at(transport) : CodeRange{};
  const auto pc = core.state().registers.pc;
  memory_.set_pc(pc);
  sharc::CodeVariant variant{.spans = {},
                             .entries = {pc},
                             .interrupt_vectors = {},
                             .layout = foreground_layout(code_.size() / bytes_per_word, control_),
                             .owner_boundaries = {}};
  std::vector contexts{core.state().registers.mode1};
  if (application) {
    if constexpr (std::endian::native == std::endian::little) {
      native_banks_ = memory_.initialized_word_banks();
      std::erase_if(native_banks_, [&](const auto &bank) {
        return control_.data_width(bank.first) != SharcWidth::normal32;
      });
    }
    add_application_sram(variant.layout);
    variant.entries.push_back(visa_application_foreground);
    application_.add_layout(variant.layout, io_storage);
    prepare_dai_handler(variant);
    contexts.push_back(dai_handler_mode1);
  } else {
    variant.spans.push_back(code_span(memory_, visa_jump));
  }
  const auto ranges = application ? visa_application_spans(application_code) : visa_spans;
  for (const auto range : ranges) { append_visa_span(memory_, range, variant); }
  if (!application) { variant.owner_boundaries.push_back(visa_second_call); }
  auto parcels = map_visa(variant);
  const auto variant_id = variant.id;
  sharc::CodeImage code{.variants = {std::move(variant)}, .transitions = {}};
  if (application) { application_boundaries(code, transport, {}); }
  const auto image = prepare_sharc(
      code, {.callbacks = {}, .mode1_contexts = std::move(contexts), .owner_io_boundaries = true});
  if (!application) {
    bind_word(
        {.address = pc,
         .value = memory_.read({.address = pc, .width = SharcWidth::wide48}, AccessKind::fetch)});
  }
  visa_code_ = std::move(parcels);
  bind_memory(core);
  static_cast<void>(core.install(image, variant_id));
  if (application) { application_.bind_accesses(image.absolute_data_accesses()); }
  if (stage_ == Stage::visa) {
    const auto rates = clock_.rates();
    if (!rates.core) { throw std::runtime_error("SHARC application clocks are unsettled"); }
    application_.bind_source_clock(*rates.core);
  }
  application_transport_ = application ? std::optional{transport} : std::nullopt;
  stage_ = application ? Stage::application : Stage::visa;
}

bool SharcStartup::restore_sport_handler(sharc::Core &core, SportImageCache::Binding binding) {
  if constexpr (std::endian::native != std::endian::little) { return false; }
  const auto entry = core.state().registers.pc;
  const auto found = sport_images_.entries_.find(entry);
  if (found == sport_images_.entries_.end() || found->second.binding != binding) { return false; }
  const auto &cached = found->second;
  // The installed SRAM spans remain live across image changes. Rebuild
  // the declaration if DMA or a checked store changed the code.
  for (const auto &span : cached.variant.spans) {
    if (span.instruction_set == sharc::InstructionSet::visa) {
      const auto layout = visa_layout(span, 0);
      if (layout.storage_id == visa_storage) { return false; }
      const auto &bank = native_banks_.at(layout.storage_id - first_sram_storage);
      const auto expected = std::as_bytes(std::span(span.parcels));
      const auto live = std::as_bytes(bank.words).subspan(layout.byte_offset, expected.size());
      if (!expected.empty() && std::memcmp(live.data(), expected.data(), expected.size()) != 0) {
        return false;
      }
      continue;
    }
    auto pc = span.address;
    for (std::size_t index = 0; index < span.parcels.size(); index += 3, ++pc) {
      const auto word =
          memory_.read({.address = pc, .width = SharcWidth::wide48}, AccessKind::fetch);
      const auto expected = (std::uint64_t{span.parcels[index]} << 32) |
                            (std::uint64_t{span.parcels[index + 1]} << 16) |
                            span.parcels[index + 2];
      if (word != expected) { return false; }
      bind_word({.address = pc, .value = word});
    }
  }
  static_cast<void>(core.install(cached.image, cached.variant.id));
  application_.bind_timed_accesses(cached.timed_accesses);
  sport_entry_ = entry;
  sport_fences_ = cached.local_cycle_fences;
  return true;
}

void SharcStartup::prepare_sport_handler(sharc::Core &core,
                                         unsigned int transport,
                                         std::optional<std::uint32_t> body_end) {
  const auto sport_vector = sport_vectors.at(transport);
  const auto entry = core.state().registers.pc;
  memory_.set_pc(entry);
  const auto control = control_.snapshot();
  const SportImageCache::Binding binding{.transport = transport,
                                         .body_end = body_end,
                                         .mode = core.state().registers.mode1,
                                         .effective = control.effective,
                                         .known = control.effective_known};
  if (restore_sport_handler(core, binding)) { return; }
  sharc::CodeVariant variant{.spans = {},
                             .entries = {entry},
                             .interrupt_vectors = {},
                             .layout = foreground_layout(code_.size() / bytes_per_word, control_),
                             .owner_boundaries = {}};
  add_application_sram(variant.layout, transport);
  application_.add_layout(variant.layout, io_storage);
  const auto mode = core.state().registers.mode1;
  std::vector contexts{mode, dai_handler_mode1};
  prepare_dai_handler(variant);
  if (!body_end) {
    variant.spans.push_back(code_span(memory_, sport_vector));
    variant.interrupt_vectors.push_back(sport_interrupts.at(transport));
    contexts.push_back(sport_handler_mode1);
    append_visa_span(memory_, visa_foreground_loop, variant);
    append_visa_span(memory_, sport_handlers.at(transport), variant);
    variant.entries.push_back(idp_block_setup);
    variant.entries.push_back(idp_block_count);
    append_visa_span(memory_, idp_block_callbacks, variant);
  } else {
    const auto *section = sport_programs.at(transport).section_at(entry);
    if (section == nullptr || section->code.end != *body_end) {
      throw std::logic_error("Missing SPORT section");
    }
    append_visa_span(memory_, section->code, variant);
    if (section->set_mode != 0) { contexts.push_back(mode | section->set_mode); }
    if (section->clear_mode != 0) { contexts.push_back(mode & ~section->clear_mode); }
    if (section->phase_callbacks) {
      variant.entries.insert(
          variant.entries.end(), sport_phase_entries.begin(), sport_phase_entries.end());
      append_visa_span(memory_, sport_phase_bank, variant);
    }
    if (section->shaper_callbacks) {
      variant.entries.insert(
          variant.entries.end(), sport_shaper_entries.begin(), sport_shaper_entries.end());
      append_visa_span(memory_, sport_shaper_bank, variant);
    }
    for (const auto target : section->targets) {
      variant.entries.push_back(target.first);
      append_visa_span(memory_, target, variant);
    }
  }
  const auto next = body_end.value_or(sport_handlers.at(transport).end);
  if (sport_programs.at(transport).section_at(next) != nullptr) {
    variant.owner_boundaries.push_back(next);
  }
  if (entry != visa_application_foreground) {
    variant.owner_boundaries.push_back(visa_application_foreground);
  }
  auto parcels = map_visa(variant);
  const auto variant_id = variant.id;
  const auto image = sport_images_.get(
      std::move(variant),
      std::move(contexts),
      [this, transport, entry](sharc::CodeImage &code) {
        application_boundaries(code, transport, entry);
      },
      body_end.has_value());
  if (!body_end) {
    bind_word({.address = sport_vector.first,
               .value = memory_.read({.address = sport_vector.first, .width = SharcWidth::wide48},
                                     AccessKind::fetch)});
  }
  visa_code_ = std::move(parcels);
  bind_memory(core);
  static_cast<void>(core.install(image, variant_id));
  application_.bind_accesses(image.absolute_data_accesses());
  // The DSP's I/O map is fixed. Keep the ordered subset with its image so
  // a replacement at the same PC also replaces the access classification.
  auto &cached = sport_images_.entries_.at(entry);
  cached.timed_accesses = application_.accesses_;
  cached.binding = binding;
  sport_entry_ = entry;
  sport_fences_ = cached.local_cycle_fences;
}

bool SharcStartup::loader_active(const sharc::Core &core) const noexcept {
  return stage_ == Stage::loader && core.state().registers.pc != finalizer_entry;
}

void SharcStartup::prepare_at_pc(sharc::Core &core, unsigned int transport) {
  const auto entry = core.state().registers.pc;
  if (stage_ == Stage::reset) {
    start(core);
  } else if ((stage_ == Stage::boot && entry == loader_entry) ||
             (stage_ == Stage::loader_setup && entry == stream_entry) ||
             (stage_ == Stage::loader && entry == finalizer_entry)) {
    enter_loader(core);
  } else if ((stage_ == Stage::finalizer_irq || stage_ == Stage::foreground) &&
             entry >= foreground_entry && entry < foreground_end) {
    prepare_foreground(core);
  } else if ((stage_ == Stage::foreground && entry == foreground_end) ||
             (stage_ == Stage::visa && entry == visa_second_call) ||
             (stage_ == Stage::application && sport_entry_ == 0 &&
              std::ranges::contains(application_mode_entries.at(transport), entry))) {
    prepare_visa(core, transport);
  } else if (sport_entry_ != 0 && sport_entry_ != entry) {
    const auto *section = sport_programs.at(transport).section_at(entry);
    if (section != nullptr || entry == visa_application_foreground) {
      const auto end = section == nullptr ? std::nullopt : std::optional{section->code.end};
      prepare_sport_handler(core, transport, end);
    }
  }
}

std::uint64_t SharcStartup::service_interrupt(sharc::Core &core, unsigned int transport) {
  if (stage_ == Stage::finalizer && core.interrupt_latched(spi_interrupt.source) &&
      core.interrupt_ready(spi_interrupt)) {
    return enter_spi_interrupt(core, transport);
  }
  if (stage_ != Stage::application) { return 0; }
  if (application_.dai_low_p2_pending()) { core.latch_interrupt(dai_interrupt.source); }
  if (core.interrupt_latched(dai_interrupt.source) && !application_.instruction_pending() &&
      core.interrupt_ready(dai_interrupt)) {
    return enter_application_interrupt(core, transport, dai_interrupt, dai_vector.end);
  }
  const auto request = sport_interrupts.at(transport);
  if (!application_.sport_frame_pending(transport)) { return 0; }
  core.latch_interrupt(request.source);
  if (application_.instruction_pending()) { return 0; }
  if (sport_entry_ == 0 && core.state().registers.pc == visa_application_foreground) {
    prepare_sport_handler(core, transport);
  }
  if (!core.interrupt_latched(request.source) || !core.interrupt_ready(request)) { return 0; }
  return enter_application_interrupt(core, transport, request, sport_vectors.at(transport).end);
}

std::uint64_t SharcStartup::enter_application_interrupt(sharc::Core &core,
                                                        unsigned int transport,
                                                        sharc::InterruptRequest request,
                                                        std::uint32_t vector_end) {
  memory_.set_pc(core.state().registers.pc);
  for (auto pc = request.vector; pc < vector_end; ++pc) {
    const auto word = memory_.read({.address = pc, .width = SharcWidth::wide48}, AccessKind::fetch);
    if (word != bound_word(pc)) {
      std::ostringstream detail;
      detail << "interrupt vector fetch word 0x" << std::hex << pc
             << " differs from the prepared instruction at SHARC PC 0x"
             << core.state().registers.pc;
      throw std::runtime_error(detail.str());
    }
  }
  const auto previous = core.state().progress.base_cycles;
  core.interrupt(request);
  if (request.source == sport_interrupts.at(transport).source) {
    application_.acknowledge_sport_frame(transport);
  }
  const auto clocks = static_cast<std::uint32_t>(core.state().progress.base_cycles - previous);
  clock_.advance({.core_cycles = clocks});
  application_.advance(clocks);
  return clocks;
}

std::uint64_t SharcStartup::advance_finalizer_foreground(sharc::Core &core, Window window) {
  if (stage_ != Stage::finalizer || window.cycles < 2 || application_.has_serial_dma()) {
    return 0;
  }
  const auto clock = clock_.state();
  if ((clock.control & pll_bypass) != 0 || clock.divider_remaining != 0 ||
      clock.pll_remaining != 0 || clock.bypass_reentry_remaining != 0) {
    return 0;
  }
  const auto control = control_.snapshot();
  if (control.delayed || std::ranges::any_of(control.dma_commands, [](const auto &command) {
        return command.has_value();
      })) {
    return 0;
  }
  const auto admitted = std::min({window.cycles,
                                  core.foreground_prefix(),
                                  std::uint64_t{std::numeric_limits<std::uint32_t>::max()}});
  const auto now = core.state().progress.base_cycles;
  if (admitted < 2 || admitted > std::numeric_limits<std::uint64_t>::max() - now) { return 0; }
  memory_.set_pc(core.state().registers.pc);
  const auto result = core.run_until(now + admitted);
  if (result.has_fault || result.progress.base_cycles != admitted ||
      result.progress.instructions != admitted) {
    fail_execution(window.transport, core.state(), result.fault.detail, device_fault_);
  }
  const auto elapsed = static_cast<std::uint32_t>(admitted);
  clock_.advance({.core_cycles = elapsed});
  control_.advance_half_pclk(elapsed);
  return admitted;
}

bool SharcStartup::settled_application_core(const sharc::Core &core,
                                            unsigned int transport,
                                            bool sample_requests) const {
  const auto execution = core.state().execution;
  const bool resumable =
      execution == sharc::ExecutionState::stopped || execution == sharc::ExecutionState::yielded;
  if (stage_ != Stage::application || !resumable || core.timer_expiry_in()) { return false; }
  return interrupt_window_clear(
             core, transport, application_requests(transport), sample_requests) &&
         stable_application_io();
}

SharcStartup::InterruptSample SharcStartup::application_requests(unsigned transport) const {
  return {.dai = application_.dai_low_p2_pending(),
          .sport = application_.sport_frame_pending(transport)};
}

bool SharcStartup::interrupt_window_clear(const sharc::Core &core,
                                          unsigned transport,
                                          InterruptSample pending,
                                          bool sample_requests) {
  const bool dai_latched = core.interrupt_latched(dai_interrupt.source);
  const auto sport_request = sport_interrupts.at(transport);
  if (!sample_requests && ((pending.dai && !dai_latched) ||
                           (pending.sport && !core.interrupt_latched(sport_request.source)))) {
    return false;
  }
  // Native windows sample requests before execution and stop at changes to
  // interrupt controls or priority. A held IOP read keeps its existing latch.
  if (((dai_latched || pending.dai) && !core.interrupt_masked(dai_interrupt)) ||
      (pending.sport && !core.interrupt_masked(sport_request))) {
    return false;
  }
  return true;
}

bool SharcStartup::stable_application_io() const {
  const auto clock = clock_.state();
  if ((clock.control & pll_bypass) != 0 || clock.divider_remaining != 0 ||
      clock.pll_remaining != 0 || clock.bypass_reentry_remaining != 0) {
    return false;
  }
  const auto control = control_.snapshot();
  return !control.delayed && std::ranges::none_of(control.dma_commands, [](const auto &command) {
    return command.has_value();
  });
}

std::optional<SharcStartup::InterruptSample>
SharcStartup::native_resume_requests(const sharc::Core &core, unsigned transport) const {
  const auto &state = core.state();
  if (state.execution != sharc::ExecutionState::stopped || core.timer_expiry_in() ||
      application_.instruction_pending() || application_.timed_instruction(state.registers.pc)) {
    return std::nullopt;
  }
  const auto requests = application_requests(transport);
  if (!interrupt_window_clear(core, transport, requests, true)) { return std::nullopt; }
  return requests;
}

std::uint32_t SharcStartup::owner_window_limit(const sharc::Core &core, Window window) const {
  const bool local_read = application_.local_dma_read(core.state().registers.pc);
  if (!local_read &&
      (!application_.sport_frame_pending(window.transport) || application_.instruction_pending())) {
    return application_window_limit(core, window);
  }
  // The receiving owner samples and acknowledges its own frame interrupt.
  // Keep the link deadline even when native entry needs an interrupt check.
  const auto state = core.state().execution;
  if (stage_ != Stage::application || core.timer_expiry_in() ||
      (state != sharc::ExecutionState::stopped && state != sharc::ExecutionState::yielded) ||
      !stable_application_io() || !std::in_range<std::uint32_t>(window.cycles)) {
    return 0;
  }
  const auto clocks = static_cast<std::uint32_t>(window.cycles);
  return local_read ? clocks : application_.quiet_application_clocks(clocks);
}

std::uint32_t SharcStartup::application_window_limit(const sharc::Core &core, Window window) const {
  const auto pc = core.state().registers.pc;
  const bool sample_requests = !application_.waiting_read_at(pc);
  if (window.cycles == 0 || window.cycles > std::numeric_limits<std::uint32_t>::max() ||
      !settled_application_core(core, window.transport, sample_requests)) {
    return 0;
  }
  return application_.quiet_application_clocks(static_cast<std::uint32_t>(window.cycles));
}

SharcStartup::ReadDelivery SharcStartup::advance_held_read(const sharc::Core &core,
                                                           unsigned int transport) {
  const auto pc = core.state().registers.pc;
  if (!application_.read_pending_delivery(pc) ||
      !settled_application_core(core, transport, false)) {
    return ReadDelivery::deferred;
  }
  const auto progress = application_.before_instruction(pc);
  if (progress == SharcApplicationIo::Cycle::read_response) { return ReadDelivery::ready; }
  if (progress != SharcApplicationIo::Cycle::waiting) {
    throw std::logic_error("The held SHARC IOP read lost its pending delivery");
  }
  clock_.advance({.core_cycles = 1});
  return ReadDelivery::waiting;
}

bool SharcStartup::section_transfer(std::uint32_t pc, unsigned transport) const {
  return sport_entry_ != 0 && sport_entry_ != pc &&
         sport_programs.at(transport).section_at(pc) != nullptr;
}

namespace {
void latch_application_requests(sharc::Core &core,
                                SharcStartup::InterruptSample requests,
                                unsigned transport) {
  if (requests.dai) { core.latch_interrupt(dai_interrupt.source); }
  if (requests.sport) { core.latch_interrupt(sport_interrupts.at(transport).source); }
}
}

SharcStartup::ApplicationProgress SharcStartup::execute_private_interval(sharc::Core &core,
                                                                         Window grant) {
  const auto pc = core.state().registers.pc;
  // DMA resumption already checked the pending read, PC and interrupt mask.
  // A masked request still needs to be latched at native entry.
  if (!grant.resume_requests && application_.local_dma_read(pc)) {
    if (!application_.instruction_pending()) {
      return {.clocks = static_cast<std::uint32_t>(advance(core, grant))};
    }
    // A held read prevents interrupt entry. Latch requests that arrived
    // at the preceding DMA boundary before advancing to the response.
    latch_application_requests(core, application_requests(grant.transport), grant.transport);
    const auto elapsed = application_.advance_dma_read(static_cast<std::uint32_t>(grant.cycles));
    const bool ready = !application_.read_pending_delivery(pc);
    const auto prefix = elapsed - static_cast<unsigned int>(ready);
    clock_.advance({.core_cycles = prefix});
    if (!ready) { return {.clocks = elapsed}; }
    grant.cycles -= prefix;
    grant.delivered_read_response = true;
    const auto issued = core.state().progress.instructions;
    const auto clocks = advance(core, grant);
    return {.clocks = static_cast<std::uint32_t>(prefix + clocks),
            .instructions =
                static_cast<std::uint32_t>(core.state().progress.instructions - issued)};
  }
  const bool check_interrupt =
      !grant.resume_requests && application_.sport_frame_pending(grant.transport) &&
      !interrupt_window_clear(
          core, grant.transport, {.dai = application_.dai_low_p2_pending(), .sport = true}, true);
  // The vector transfer uses the owner's installed image and SRAM. Its
  // successor rebinds the handler inside this same publication interval.
  const bool vector_entry = sport_entry_ != 0 && pc == sport_vectors.at(grant.transport).first;
  if (!grant.control_pending && !vector_entry && !check_interrupt &&
      !section_transfer(pc, grant.transport)) {
    // The section check above keeps this PC in the installed application.
    // The foreground and startup entries have separate image transitions.
    const bool installed =
        sport_entry_ != 0 && stage_ == Stage::application && pc != visa_application_foreground;
    auto progress = execute_native(core, grant, installed);
    if (progress.clocks != 0) {
      age_application_foreground(progress.clocks - progress.aged);
      // A processor control fence requires a fresh interrupt and I/O check
      // on this owner. Only a mapped I/O instruction needs a shared deadline.
      if (progress.needs_effect && !application_.instruction_pending() &&
          (!application_.timed_instruction(core.state().registers.pc) ||
           application_.local_dma_read(core.state().registers.pc))) {
        progress.needs_effect = false;
        // Only a control fence in the same installed image can be reused.
        // Section changes and local reads need their own admission.
        const auto next = core.state().registers.pc;
        progress.control_pending = sport_entry_ != 0 && !application_.local_dma_read(next) &&
                                   !section_transfer(next, grant.transport) &&
                                   next != sport_vectors.at(grant.transport).first;
      }
      return progress;
    }
    if (!progress.needs_effect) { return progress; }
    grant.control_pending = true;
  } else {
    prepare_at_pc(core, grant.transport);
  }
  if (application_.timed_instruction(pc) || application_.instruction_pending()) {
    return {.needs_effect = true};
  }
  const auto issued = core.state().progress.instructions;
  const auto elapsed = advance(core, grant);
  return {.clocks = static_cast<std::uint32_t>(elapsed),
          .instructions = static_cast<std::uint32_t>(core.state().progress.instructions - issued)};
}

SharcStartup::ApplicationProgress SharcStartup::run_native_until(sharc::Core &core, Window grant) {
  return execute_native(core, grant, false);
}

SharcStartup::ApplicationProgress
SharcStartup::execute_native(sharc::Core &core, Window grant, bool installed) try {
  const auto start = core.state().progress.base_cycles;
  if (installed && grant.resume_requests) {
    grant.cycles = std::max(grant.cycles, std::uint64_t{grant.native_limit});
  }
  const auto clocks = grant.cycles;
  if (clocks == 0 || clocks > std::numeric_limits<std::uint32_t>::max() ||
      clocks > std::numeric_limits<std::uint64_t>::max() - start) {
    return {};
  }
  if (!installed) { prepare_at_pc(core, grant.transport); }
  const auto requests = installed && grant.resume_requests ? *grant.resume_requests
                                                           : application_requests(grant.transport);
  latch_application_requests(core, requests, grant.transport);
  device_fault_ = {};
  RamPacket packet{.core = core, .packet = {}};
  ram_packet_ = &packet;
  auto aged = std::uint32_t{};
  const auto result = [&] {
    // Constant ALUSAT and PEYEN edits cannot change the sampled IRQ levels.
    // The core keeps their Decode holds and the next owner deadline.
    constexpr auto local = sharc::OwnerIoPolicy::local_arithmetic;
    if (!installed || !sport_fences_ || !grant.resume_requests || grant.local_dma == nullptr ||
        grant.local_dma->limit <= clocks ||
        grant.local_dma->limit > std::numeric_limits<std::uint64_t>::max() - start) {
      return core.run_until_before_io(start + clocks, local);
    }
    NativeDmaGrant native{
        .owner = *this, .packet = packet, .fence = *grant.local_dma, .start = start, .fault = {}};
    const auto run = core.run_until_before_io(
        start + native.fence.limit,
        local,
        {.context = &native, .advance = deliver_local_dma, .first = start + clocks});
    if (native.fault) { std::rethrow_exception(native.fault); }
    aged = native.aged;
    return run;
  }();
  ram_packet_ = nullptr;
  const auto [instructions, elapsed] = result.progress;
  if (result.has_fault) {
    // An address fault can precede the failing instruction's first callback.
    // The last journal then belongs to an already retired instruction.
    if (packet.packet && packet.packet->base_cycle < core.state().progress.base_cycles) {
      memory_.commit_instruction();
    }
    fail_execution(grant.transport, core.state(), result.fault.detail, device_fault_);
  }
  if (instructions == 0) { return {.needs_effect = result.before_owner_io}; }
  if (instructions > elapsed || elapsed > std::numeric_limits<std::uint32_t>::max()) {
    throw std::logic_error("Invalid retirement progress in the SHARC owner loop");
  }
  if (packet.packet) { memory_.commit_instruction(); }
  if (elapsed > clocks && elapsed != aged &&
      !application_.can_age_with_quiet_serial(static_cast<std::uint32_t>(elapsed) - aged)) {
    throw std::logic_error("A SHARC refill crossed a local publication");
  }
  return {.clocks = static_cast<std::uint32_t>(elapsed),
          .instructions = static_cast<std::uint32_t>(instructions),
          .ram_packets = packet.packets,
          .aged = aged,
          .preserves_dma_schedule = true,
          .needs_effect =
              result.before_owner_io && core.state().registers.pc != visa_application_foreground};
} catch (...) {

  ram_packet_ = nullptr;
  memory_.abort_instruction();
  throw;
}

std::uint64_t SharcStartup::deliver_local_dma(void *context,
                                              std::uint64_t deadline_clock,
                                              std::uint64_t settled_clock) noexcept {
  auto &grant = *static_cast<NativeDmaGrant *>(context);
  try {
    if (deadline_clock < grant.start || settled_clock < deadline_clock) {
      throw std::logic_error("SHARC native DMA fence received inconsistent clocks");
    }
    const auto elapsed = settled_clock - grant.start;
    if (elapsed < grant.aged || elapsed > grant.fence.limit) {
      throw std::logic_error("SHARC native DMA fence left its owner grant");
    }
    if (grant.packet.packet) {
      grant.owner.memory_.commit_instruction();
      grant.packet.packet.reset();
    }
    const auto intervals = static_cast<std::uint32_t>(elapsed);
    grant.owner.age_application_foreground(intervals - grant.aged);
    grant.aged = intervals;
    const auto next =
        grant.fence.deliver(grant.fence.context,
                            {.deadline = static_cast<std::uint32_t>(deadline_clock - grant.start),
                             .settled = intervals});
    return next == 0 ? 0 : grant.start + next;
  } catch (...) {
    grant.fault = std::current_exception();
    return 0;
  }
}

bool SharcStartup::local_dma_preserves_code(SharcAccess access, AccessKind kind) const {
  if (sport_entry_ == 0 || !application_transport_ || !normal_ram_address(access.address) ||
      access.width != SharcWidth::normal32) {
    return false;
  }
  return kind == AccessKind::read ||
         !prepared_code_aliases(false, application_transport_, true).overlaps(access);
}

bool SharcStartup::prepare_ram_access(std::uint32_t address) {
  if (ram_packet_ == nullptr) { return true; }
  if (address < normal_ram_first && effect_core_ == nullptr) { return false; }
  auto &window = *ram_packet_;
  const auto packet = window.core.current_io_instruction();
  if (!packet) { throw std::logic_error("SHARC RAM access has no issuing instruction"); }
  if (window.packet == packet) { return true; }
  if (window.packet) {
    if (packet->base_cycle <= window.packet->base_cycle) {
      throw std::logic_error("SHARC RAM instruction clocks are not increasing");
    }
    memory_.next_packet(packet->pc);
  } else {
    memory_.set_pc(packet->pc);
    if (!memory_.active()) { memory_.begin_instruction(); }
  }
  window.packet = packet;
  ++window.packets;
  return true;
}

bool SharcStartup::can_age_before_serial_poll(const sharc::Core &core, Window window) const {
  if (stage_ != Stage::application || sport_entry_ != 0 || !stable_application_io() ||
      application_.instruction_pending()) {
    return false;
  }
  const auto requests = application_requests(window.transport);
  if (requests.dai || requests.sport || core.timer_output_clocks() ||
      !interrupt_window_clear(core, window.transport, requests, false) ||
      !std::in_range<std::uint32_t>(window.cycles)) {
    return false;
  }
  return application_.can_age_before_serial(static_cast<std::uint32_t>(window.cycles));
}

void SharcStartup::age_before_serial_poll(std::uint32_t clocks) {
  application_.advance(clocks);
  clock_.advance({.core_cycles = clocks});
}

void SharcStartup::age_application_foreground(std::uint32_t clocks) {
  if (!application_.advance_quiet_application(clocks)) {
    throw std::logic_error("The SHARC application left its quiet clock interval");
  }
  clock_.advance({.core_cycles = clocks});
}

sharc::RunResult
SharcStartup::run_effect(sharc::Core &core, std::uint64_t interval, bool control_pending) {
  const auto pc = core.state().registers.pc;
  if (stage_ == Stage::finalizer_irq && pc == spi_interrupt.vector) {
    // The uploaded RTI publishes the captured foreground continuation.
    constexpr std::uint64_t return_issue = 1;
    interval = std::min(interval, return_issue);
  }
  const auto now = core.state().progress.base_cycles;
  if (interval > std::numeric_limits<std::uint64_t>::max() - now) {
    throw std::overflow_error("SHARC owner deadline exceeds the guest clock");
  }
  effect_start_ = now;
  effect_core_ = &core;
  constexpr std::uint64_t control_issue = 1;
  if (control_pending) {
    interval = std::min(interval, control_issue);
  } else if (stage_ != Stage::finalizer_irq &&
             (stage_ != Stage::application || !application_.timed_instruction(pc))) {
    RamPacket packet{.core = core, .packet = {}};
    if (stage_ == Stage::boot || stage_ == Stage::loader) { ram_packet_ = &packet; }
    const auto native =
        core.run_until_before_io(now + interval, sharc::OwnerIoPolicy::local_callbacks);
    ram_packet_ = nullptr;
    if (native.has_fault && packet.packet &&
        packet.packet->base_cycle < core.state().progress.base_cycles) {
      memory_.commit_instruction();
    }
    if (!native.before_owner_io || native.progress.instructions != 0) {
      effect_core_ = nullptr;
      return native;
    }
    // The current instruction is a control publication. Admit the effect
    // before allowing another native interval to observe the new controls.
    interval = std::min(interval, control_issue);
  }
  const auto result = core.run_until(now + interval);
  effect_core_ = nullptr;
  return result;
}

std::uint64_t SharcStartup::advance(sharc::Core &core, Window window) try {
  const auto transport = window.transport;
  if (!window.delivered_read_response) {
    prepare_at_pc(core, transport);
    if (const auto clocks = service_interrupt(core, transport); clocks != 0) { return clocks; }
  }
  const bool bypassed = (clock_.state().control & pll_bypass) != 0;
  clock_access_ = false;
  device_fault_ = {};
  if (const auto elapsed = advance_finalizer_foreground(core, window); elapsed != 0) {
    return elapsed;
  }
  const auto pc = core.state().registers.pc;
  memory_.set_pc(pc);
  const auto arm_cycles_per_dsp_cycle = bypassed ? arm_cycles_per_clkin : 1U;
  auto application_io = SharcApplicationIo::Cycle::instruction;
  if (window.delivered_read_response) {
    application_io = SharcApplicationIo::Cycle::read_response;
  } else if (stage_ == Stage::application) {
    application_io = application_.before_instruction(pc);
  }
  if (application_io == SharcApplicationIo::Cycle::waiting) {
    clock_.advance({.core_cycles = 1, .clkin_cycles = bypassed ? 1U : 0U});
    if (!application_.has_serial_dma()) { control_.advance_half_pclk(1); }
    return arm_cycles_per_dsp_cycle;
  }
  memory_.begin_instruction();
  if (stage_ >= Stage::finalizer) { control_.begin_core_instruction(); }
  const auto limit = std::max(std::uint64_t{1}, window.cycles / arm_cycles_per_dsp_cycle);
  const auto result = run_effect(core, limit, window.control_pending);
  if (result.has_fault || result.progress.instructions == 0) {
    fail_execution(transport, core.state(), result.fault.detail, device_fault_);
  }
  memory_.commit_instruction();
  clock_.commit_instruction();
  if (stage_ >= Stage::finalizer) { control_.commit_core_instruction(); }
  const auto clocks = static_cast<std::uint32_t>(result.progress.base_cycles);
  if (!clock_access_) {
    clock_.advance({.core_cycles = clocks, .clkin_cycles = bypassed ? clocks : 0});
  }
  if (stage_ >= Stage::finalizer && !application_.has_serial_dma()) {
    control_.advance_half_pclk(clocks);
  }
  if (stage_ == Stage::application) {
    application_.advance(clocks - static_cast<unsigned int>(
                                      application_io == SharcApplicationIo::Cycle::read_response));
  }
  return result.progress.base_cycles * arm_cycles_per_dsp_cycle;
} catch (...) {

  ram_packet_ = nullptr;
  effect_core_ = nullptr;
  memory_.abort_instruction();
  clock_.abort_instruction();
  if (stage_ >= Stage::finalizer) { control_.abort_core_instruction(); }
  throw;
}

void SharcStartup::begin_clock_access() {
  if (clock_access_) { return; }
  if (effect_core_ != nullptr) {
    const auto packet = effect_core_->current_io_instruction();
    if (!packet || packet->base_cycle < effect_start_ ||
        packet->base_cycle - effect_start_ > std::numeric_limits<std::uint32_t>::max()) {
      throw std::logic_error("SHARC clock access has an invalid native issue timestamp");
    }
    const auto prefix = static_cast<std::uint32_t>(packet->base_cycle - effect_start_);
    const bool bypassed = (clock_.state().control & pll_bypass) != 0;
    clock_.advance({.core_cycles = prefix, .clkin_cycles = bypassed ? prefix : 0U});
  }
  clock_.begin_instruction();
  clock_access_ = true;
}

bool SharcStartup::read(void *owner,
                        sharc::MemorySpace space,
                        sharc::MemoryView view,
                        std::uint32_t address,
                        std::uint64_t &value) noexcept {
  auto &dsp = *static_cast<SharcStartup *>(owner);
  // The read-only low DM words have no device side effects or publication.
  if (space == sharc::MemorySpace::data && view == sharc::MemoryView::normal_word &&
      address < SharcApplicationIo::low_iop_zero_words) {
    value = 0;
    return true;
  }
  const bool local_ram = dsp.ram_packet_ != nullptr && address >= normal_ram_first;
  // The loader polls the read-only status of the SPI DMA channel. The
  // next serial input or DMA grant already bounds this native interval.
  constexpr auto spi_dma_status = sharc_spi_first_word + sharc_spi_word_count - 1;
  const bool stable_status = dsp.stage_ == Stage::loader && space == sharc::MemorySpace::data &&
                             view == sharc::MemoryView::normal_word && address == spi_dma_status;
  if (dsp.effect_core_ != nullptr && !local_ram && !stable_status) {
    dsp.effect_core_->request_yield();
  }
  const auto access = startup_access(dsp.application_, space, view, address);
  if (!access) { return false; }
  try {
    if (!dsp.prepare_ram_access(address)) { return false; }
    if (pmctl_access(space, address)) {
      dsp.begin_clock_access();
      value = dsp.clock_.read(clock_register);
      return true;
    }
    dsp.check_bound_data_width(*access);
    value = dsp.memory_.read(*access);
    return true;
  } catch (...) {
    dsp.device_fault_ = std::current_exception();
    return false;
  }
}

bool SharcStartup::write(sharc::MemorySpace space,
                         SharcAccess access,
                         std::uint64_t value) noexcept {
  try {
    if (!prepare_ram_access(access.address)) { return false; }
    if (pmctl_access(space, access.address)) {
      begin_clock_access();
      clock_.write(clock_register, value);
      return true;
    }
    if (stage_ != Stage::foreground && access.address >= normal_ram_first) {
      check_code_alias(access, stage_ == Stage::visa, application_transport_, sport_entry_ != 0);
    }
    check_bound_data_width(access);
    if (space == sharc::MemorySpace::data && access.address == sharc_sysctl_word) {
      check_sram_width_change(static_cast<std::uint32_t>(value));
    }
    memory_.write(access, value);
    return true;
  } catch (...) {
    device_fault_ = std::current_exception();
    return false;
  }
}

void SharcStartup::check_sram_width_change(std::uint32_t sysctl) const {
  constexpr unsigned first_width_bit = 9;
  for (const auto &bank : native_banks_) {
    const auto index = (bank.first - normal_ram_first) / ram_bank_size;
    if ((sysctl & (std::uint32_t{1} << (first_width_bit + index))) != 0) {
      throw std::runtime_error("SHARC SYSCTL write changes an installed native SRAM word width");
    }
  }
}

void SharcStartup::check_bound_data_width(SharcAccess access) const {
  if (stage_ >= Stage::foreground && normal_ram_address(access.address) &&
      (access.width == SharcWidth::normal32 || access.width == SharcWidth::extended40) &&
      access.width != control_.data_width(access.address)) {
    throw std::runtime_error("SHARC data access exceeds the installed SYSCTL width profile");
  }
}

}
