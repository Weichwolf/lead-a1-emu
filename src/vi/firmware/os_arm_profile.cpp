// SPDX-License-Identifier: GPL-3.0-only
#include "vi/firmware/os_arm_profile.hpp"

#include "host/arm_native.hpp"
#include "vi/firmware/os_arm_application_tables.hpp"

#include <algorithm>
#include <armv5/core.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <span>
#include <vector>

namespace lead_a1 {
namespace {

constexpr std::uint32_t supervisor = armv5::CompileOptions::supervisor_mode;
constexpr std::uint32_t abort = 0x17;
constexpr std::uint32_t undef = 0x1b;
constexpr std::uint32_t irq = 0x12;
constexpr std::uint32_t fiq = 0x11;
constexpr std::uint32_t system = 0x1f;
constexpr std::uint32_t cache_invalidate_return = 0xc0000014;
constexpr std::uint32_t cache_enable_return = 0xc0000024;
constexpr std::uint32_t abort_stack = 0xc0000048;
constexpr std::uint32_t undef_stack = 0xc000005c;
constexpr std::uint32_t irq_stack = 0xc0000070;
constexpr std::uint32_t fiq_stack = 0xc0000084;
constexpr std::uint32_t system_stack = 0xc0000098;
constexpr std::uint32_t stack_setup_end = 0xc00000ac;
constexpr std::uint32_t stack_return = 0xc00000a4;
constexpr std::uint32_t bss_init = 0xc0000158;
constexpr std::uint32_t runtime_entry = 0xc0000298;
constexpr std::uint32_t region_helper = 0xc0172218;
constexpr std::uint32_t ttbr_return = 0xc018bb44;
constexpr std::uint32_t domains_return = 0xc018bb4c;
constexpr std::uint32_t tlb_return = 0xc018bb54;
constexpr std::uint32_t mmu_enable_return = 0xc018bb68;
constexpr std::uint32_t table_base = 0xc076c000;
constexpr std::uint32_t icache_enable = 0x1000;
constexpr std::uint32_t firmware_mmu_control = 0x7;
constexpr std::uint32_t firmware_domains = 3;
constexpr std::uint32_t instruction_bytes = 4;
constexpr std::uint32_t irq_vector = 0xffff0018;
constexpr std::uint32_t irq_wrapper = 0xffff008c;
constexpr std::uint32_t irq_system = 0xffff00d4;
constexpr std::uint32_t irq_epilogue = 0xffff0110;
constexpr std::uint32_t irq_wrapper_end = 0xffff0128;
constexpr armv5::Registers::System::Mapping os_runtime_mapping{
    .control = os_arm0_control | icache_enable | firmware_mmu_control,
    .translation_table = table_base,
    .domains = firmware_domains};
constexpr std::uint32_t runtime_base_variant = 5;
constexpr std::uint32_t mmu_base_variant = 1024;
constexpr unsigned int runtime_group_shift = 15;
constexpr std::uint32_t runtime_group_size = 1U << runtime_group_shift;

using arm_profile::ArmRange;
using arm_profile::RuntimeJump;

constexpr auto timer_callbacks = std::to_array<ArmRange>({
    {.start = 0x80000000, .end = 0x80000004},
    {.start = 0x80001298, .end = 0x800012b8},
    {.start = 0x800013a0, .end = 0x800013a8},
    {.start = 0x80001078, .end = 0x800010d0},
    {.start = 0x800017d0, .end = 0x800017d4},
});
constexpr ArmRange timer_runtime_helper{.start = 0xc018658c, .end = 0xc01865b0};
constexpr ArmRange timer_queue_callback{.start = 0xc0159c68, .end = 0xc0159c84};
constexpr ArmRange timer_queue_trampoline{.start = 0xc01bab78, .end = 0xc01bab7c};
constexpr ArmRange timer_queue_poll{.start = 0x8000146c, .end = 0x800014c0};

// Guest address intervals observed in the independent OS 1.36 startup trace.
// The preparation input takes every instruction byte from the verified CODE section.
constexpr auto runtime_ranges = std::to_array<ArmRange>({
    {.start = 0xc0000298, .end = 0xc000029c}, {.start = 0xc00002a4, .end = 0xc00002d0},
    {.start = 0xc000419c, .end = 0xc00041bc}, {.start = 0xc0005db0, .end = 0xc0005e60},
    {.start = 0xc0006c4c, .end = 0xc0006cd8}, {.start = 0xc0006d74, .end = 0xc00071c4},
    {.start = 0xc000a694, .end = 0xc000a6a8}, {.start = 0xc000b03c, .end = 0xc000b62c},
    {.start = 0xc0015b90, .end = 0xc0015bb0}, {.start = 0xc001bf34, .end = 0xc001bf58},
    {.start = 0xc001c228, .end = 0xc001c3a4}, {.start = 0xc001d34c, .end = 0xc001d3a0},
    {.start = 0xc001d3ac, .end = 0xc001d3d0}, {.start = 0xc001d3e0, .end = 0xc001d404},
    {.start = 0xc0022c0c, .end = 0xc0022d4c}, {.start = 0xc0031af0, .end = 0xc0031b5c},
    {.start = 0xc0041d54, .end = 0xc0041d78}, {.start = 0xc00449f0, .end = 0xc0044a48},
    {.start = 0xc0044a5c, .end = 0xc0044bec}, {.start = 0xc0044c64, .end = 0xc0044e54},
    {.start = 0xc0046bbc, .end = 0xc0046d00}, {.start = 0xc010e15c, .end = 0xc010e208},
    {.start = 0xc0117460, .end = 0xc0117474}, {.start = 0xc011a9a8, .end = 0xc011ad80},
    {.start = 0xc011cbf4, .end = 0xc011cd1c}, {.start = 0xc011f1c4, .end = 0xc011f1e8},
    {.start = 0xc0123754, .end = 0xc01238b0}, {.start = 0xc0133478, .end = 0xc01334a0},
    {.start = 0xc0133680, .end = 0xc01336ac}, {.start = 0xc0135980, .end = 0xc01359e8},
    {.start = 0xc01363b0, .end = 0xc0136418}, {.start = 0xc013b058, .end = 0xc013b09c},
    {.start = 0xc013cbc4, .end = 0xc013cbe8}, {.start = 0xc0144a80, .end = 0xc0144ab4},
    {.start = 0xc0145cc0, .end = 0xc0145cd4}, {.start = 0xc0146ed8, .end = 0xc0146f14},
    {.start = 0xc01472f8, .end = 0xc014735c}, {.start = 0xc014a710, .end = 0xc014a7bc},
    {.start = 0xc014ce0c, .end = 0xc014ce1c}, {.start = 0xc014cf28, .end = 0xc014cf44},
    {.start = 0xc0150d28, .end = 0xc0150d5c}, {.start = 0xc01513dc, .end = 0xc01513f8},
    {.start = 0xc0151930, .end = 0xc0151970}, {.start = 0xc0151978, .end = 0xc0151ab0},
    {.start = 0xc01529d4, .end = 0xc0152b00}, {.start = 0xc01556a4, .end = 0xc01556c8},
    {.start = 0xc0155778, .end = 0xc015578c}, {.start = 0xc015a278, .end = 0xc015a294},
    {.start = 0xc015ad9c, .end = 0xc015adb8}, {.start = 0xc015b420, .end = 0xc015b430},
    {.start = 0xc015d130, .end = 0xc015d140}, {.start = 0xc015d3d4, .end = 0xc015d3e8},
    {.start = 0xc015d464, .end = 0xc015d488}, {.start = 0xc015e078, .end = 0xc015e094},
    {.start = 0xc0160b44, .end = 0xc0160b60}, {.start = 0xc01612e0, .end = 0xc01613b4},
    {.start = 0xc0162ec8, .end = 0xc0162ed8}, {.start = 0xc0165c78, .end = 0xc0165d5c},
    {.start = 0xc016899c, .end = 0xc01689d8}, {.start = 0xc016abb8, .end = 0xc016abd4},
    {.start = 0xc016b3d8, .end = 0xc016b3f4}, {.start = 0xc016b960, .end = 0xc016b97c},
    {.start = 0xc016c13c, .end = 0xc016c158}, {.start = 0xc016e3dc, .end = 0xc016e3e4},
    {.start = 0xc016f668, .end = 0xc016f680}, {.start = 0xc0171094, .end = 0xc01710c8},
    {.start = 0xc0171514, .end = 0xc017154c}, {.start = 0xc017218c, .end = 0xc0172190},
    {.start = 0xc0172198, .end = 0xc01721cc}, {.start = 0xc0172238, .end = 0xc0172360},
    {.start = 0xc0172970, .end = 0xc0172a3c}, {.start = 0xc0173c08, .end = 0xc0173c48},
    {.start = 0xc0187bc0, .end = 0xc0187c6c}, {.start = 0xc018aa24, .end = 0xc018aa48},
    {.start = 0xc018b45c, .end = 0xc018b4e8}, {.start = 0xc018b538, .end = 0xc018b574},
    {.start = 0xc018b58c, .end = 0xc018b5a8}, {.start = 0xc018b5c0, .end = 0xc018b66c},
    {.start = 0xc018b674, .end = 0xc018b808}, {.start = 0xc018b84c, .end = 0xc018b904},
    {.start = 0xc018bb30, .end = 0xc018bb44}, {.start = 0xc0192b6c, .end = 0xc0192ca0},
    {.start = 0xc0192cac, .end = 0xc0192cd4}, {.start = 0xc0194200, .end = 0xc0194244},
    {.start = 0xc01945d4, .end = 0xc01945e4}, {.start = 0xc0194600, .end = 0xc0194614},
    {.start = 0xc0194618, .end = 0xc0194688}, {.start = 0xc0194698, .end = 0xc01946b0},
    {.start = 0xc01946b4, .end = 0xc01946c4}, {.start = 0xc01946c8, .end = 0xc01946d4},
    {.start = 0xc01995e4, .end = 0xc0199674}, {.start = 0xc019bb18, .end = 0xc019bb84},
    {.start = 0xc019bbb8, .end = 0xc019bbf4}, {.start = 0xc019bc20, .end = 0xc019bc34},
    {.start = 0xc019bd5c, .end = 0xc019bd70}, {.start = 0xc019be80, .end = 0xc019bfa8},
    {.start = 0xc019bfe0, .end = 0xc019c030}, {.start = 0xc019c070, .end = 0xc019c098},
    {.start = 0xc019c0e4, .end = 0xc019c0f8}, {.start = 0xc019c1d0, .end = 0xc019c1ec},
    {.start = 0xc019c328, .end = 0xc019c330}, {.start = 0xc019d0b8, .end = 0xc019d0e4},
    {.start = 0xc01a0da0, .end = 0xc01a0dcc}, {.start = 0xc01a1e14, .end = 0xc01a1e5c},
    {.start = 0xc01a4a90, .end = 0xc01a4aa4}, {.start = 0xc01a4aa8, .end = 0xc01a4af0},
    {.start = 0xc01a5244, .end = 0xc01a5248}, {.start = 0xc01a54ec, .end = 0xc01a550c},
    {.start = 0xc01a5544, .end = 0xc01a554c}, {.start = 0xc01a5584, .end = 0xc01a5594},
    {.start = 0xc01a55a0, .end = 0xc01a55d0}, {.start = 0xc01a560c, .end = 0xc01a5618},
    {.start = 0xc01ba34c, .end = 0xc01ba364}, {.start = 0xc01ba380, .end = 0xc01ba3bc},
    {.start = 0xc01ba3cc, .end = 0xc01ba3e8},
});

constexpr std::size_t startup_mmu_range_count = 55;
constexpr auto mmu_ranges = std::to_array<ArmRange>({
    {.start = 0xc0005ac8, .end = 0xc0005b28},
    {.start = 0xc00065f4, .end = 0xc0006718},
    {.start = 0xc000673c, .end = 0xc0006754},
    {.start = 0xc00067f8, .end = 0xc0006988},
    {.start = 0xc0006a2c, .end = 0xc0006a94},
    {.start = 0xc0159650, .end = 0xc0159744},
    {.start = 0xc0159fd0, .end = 0xc015a004},
    {.start = 0xc0172198, .end = 0xc01721cc},
    {.start = 0xc0172390, .end = 0xc01723b0},
    {.start = 0xc017245c, .end = 0xc01724f0},
    {.start = 0xc01724f4, .end = 0xc0172500},
    {.start = 0xc0172504, .end = 0xc0172574},
    {.start = 0xc0172584, .end = 0xc017258c},
    {.start = 0xc01725c4, .end = 0xc017263c},
    {.start = 0xc0172640, .end = 0xc0172654},
    {.start = 0xc0172690, .end = 0xc01726ac},
    {.start = 0xc0172a3c, .end = 0xc0172a54},
    {.start = 0xc0172a84, .end = 0xc0172b40},
    {.start = 0xc0172b94, .end = 0xc0172d08},
    {.start = 0xc0172e10, .end = 0xc0172e24},
    {.start = 0xc0173c48, .end = 0xc0173c60},
    {.start = 0xc018bb68, .end = 0xc018bb6c},
    {.start = 0xc018bd6c, .end = 0xc018bd90},
    {.start = 0xc018bda4, .end = 0xc018be30},
    {.start = 0xc018bf00, .end = 0xc018bf34},
    {.start = 0xc018bfc8, .end = 0xc018c004},
    {.start = 0xc018c038, .end = 0xc018c050},
    {.start = 0xc018c068, .end = 0xc018c088},
    {.start = 0xc018ccb8, .end = 0xc018ccc8},
    {.start = 0xc018cce4, .end = 0xc018cd40},
    {.start = 0xc018efbc, .end = 0xc018efc8},
    {.start = 0xc018efcc, .end = 0xc018efdc},
    {.start = 0xc01908dc, .end = 0xc0190984},
    {.start = 0xc0192260, .end = 0xc019230c},
    {.start = 0xc01945d4, .end = 0xc01945e4},
    {.start = 0xc0194600, .end = 0xc0194614},
    {.start = 0xc0194618, .end = 0xc0194688},
    {.start = 0xc0194698, .end = 0xc01946b0},
    {.start = 0xc01946b4, .end = 0xc01946c4},
    {.start = 0xc01946c8, .end = 0xc01946d4},
    {.start = 0xc019bb18, .end = 0xc019bb84},
    {.start = 0xc019bbb8, .end = 0xc019bbf4},
    {.start = 0xc019bc20, .end = 0xc019bc34},
    {.start = 0xc019bd5c, .end = 0xc019bd94},
    {.start = 0xc019be80, .end = 0xc019bf24},
    {.start = 0xc019bfe0, .end = 0xc019c030},
    {.start = 0xc019c070, .end = 0xc019c098},
    {.start = 0xc019c0e4, .end = 0xc019c0f8},
    {.start = 0xc019c1d0, .end = 0xc019c1ec},
    {.start = 0xc019c328, .end = 0xc019c330},
    {.start = 0xc019d0b8, .end = 0xc019d0e4},
    {.start = 0xc01a54ec, .end = 0xc01a550c},
    {.start = 0xc01a5544, .end = 0xc01a554c},
    {.start = 0xc01a5584, .end = 0xc01a5594},
    {.start = 0xc01ba3cc, .end = 0xc01ba3e8},
    // Additional slots after the first IRQ.
    {.start = 0xc0005398, .end = 0xc0005474},
    {.start = 0xc00054fc, .end = 0xc0005570},
    {.start = 0xc00055a0, .end = 0xc0005600},
    {.start = 0xc0005ee8, .end = 0xc00065cc},
    {.start = 0xc0006754, .end = 0xc000677c},
    {.start = 0xc00071dc, .end = 0xc0007238},
    {.start = 0xc01348b8, .end = 0xc01349fc},
    {.start = 0xc0134a14, .end = 0xc0134a18},
    {.start = 0xc0134a28, .end = 0xc0134a64},
    {.start = 0xc0134b14, .end = 0xc0134b50},
    {.start = 0xc015889c, .end = 0xc01588ec},
    {.start = 0xc01588fc, .end = 0xc0158934},
    {.start = 0xc01589a0, .end = 0xc0158abc},
    {.start = 0xc0158cb4, .end = 0xc0158cd4},
    {.start = 0xc0158d00, .end = 0xc0158d08},
    {.start = 0xc0158d1c, .end = 0xc0158d30},
    {.start = 0xc0158d44, .end = 0xc0158d90},
    {.start = 0xc0158da0, .end = 0xc0158db8},
    {.start = 0xc0158dcc, .end = 0xc0158ddc},
    {.start = 0xc0158de0, .end = 0xc0158df0},
    {.start = 0xc0158dfc, .end = 0xc0158e2c},
    {.start = 0xc0158e70, .end = 0xc0158e78},
    {.start = 0xc0159344, .end = 0xc0159364},
    {.start = 0xc015958c, .end = 0xc0159594},
    {.start = 0xc0159610, .end = 0xc015963c},
    {.start = 0xc0159640, .end = 0xc015964c},
    {.start = 0xc0159744, .end = 0xc0159920},
    {.start = 0xc01599d0, .end = 0xc0159a04},
    {.start = 0xc0159f90, .end = 0xc0159f9c},
    {.start = 0xc015a004, .end = 0xc015a110},
    {.start = 0xc015a130, .end = 0xc015a148},
    {.start = 0xc015a14c, .end = 0xc015a164},
    {.start = 0xc015a168, .end = 0xc015a180},
    {.start = 0xc015a1c0, .end = 0xc015a264},
    {.start = 0xc015a354, .end = 0xc015a380},
    {.start = 0xc015a3c8, .end = 0xc015a3ec},
    {.start = 0xc015a4cc, .end = 0xc015a4e0},
    {.start = 0xc015adc0, .end = 0xc015af90},
    {.start = 0xc015afa4, .end = 0xc015b060},
    {.start = 0xc015b068, .end = 0xc015b084},
    {.start = 0xc015b098, .end = 0xc015b158},
    {.start = 0xc015b248, .end = 0xc015b250},
    {.start = 0xc015b260, .end = 0xc015b29c},
    {.start = 0xc015b7c0, .end = 0xc015b9c0},
    {.start = 0xc015f75c, .end = 0xc015f7b8},
    {.start = 0xc015f7d8, .end = 0xc015f7e0},
    {.start = 0xc015f7fc, .end = 0xc015f81c},
    {.start = 0xc015f860, .end = 0xc015f928},
    {.start = 0xc0161d78, .end = 0xc0161d90},
    {.start = 0xc016201c, .end = 0xc0162234},
    {.start = 0xc01636e8, .end = 0xc0163700},
    {.start = 0xc0163788, .end = 0xc01638c0},
    {.start = 0xc0165224, .end = 0xc016528c},
    {.start = 0xc01658c4, .end = 0xc01659c8},
    {.start = 0xc0172224, .end = 0xc017222c},
    {.start = 0xc0172d20, .end = 0xc0172e10},
    {.start = 0xc0172e24, .end = 0xc0172e2c},
    {.start = 0xc0173264, .end = 0xc01732d0},
    {.start = 0xc01733f8, .end = 0xc017348c},
    {.start = 0xc0173494, .end = 0xc0173514},
    {.start = 0xc017351c, .end = 0xc017360c},
    {.start = 0xc0173654, .end = 0xc017367c},
    {.start = 0xc01736a0, .end = 0xc01736f4},
    {.start = 0xc0173718, .end = 0xc0173788},
    {.start = 0xc0173790, .end = 0xc01737dc},
    {.start = 0xc0173944, .end = 0xc0173980},
    {.start = 0xc0173ef8, .end = 0xc0173f04},
    {.start = 0xc0173f40, .end = 0xc0173f48},
    {.start = 0xc0173f54, .end = 0xc0173f60},
    {.start = 0xc0173f6c, .end = 0xc0173f78},
    {.start = 0xc01742bc, .end = 0xc01742c8},
    {.start = 0xc01742fc, .end = 0xc0174350},
    {.start = 0xc0174384, .end = 0xc01743cc},
    {.start = 0xc017440c, .end = 0xc0174428},
    {.start = 0xc0174430, .end = 0xc0174470},
    {.start = 0xc01745c0, .end = 0xc01745d0},
    {.start = 0xc01747f8, .end = 0xc0174814},
    {.start = 0xc0174c20, .end = 0xc0174c34},
    {.start = 0xc0174c50, .end = 0xc0174c70},
    {.start = 0xc0175728, .end = 0xc0175844},
    {.start = 0xc0175848, .end = 0xc01758a0},
    {.start = 0xc01758e8, .end = 0xc01759c4},
    {.start = 0xc01759c8, .end = 0xc0175a20},
    {.start = 0xc0175a78, .end = 0xc0175b60},
    {.start = 0xc0175c14, .end = 0xc0175c30},
    {.start = 0xc0175c38, .end = 0xc0175c90},
    {.start = 0xc0175c94, .end = 0xc0175d38},
    {.start = 0xc0175e7c, .end = 0xc0175e98},
    {.start = 0xc0175f40, .end = 0xc0175f48},
    {.start = 0xc01760e8, .end = 0xc0176100},
    {.start = 0xc0176104, .end = 0xc0176140},
    {.start = 0xc0186510, .end = 0xc0186574},
    {.start = 0xc01866b8, .end = 0xc018675c},
    {.start = 0xc01867f0, .end = 0xc0186914},
    {.start = 0xc0186a1c, .end = 0xc0186a28},
    {.start = 0xc0186de0, .end = 0xc0186e4c},
    {.start = 0xc01871c0, .end = 0xc01871d4},
    {.start = 0xc01871d8, .end = 0xc01874b8},
    {.start = 0xc0187cb8, .end = 0xc0187cc8},
    {.start = 0xc0187f98, .end = 0xc0187ff8},
    {.start = 0xc0188400, .end = 0xc018849c},
    {.start = 0xc01884a4, .end = 0xc0188560},
    {.start = 0xc0188bb0, .end = 0xc0188bcc},
    {.start = 0xc0188c6c, .end = 0xc0188dc0},
    {.start = 0xc0189a54, .end = 0xc0189ae4},
    {.start = 0xc0189db4, .end = 0xc0189e10},
    {.start = 0xc018a2ec, .end = 0xc018a3bc},
    {.start = 0xc018a598, .end = 0xc018a63c},
    {.start = 0xc018bbac, .end = 0xc018bbd0},
    {.start = 0xc018bbe8, .end = 0xc018bc6c},
    {.start = 0xc018bc80, .end = 0xc018bc94},
    {.start = 0xc018bcc4, .end = 0xc018bd00},
    {.start = 0xc018c004, .end = 0xc018c020},
    {.start = 0xc018c35c, .end = 0xc018c374},
    {.start = 0xc018c3ac, .end = 0xc018c3d8},
    {.start = 0xc018c3e8, .end = 0xc018c450},
    {.start = 0xc018c474, .end = 0xc018c4a4},
    {.start = 0xc018c4d0, .end = 0xc018c504},
    {.start = 0xc018c93c, .end = 0xc018c958},
    {.start = 0xc018c998, .end = 0xc018ca78},
    {.start = 0xc018ca80, .end = 0xc018caa8},
    {.start = 0xc018cabc, .end = 0xc018cadc},
    {.start = 0xc018cb70, .end = 0xc018ccb4},
    {.start = 0xc018ce5c, .end = 0xc018ced0},
    {.start = 0xc018ced4, .end = 0xc018cfac},
    {.start = 0xc018e4dc, .end = 0xc018e580},
    {.start = 0xc018e5d4, .end = 0xc018e60c},
    {.start = 0xc018e614, .end = 0xc018e658},
    {.start = 0xc018e65c, .end = 0xc018e694},
    {.start = 0xc018e6e8, .end = 0xc018e748},
    {.start = 0xc018e788, .end = 0xc018e78c},
    {.start = 0xc018eca8, .end = 0xc018ecac},
    {.start = 0xc018eda0, .end = 0xc018edbc},
    {.start = 0xc018edc8, .end = 0xc018eddc},
    {.start = 0xc018ee64, .end = 0xc018efbc},
    {.start = 0xc0190710, .end = 0xc019077c},
    {.start = 0xc0190870, .end = 0xc0190878},
    {.start = 0xc01908cc, .end = 0xc01908d8},
    {.start = 0xc0192258, .end = 0xc019225c},
    {.start = 0xc019230c, .end = 0xc0192348},
    {.start = 0xc0192354, .end = 0xc0192374},
    {.start = 0xc01944ac, .end = 0xc01944cc},
    {.start = 0xc01944f0, .end = 0xc0194500},
    {.start = 0xc01945b0, .end = 0xc01945d4},
    {.start = 0xc01946b0, .end = 0xc01946b4},
    {.start = 0xc01946c4, .end = 0xc01946c8},
    {.start = 0xc0194854, .end = 0xc01948ec},
    {.start = 0xc0194958, .end = 0xc01949c8},
    {.start = 0xc0194d34, .end = 0xc0194d94},
    {.start = 0xc0194fcc, .end = 0xc0195008},
    {.start = 0xc0195014, .end = 0xc0195110},
    {.start = 0xc01952bc, .end = 0xc0195304},
    {.start = 0xc01953d4, .end = 0xc0195418},
    {.start = 0xc0195478, .end = 0xc01954a0},
    {.start = 0xc01954ac, .end = 0xc01954e4},
    {.start = 0xc0195920, .end = 0xc0195940},
    {.start = 0xc0195a0c, .end = 0xc0195a40},
    {.start = 0xc0195ad0, .end = 0xc0195adc},
    {.start = 0xc0195b10, .end = 0xc0195b18},
    {.start = 0xc0195b48, .end = 0xc0195b68},
    {.start = 0xc0195c18, .end = 0xc0195c60},
    {.start = 0xc0195d40, .end = 0xc0195d74},
    {.start = 0xc0196058, .end = 0xc0196060},
    {.start = 0xc0196140, .end = 0xc0196158},
    {.start = 0xc019632c, .end = 0xc0196354},
    {.start = 0xc019670c, .end = 0xc019673c},
    {.start = 0xc0196e7c, .end = 0xc0196eac},
    {.start = 0xc019b564, .end = 0xc019b5e8},
    {.start = 0xc019b614, .end = 0xc019b630},
    {.start = 0xc019b6e0, .end = 0xc019b724},
    {.start = 0xc019b980, .end = 0xc019b988},
    // The post-GPIO allocations can reuse bins created earlier in startup.
    {.start = 0xc019bb84, .end = 0xc019bbb8},
    {.start = 0xc019bbf4, .end = 0xc019bc20},
    {.start = 0xc019bc34, .end = 0xc019bca4},
    {.start = 0xc019bca4, .end = 0xc019bcac},
    {.start = 0xc019bcac, .end = 0xc019bcd0},
    {.start = 0xc019bcd0, .end = 0xc019bce8},
    {.start = 0xc019bce8, .end = 0xc019bd00},
    {.start = 0xc019bd00, .end = 0xc019bd5c},
    {.start = 0xc019bd94, .end = 0xc019bdc8},
    {.start = 0xc019bdc8, .end = 0xc019be80},
    {.start = 0xc019bf24, .end = 0xc019bfe0},
    {.start = 0xc019c030, .end = 0xc019c070},
    {.start = 0xc019c098, .end = 0xc019c0e4},
    {.start = 0xc019c0f8, .end = 0xc019c1d0},
    {.start = 0xc019c1ec, .end = 0xc019c214},
    {.start = 0xc019d404, .end = 0xc019d460},
    {.start = 0xc019d4f4, .end = 0xc019d544},
    {.start = 0xc019d588, .end = 0xc019d5a0},
    {.start = 0xc01a5248, .end = 0xc01a525c},
    {.start = 0xc01a55a0, .end = 0xc01a55d0},
    {.start = 0xc01a560c, .end = 0xc01a5618},
    {.start = 0xc01a6124, .end = 0xc01a6134},
    {.start = 0xc01ba3ec, .end = 0xc01ba408},
    // Captured ARM926 continuation through the PRU1 upload and McASP1 constructor.
    {.start = 0xc0005474, .end = 0xc00054f8},
    {.start = 0xc000677c, .end = 0xc00067a0},
    {.start = 0xc0006ba0, .end = 0xc0006c28},
    {.start = 0xc0134a64, .end = 0xc0134ad8},
    {.start = 0xc0134adc, .end = 0xc0134ae4},
    {.start = 0xc0134aec, .end = 0xc0134b14},
    {.start = 0xc0134b50, .end = 0xc0134b70},
    {.start = 0xc0134b7c, .end = 0xc0134bb8},
    {.start = 0xc0134ce0, .end = 0xc0134f74},
    {.start = 0xc01350e0, .end = 0xc0135108},
    {.start = 0xc0172140, .end = 0xc0172188},
    {.start = 0xc0173808, .end = 0xc0173938},
    {.start = 0xc0175d68, .end = 0xc0175d7c},
    {.start = 0xc0175e98, .end = 0xc0175ec4},
    {.start = 0xc0175ee4, .end = 0xc0175f18},
    {.start = 0xc0175f2c, .end = 0xc0175f40},
    {.start = 0xc018f064, .end = 0xc018f158},
    {.start = 0xc018f178, .end = 0xc018f1e0},
    {.start = 0xc018f1e0, .end = 0xc018f21c},
    {.start = 0xc01900cc, .end = 0xc0190108},
    {.start = 0xc019079c, .end = 0xc0190818},
    {.start = 0xc0190878, .end = 0xc01908cc},
    {.start = 0xc0190990, .end = 0xc01909ec},
    {.start = 0xc018bca8, .end = 0xc018bcc4},
    {.start = 0xc018c234, .end = 0xc018c278},
    {.start = 0xc018f548, .end = 0xc018f6a4},
    {.start = 0xc018f910, .end = 0xc018fd7c},
    {.start = 0xc0190370, .end = 0xc01906f4},
    {.start = 0xc00002d0, .end = 0xc00002f4},
    {.start = 0xc0005c90, .end = 0xc0005c9c},
    {.start = 0xc0005cf8, .end = 0xc0005d04},
    {.start = 0xc0005d14, .end = 0xc0005d3c},
    {.start = 0xc0005e74, .end = 0xc0005e7c},
});

// The pre-MMU runtime has many indirect returns. Smaller declared regions
// bound native dispatch size. Cross-region entries come from the same trace.
constexpr auto runtime_jumps = std::to_array<RuntimeJump>({
    {.source_group = 0xc0000000, .target = 0xc015d3d4},
    {.source_group = 0xc0000000, .target = 0xc015d464},
    {.source_group = 0xc0000000, .target = 0xc016e3dc},
    {.source_group = 0xc0000000, .target = 0xc0173c08},
    {.source_group = 0xc0000000, .target = 0xc0192b6c},
    {.source_group = 0xc0000000, .target = 0xc01a0da0},
    {.source_group = 0xc0000000, .target = 0xc01a54ec},
    {.source_group = 0xc0000000, .target = 0xc01ba3ac},
    {.source_group = 0xc0008000, .target = 0xc01ba3ac},
    {.source_group = 0xc0010000, .target = 0xc01ba3ac},
    {.source_group = 0xc0018000, .target = 0xc0022c84},
    {.source_group = 0xc0018000, .target = 0xc0022ce8},
    {.source_group = 0xc0018000, .target = 0xc0022d48},
    {.source_group = 0xc0018000, .target = 0xc01ba3ac},
    {.source_group = 0xc0020000, .target = 0xc001d34c},
    {.source_group = 0xc0020000, .target = 0xc01ba3ac},
    {.source_group = 0xc0030000, .target = 0xc001c228},
    {.source_group = 0xc0040000, .target = 0xc0194200},
    {.source_group = 0xc0040000, .target = 0xc01ba3ac},
    {.source_group = 0xc0108000, .target = 0xc01ba3ac},
    {.source_group = 0xc0110000, .target = 0xc01ba3ac},
    {.source_group = 0xc0118000, .target = 0xc0194200},
    {.source_group = 0xc0118000, .target = 0xc01ba3ac},
    {.source_group = 0xc0120000, .target = 0xc01ba3ac},
    {.source_group = 0xc0130000, .target = 0xc0194200},
    {.source_group = 0xc0130000, .target = 0xc01a54ec},
    {.source_group = 0xc0130000, .target = 0xc01ba3ac},
    {.source_group = 0xc0138000, .target = 0xc0194200},
    {.source_group = 0xc0140000, .target = 0xc0194200},
    {.source_group = 0xc0140000, .target = 0xc01ba3ac},
    {.source_group = 0xc0148000, .target = 0xc01ba3ac},
    {.source_group = 0xc0150000, .target = 0xc01ba3ac},
    {.source_group = 0xc0158000, .target = 0xc0006d90},
    {.source_group = 0xc0158000, .target = 0xc0006da0},
    {.source_group = 0xc0158000, .target = 0xc0006db4},
    {.source_group = 0xc0158000, .target = 0xc0006dc4},
    {.source_group = 0xc0158000, .target = 0xc0006ddc},
    {.source_group = 0xc0158000, .target = 0xc0006df0},
    {.source_group = 0xc0158000, .target = 0xc0006e04},
    {.source_group = 0xc0158000, .target = 0xc0006e14},
    {.source_group = 0xc0158000, .target = 0xc0006e24},
    {.source_group = 0xc0158000, .target = 0xc0006e34},
    {.source_group = 0xc0158000, .target = 0xc0006e44},
    {.source_group = 0xc0158000, .target = 0xc0006e54},
    {.source_group = 0xc0158000, .target = 0xc0006e64},
    {.source_group = 0xc0158000, .target = 0xc0006e74},
    {.source_group = 0xc0158000, .target = 0xc0006e84},
    {.source_group = 0xc0158000, .target = 0xc0006e94},
    {.source_group = 0xc0158000, .target = 0xc0006ea4},
    {.source_group = 0xc0158000, .target = 0xc0006eb4},
    {.source_group = 0xc0158000, .target = 0xc0006ecc},
    {.source_group = 0xc0158000, .target = 0xc0006edc},
    {.source_group = 0xc0158000, .target = 0xc0006eec},
    {.source_group = 0xc0158000, .target = 0xc0006efc},
    {.source_group = 0xc0158000, .target = 0xc0006f10},
    {.source_group = 0xc0158000, .target = 0xc0006f20},
    {.source_group = 0xc0158000, .target = 0xc0006f30},
    {.source_group = 0xc0158000, .target = 0xc0006f44},
    {.source_group = 0xc0158000, .target = 0xc0006f5c},
    {.source_group = 0xc0158000, .target = 0xc0006f74},
    {.source_group = 0xc0158000, .target = 0xc0006f8c},
    {.source_group = 0xc0158000, .target = 0xc0006fa4},
    {.source_group = 0xc0158000, .target = 0xc0006fbc},
    {.source_group = 0xc0158000, .target = 0xc0006fd4},
    {.source_group = 0xc0158000, .target = 0xc0006fec},
    {.source_group = 0xc0158000, .target = 0xc0007004},
    {.source_group = 0xc0158000, .target = 0xc000701c},
    {.source_group = 0xc0158000, .target = 0xc0007034},
    {.source_group = 0xc0158000, .target = 0xc000704c},
    {.source_group = 0xc0158000, .target = 0xc0007064},
    {.source_group = 0xc0158000, .target = 0xc000707c},
    {.source_group = 0xc0158000, .target = 0xc0007094},
    {.source_group = 0xc0158000, .target = 0xc00070b0},
    {.source_group = 0xc0158000, .target = 0xc00070c8},
    {.source_group = 0xc0158000, .target = 0xc00070e0},
    {.source_group = 0xc0158000, .target = 0xc00070f8},
    {.source_group = 0xc0158000, .target = 0xc0007110},
    {.source_group = 0xc0158000, .target = 0xc000712c},
    {.source_group = 0xc0158000, .target = 0xc0007144},
    {.source_group = 0xc0158000, .target = 0xc000715c},
    {.source_group = 0xc0158000, .target = 0xc0007174},
    {.source_group = 0xc0158000, .target = 0xc000718c},
    {.source_group = 0xc0158000, .target = 0xc00071a4},
    {.source_group = 0xc0158000, .target = 0xc00071bc},
    {.source_group = 0xc0158000, .target = 0xc01ba3ac},
    {.source_group = 0xc0160000, .target = 0xc01945d4},
    {.source_group = 0xc0160000, .target = 0xc01a54ec},
    {.source_group = 0xc0160000, .target = 0xc01ba3ac},
    {.source_group = 0xc0168000, .target = 0xc0006c64},
    {.source_group = 0xc0168000, .target = 0xc0006c74},
    {.source_group = 0xc0168000, .target = 0xc0006c84},
    {.source_group = 0xc0168000, .target = 0xc0006c94},
    {.source_group = 0xc0168000, .target = 0xc0006ca4},
    {.source_group = 0xc0168000, .target = 0xc0006cb4},
    {.source_group = 0xc0168000, .target = 0xc0006cc4},
    {.source_group = 0xc0168000, .target = 0xc01a5584},
    {.source_group = 0xc0168000, .target = 0xc01ba3ac},
    {.source_group = 0xc0170000, .target = 0xc018b45c},
    {.source_group = 0xc0170000, .target = 0xc018b674},
    {.source_group = 0xc0170000, .target = 0xc018bb30},
    {.source_group = 0xc0170000, .target = 0xc019d0d4},
    {.source_group = 0xc0170000, .target = 0xc01a54ec},
    {.source_group = 0xc0170000, .target = 0xc01ba390},
    {.source_group = 0xc0170000, .target = 0xc01ba3ac},
    {.source_group = 0xc0180000, .target = 0xc01ba3ac},
    {.source_group = 0xc0188000, .target = 0xc01729e4},
    {.source_group = 0xc0188000, .target = 0xc0172a00},
    {.source_group = 0xc0188000, .target = 0xc0172a18},
    {.source_group = 0xc0188000, .target = 0xc0172a30},
    {.source_group = 0xc0188000, .target = 0xc01945d4},
    {.source_group = 0xc0188000, .target = 0xc01ba3ac},
    {.source_group = 0xc0190000, .target = 0xc00041b0},
    {.source_group = 0xc0190000, .target = 0xc01359ac},
    {.source_group = 0xc0190000, .target = 0xc01359c8},
    {.source_group = 0xc0190000, .target = 0xc016131c},
    {.source_group = 0xc0190000, .target = 0xc016134c},
    {.source_group = 0xc0190000, .target = 0xc016137c},
    {.source_group = 0xc0190000, .target = 0xc01613ac},
    {.source_group = 0xc0190000, .target = 0xc018b484},
    {.source_group = 0xc0190000, .target = 0xc018b494},
    {.source_group = 0xc0190000, .target = 0xc018b4a4},
    {.source_group = 0xc0190000, .target = 0xc01995e4},
    {.source_group = 0xc0190000, .target = 0xc01a1e38},
    {.source_group = 0xc0190000, .target = 0xc01a1e54},
    {.source_group = 0xc0190000, .target = 0xc01a4aec},
    {.source_group = 0xc0190000, .target = 0xc01ba3ac},
    {.source_group = 0xc0198000, .target = 0xc0172198},
    {.source_group = 0xc0198000, .target = 0xc019423c},
    {.source_group = 0xc0198000, .target = 0xc01ba3e0},
    {.source_group = 0xc01a0000, .target = 0xc00002a4},
    {.source_group = 0xc01a0000, .target = 0xc00002b8},
    {.source_group = 0xc01a0000, .target = 0xc01363c0},
    {.source_group = 0xc01a0000, .target = 0xc01363d8},
    {.source_group = 0xc01a0000, .target = 0xc01363f0},
    {.source_group = 0xc01a0000, .target = 0xc0136408},
    {.source_group = 0xc01a0000, .target = 0xc01612f0},
    {.source_group = 0xc01a0000, .target = 0xc0161328},
    {.source_group = 0xc01a0000, .target = 0xc0161358},
    {.source_group = 0xc01a0000, .target = 0xc0161388},
    {.source_group = 0xc01a0000, .target = 0xc016f674},
    {.source_group = 0xc01a0000, .target = 0xc01729d8},
    {.source_group = 0xc01a0000, .target = 0xc0173c3c},
    {.source_group = 0xc01a0000, .target = 0xc0194200},
    {.source_group = 0xc01a0000, .target = 0xc01ba34c},
    {.source_group = 0xc01a0000, .target = 0xc01ba3ac},
    {.source_group = 0xc01a0000, .target = 0xc01ba3cc},
    {.source_group = 0xc01b8000, .target = 0xc000419c},
    {.source_group = 0xc01b8000, .target = 0xc0006c4c},
    {.source_group = 0xc01b8000, .target = 0xc0006d74},
    {.source_group = 0xc01b8000, .target = 0xc000a694},
    {.source_group = 0xc01b8000, .target = 0xc000b03c},
    {.source_group = 0xc01b8000, .target = 0xc0015b90},
    {.source_group = 0xc01b8000, .target = 0xc001bf34},
    {.source_group = 0xc01b8000, .target = 0xc0022c0c},
    {.source_group = 0xc01b8000, .target = 0xc0031af0},
    {.source_group = 0xc01b8000, .target = 0xc0041d54},
    {.source_group = 0xc01b8000, .target = 0xc00449f0},
    {.source_group = 0xc01b8000, .target = 0xc0044a5c},
    {.source_group = 0xc01b8000, .target = 0xc0044c64},
    {.source_group = 0xc01b8000, .target = 0xc0046bbc},
    {.source_group = 0xc01b8000, .target = 0xc010e15c},
    {.source_group = 0xc01b8000, .target = 0xc0117460},
    {.source_group = 0xc01b8000, .target = 0xc011a9a8},
    {.source_group = 0xc01b8000, .target = 0xc011cbf4},
    {.source_group = 0xc01b8000, .target = 0xc011f1c4},
    {.source_group = 0xc01b8000, .target = 0xc0123754},
    {.source_group = 0xc01b8000, .target = 0xc0133478},
    {.source_group = 0xc01b8000, .target = 0xc0133680},
    {.source_group = 0xc01b8000, .target = 0xc0135980},
    {.source_group = 0xc01b8000, .target = 0xc01363b0},
    {.source_group = 0xc01b8000, .target = 0xc013b058},
    {.source_group = 0xc01b8000, .target = 0xc013cbc4},
    {.source_group = 0xc01b8000, .target = 0xc0144a80},
    {.source_group = 0xc01b8000, .target = 0xc0145cc0},
    {.source_group = 0xc01b8000, .target = 0xc0146ed8},
    {.source_group = 0xc01b8000, .target = 0xc01472f8},
    {.source_group = 0xc01b8000, .target = 0xc014a710},
    {.source_group = 0xc01b8000, .target = 0xc014ce0c},
    {.source_group = 0xc01b8000, .target = 0xc014cf28},
    {.source_group = 0xc01b8000, .target = 0xc0150d28},
    {.source_group = 0xc01b8000, .target = 0xc01513dc},
    {.source_group = 0xc01b8000, .target = 0xc0151930},
    {.source_group = 0xc01b8000, .target = 0xc01529d4},
    {.source_group = 0xc01b8000, .target = 0xc01556a4},
    {.source_group = 0xc01b8000, .target = 0xc015a278},
    {.source_group = 0xc01b8000, .target = 0xc015ad9c},
    {.source_group = 0xc01b8000, .target = 0xc015b420},
    {.source_group = 0xc01b8000, .target = 0xc015d130},
    {.source_group = 0xc01b8000, .target = 0xc015e078},
    {.source_group = 0xc01b8000, .target = 0xc0160b44},
    {.source_group = 0xc01b8000, .target = 0xc01612e0},
    {.source_group = 0xc01b8000, .target = 0xc0162ec8},
    {.source_group = 0xc01b8000, .target = 0xc0165c78},
    {.source_group = 0xc01b8000, .target = 0xc016899c},
    {.source_group = 0xc01b8000, .target = 0xc016abb8},
    {.source_group = 0xc01b8000, .target = 0xc016b3d8},
    {.source_group = 0xc01b8000, .target = 0xc016b960},
    {.source_group = 0xc01b8000, .target = 0xc016c13c},
    {.source_group = 0xc01b8000, .target = 0xc016f668},
    {.source_group = 0xc01b8000, .target = 0xc0171094},
    {.source_group = 0xc01b8000, .target = 0xc0171514},
    {.source_group = 0xc01b8000, .target = 0xc017218c},
    {.source_group = 0xc01b8000, .target = 0xc0187bc0},
    {.source_group = 0xc01b8000, .target = 0xc018aa24},
    {.source_group = 0xc01b8000, .target = 0xc019bb18},
    {.source_group = 0xc01b8000, .target = 0xc01a0da8},
    {.source_group = 0xc01b8000, .target = 0xc01a1e14},
    {.source_group = 0xc01b8000, .target = 0xc01a4a90},
    {.source_group = 0xc01b8000, .target = 0xc01a5244},
    {.source_group = 0xc01b8000, .target = 0xc01a5504},
});

constexpr std::size_t startup_mmu_jump_count = 69;
constexpr auto mmu_jumps = std::to_array<RuntimeJump>({
    {.source_group = 0xc0000000, .target = 0xc0172460},
    {.source_group = 0xc0000000, .target = 0xc01724c8},
    {.source_group = 0xc0000000, .target = 0xc0172cf8},
    {.source_group = 0xc0000000, .target = 0xc01a54ec},
    {.source_group = 0xc0158000, .target = 0xc01945d4},
    {.source_group = 0xc0158000, .target = 0xc01a54ec},
    {.source_group = 0xc0158000, .target = 0xc01a5584},
    {.source_group = 0xc0170000, .target = 0xc0005ac8},
    {.source_group = 0xc0170000, .target = 0xc0005ae4},
    {.source_group = 0xc0170000, .target = 0xc0006610},
    {.source_group = 0xc0170000, .target = 0xc0006628},
    {.source_group = 0xc0170000, .target = 0xc0006644},
    {.source_group = 0xc0170000, .target = 0xc0006694},
    {.source_group = 0xc0170000, .target = 0xc00066a4},
    {.source_group = 0xc0170000, .target = 0xc00066b4},
    {.source_group = 0xc0170000, .target = 0xc00066c4},
    {.source_group = 0xc0170000, .target = 0xc00066d4},
    {.source_group = 0xc0170000, .target = 0xc00066e4},
    {.source_group = 0xc0170000, .target = 0xc00066f4},
    {.source_group = 0xc0170000, .target = 0xc0006704},
    {.source_group = 0xc0170000, .target = 0xc0159fd0},
    {.source_group = 0xc0170000, .target = 0xc018bd6c},
    {.source_group = 0xc0170000, .target = 0xc018bfc8},
    {.source_group = 0xc0170000, .target = 0xc018bfdc},
    {.source_group = 0xc0170000, .target = 0xc018bff0},
    {.source_group = 0xc0170000, .target = 0xc018c038},
    {.source_group = 0xc0170000, .target = 0xc018ccb8},
    {.source_group = 0xc0170000, .target = 0xc018cce4},
    {.source_group = 0xc0170000, .target = 0xc018efbc},
    {.source_group = 0xc0170000, .target = 0xc018efcc},
    {.source_group = 0xc0170000, .target = 0xc01908dc},
    {.source_group = 0xc0170000, .target = 0xc019d0d4},
    {.source_group = 0xc0170000, .target = 0xc01a54ec},
    {.source_group = 0xc0188000, .target = 0xc01724f4},
    {.source_group = 0xc0188000, .target = 0xc01725fc},
    {.source_group = 0xc0188000, .target = 0xc0172640},
    {.source_group = 0xc0188000, .target = 0xc0172a3c},
    {.source_group = 0xc0188000, .target = 0xc0172a44},
    {.source_group = 0xc0188000, .target = 0xc0172a4c},
    {.source_group = 0xc0188000, .target = 0xc0172bec},
    {.source_group = 0xc0188000, .target = 0xc0172bf8},
    {.source_group = 0xc0188000, .target = 0xc0172c20},
    {.source_group = 0xc0188000, .target = 0xc0172c4c},
    {.source_group = 0xc0188000, .target = 0xc0172ce4},
    {.source_group = 0xc0188000, .target = 0xc0192260},
    {.source_group = 0xc0190000, .target = 0xc01596ac},
    {.source_group = 0xc0190000, .target = 0xc01596f8},
    {.source_group = 0xc0190000, .target = 0xc0172c08},
    {.source_group = 0xc0190000, .target = 0xc018be28},
    {.source_group = 0xc0198000, .target = 0xc0172198},
    {.source_group = 0xc0198000, .target = 0xc01ba3e0},
    {.source_group = 0xc01a0000, .target = 0xc0006604},
    {.source_group = 0xc01a0000, .target = 0xc000661c},
    {.source_group = 0xc01a0000, .target = 0xc0006634},
    {.source_group = 0xc01a0000, .target = 0xc0159660},
    {.source_group = 0xc01a0000, .target = 0xc015968c},
    {.source_group = 0xc01a0000, .target = 0xc01596c0},
    {.source_group = 0xc01a0000, .target = 0xc01596d8},
    {.source_group = 0xc01a0000, .target = 0xc015970c},
    {.source_group = 0xc01a0000, .target = 0xc0159724},
    {.source_group = 0xc01a0000, .target = 0xc0172bc0},
    {.source_group = 0xc01a0000, .target = 0xc0172be4},
    {.source_group = 0xc01a0000, .target = 0xc0172c00},
    {.source_group = 0xc01a0000, .target = 0xc0172c3c},
    {.source_group = 0xc01a0000, .target = 0xc0172c68},
    {.source_group = 0xc01a0000, .target = 0xc0172e18},
    {.source_group = 0xc01a0000, .target = 0xc01ba3cc},
    {.source_group = 0xc01b8000, .target = 0xc019bb18},
    {.source_group = 0xc01b8000, .target = 0xc01a5504},
    // Additional targets after the first IRQ.
    {.source_group = 0xc0000000, .target = 0xc01348b8},
    {.source_group = 0xc0000000, .target = 0xc0134a14},
    {.source_group = 0xc0000000, .target = 0xc0134a28},
    {.source_group = 0xc0000000, .target = 0xc015b7c0},
    {.source_group = 0xc0000000, .target = 0xc015f75c},
    {.source_group = 0xc0000000, .target = 0xc0161d78},
    {.source_group = 0xc0000000, .target = 0xc01636e8},
    {.source_group = 0xc0000000, .target = 0xc0165224},
    {.source_group = 0xc0000000, .target = 0xc01658c4},
    {.source_group = 0xc0000000, .target = 0xc0172d34},
    {.source_group = 0xc0000000, .target = 0xc0173264},
    {.source_group = 0xc0000000, .target = 0xc01733f8},
    {.source_group = 0xc0000000, .target = 0xc0173494},
    {.source_group = 0xc0000000, .target = 0xc017351c},
    {.source_group = 0xc0000000, .target = 0xc01736a0},
    {.source_group = 0xc0000000, .target = 0xc0173718},
    {.source_group = 0xc0000000, .target = 0xc0173790},
    {.source_group = 0xc0000000, .target = 0xc0173944},
    {.source_group = 0xc0000000, .target = 0xc0176104},
    {.source_group = 0xc0000000, .target = 0xc018c9b8},
    {.source_group = 0xc0130000, .target = 0xc0005440},
    {.source_group = 0xc0130000, .target = 0xc000545c},
    {.source_group = 0xc0130000, .target = 0xc0172460},
    {.source_group = 0xc0130000, .target = 0xc01724c8},
    {.source_group = 0xc0130000, .target = 0xc01759c8},
    {.source_group = 0xc0130000, .target = 0xc0175f40},
    {.source_group = 0xc0130000, .target = 0xc01a54ec},
    {.source_group = 0xc0158000, .target = 0xc000553c},
    {.source_group = 0xc0158000, .target = 0xc0005548},
    {.source_group = 0xc0158000, .target = 0xc0007204},
    {.source_group = 0xc0158000, .target = 0xc016525c},
    {.source_group = 0xc0158000, .target = 0xc016527c},
    {.source_group = 0xc0158000, .target = 0xc01658f4},
    {.source_group = 0xc0158000, .target = 0xc016590c},
    {.source_group = 0xc0158000, .target = 0xc0165928},
    {.source_group = 0xc0158000, .target = 0xc016595c},
    {.source_group = 0xc0158000, .target = 0xc01659a8},
    {.source_group = 0xc0158000, .target = 0xc01659b0},
    {.source_group = 0xc0158000, .target = 0xc0172224},
    {.source_group = 0xc0158000, .target = 0xc0172228},
    {.source_group = 0xc0158000, .target = 0xc0172e24},
    {.source_group = 0xc0158000, .target = 0xc01732c4},
    {.source_group = 0xc0158000, .target = 0xc017344c},
    {.source_group = 0xc0158000, .target = 0xc017347c},
    {.source_group = 0xc0158000, .target = 0xc01736e0},
    {.source_group = 0xc0158000, .target = 0xc0173ef8},
    {.source_group = 0xc0158000, .target = 0xc01742bc},
    {.source_group = 0xc0158000, .target = 0xc017433c},
    {.source_group = 0xc0158000, .target = 0xc01743c4},
    {.source_group = 0xc0158000, .target = 0xc017440c},
    {.source_group = 0xc0158000, .target = 0xc0174414},
    {.source_group = 0xc0158000, .target = 0xc0174420},
    {.source_group = 0xc0158000, .target = 0xc0174430},
    {.source_group = 0xc0158000, .target = 0xc01747f8},
    {.source_group = 0xc0158000, .target = 0xc0175728},
    {.source_group = 0xc0158000, .target = 0xc0186510},
    {.source_group = 0xc0158000, .target = 0xc01866b8},
    {.source_group = 0xc0158000, .target = 0xc01867f0},
    {.source_group = 0xc0158000, .target = 0xc018684c},
    {.source_group = 0xc0158000, .target = 0xc0186a1c},
    {.source_group = 0xc0158000, .target = 0xc0186de0},
    {.source_group = 0xc0158000, .target = 0xc01884a4},
    {.source_group = 0xc0158000, .target = 0xc0188c98},
    {.source_group = 0xc0158000, .target = 0xc0188cc4},
    {.source_group = 0xc0158000, .target = 0xc0188db4},
    {.source_group = 0xc0158000, .target = 0xc018a2ec},
    {.source_group = 0xc0158000, .target = 0xc018a598},
    {.source_group = 0xc0158000, .target = 0xc0192260},
    {.source_group = 0xc0158000, .target = 0xc01a55a0},
    {.source_group = 0xc0158000, .target = 0xc01a560c},
    {.source_group = 0xc0160000, .target = 0xc00053c4},
    {.source_group = 0xc0160000, .target = 0xc00053f4},
    {.source_group = 0xc0160000, .target = 0xc0005400},
    {.source_group = 0xc0160000, .target = 0xc0005428},
    {.source_group = 0xc0160000, .target = 0xc00055a8},
    {.source_group = 0xc0160000, .target = 0xc00055d8},
    {.source_group = 0xc0160000, .target = 0xc0159610},
    {.source_group = 0xc0160000, .target = 0xc01599d0},
    {.source_group = 0xc0160000, .target = 0xc015b248},
    {.source_group = 0xc0160000, .target = 0xc015b260},
    {.source_group = 0xc0160000, .target = 0xc017375c},
    {.source_group = 0xc0160000, .target = 0xc01737c0},
    {.source_group = 0xc0160000, .target = 0xc01884a4},
    {.source_group = 0xc0160000, .target = 0xc01945d4},
    {.source_group = 0xc0160000, .target = 0xc01a54ec},
    {.source_group = 0xc0160000, .target = 0xc01a5584},
    {.source_group = 0xc0160000, .target = 0xc01a55a0},
    {.source_group = 0xc0160000, .target = 0xc01a560c},
    {.source_group = 0xc0170000, .target = 0xc0005398},
    {.source_group = 0xc0170000, .target = 0xc00053b0},
    {.source_group = 0xc0170000, .target = 0xc0005448},
    {.source_group = 0xc0170000, .target = 0xc0005450},
    {.source_group = 0xc0170000, .target = 0xc00054fc},
    {.source_group = 0xc0170000, .target = 0xc0005520},
    {.source_group = 0xc0170000, .target = 0xc0005530},
    {.source_group = 0xc0170000, .target = 0xc00055cc},
    {.source_group = 0xc0170000, .target = 0xc00055f4},
    {.source_group = 0xc0170000, .target = 0xc0007228},
    {.source_group = 0xc0170000, .target = 0xc01348d4},
    {.source_group = 0xc0170000, .target = 0xc01348f8},
    {.source_group = 0xc0170000, .target = 0xc0134908},
    {.source_group = 0xc0170000, .target = 0xc0134918},
    {.source_group = 0xc0170000, .target = 0xc0134928},
    {.source_group = 0xc0170000, .target = 0xc0134944},
    {.source_group = 0xc0170000, .target = 0xc0134978},
    {.source_group = 0xc0170000, .target = 0xc0134994},
    {.source_group = 0xc0170000, .target = 0xc01349c8},
    {.source_group = 0xc0170000, .target = 0xc015add0},
    {.source_group = 0xc0170000, .target = 0xc015ae6c},
    {.source_group = 0xc0170000, .target = 0xc015ae88},
    {.source_group = 0xc0170000, .target = 0xc015aea4},
    {.source_group = 0xc0170000, .target = 0xc015aec0},
    {.source_group = 0xc0170000, .target = 0xc015aedc},
    {.source_group = 0xc0170000, .target = 0xc015aef8},
    {.source_group = 0xc0170000, .target = 0xc015af4c},
    {.source_group = 0xc0170000, .target = 0xc015af68},
    {.source_group = 0xc0170000, .target = 0xc015af84},
    {.source_group = 0xc0170000, .target = 0xc015afb4},
    {.source_group = 0xc0170000, .target = 0xc015b068},
    {.source_group = 0xc0170000, .target = 0xc015b098},
    {.source_group = 0xc0170000, .target = 0xc015b104},
    {.source_group = 0xc0170000, .target = 0xc015b120},
    {.source_group = 0xc0170000, .target = 0xc015b14c},
    {.source_group = 0xc0170000, .target = 0xc015b150},
    {.source_group = 0xc0170000, .target = 0xc015b7e0},
    {.source_group = 0xc0170000, .target = 0xc015b8e8},
    {.source_group = 0xc0170000, .target = 0xc015f768},
    {.source_group = 0xc0170000, .target = 0xc015f78c},
    {.source_group = 0xc0170000, .target = 0xc015f860},
    {.source_group = 0xc0170000, .target = 0xc016201c},
    {.source_group = 0xc0170000, .target = 0xc0163788},
    {.source_group = 0xc0170000, .target = 0xc0188400},
    {.source_group = 0xc0170000, .target = 0xc018bbac},
    {.source_group = 0xc0170000, .target = 0xc018bcc4},
    {.source_group = 0xc0170000, .target = 0xc018bcd8},
    {.source_group = 0xc0170000, .target = 0xc018bcec},
    {.source_group = 0xc0170000, .target = 0xc018c004},
    {.source_group = 0xc0170000, .target = 0xc018c010},
    {.source_group = 0xc0170000, .target = 0xc018c474},
    {.source_group = 0xc0170000, .target = 0xc018c93c},
    {.source_group = 0xc0170000, .target = 0xc018ca58},
    {.source_group = 0xc0170000, .target = 0xc018cabc},
    {.source_group = 0xc0170000, .target = 0xc018cb70},
    {.source_group = 0xc0170000, .target = 0xc018ce5c},
    {.source_group = 0xc0170000, .target = 0xc018ced4},
    {.source_group = 0xc0170000, .target = 0xc018e4dc},
    {.source_group = 0xc0170000, .target = 0xc018e5d4},
    {.source_group = 0xc0170000, .target = 0xc018e614},
    {.source_group = 0xc0170000, .target = 0xc018e65c},
    {.source_group = 0xc0170000, .target = 0xc018e66c},
    {.source_group = 0xc0170000, .target = 0xc018e680},
    {.source_group = 0xc0170000, .target = 0xc018e6e8},
    {.source_group = 0xc0170000, .target = 0xc018e788},
    {.source_group = 0xc0170000, .target = 0xc018eca8},
    {.source_group = 0xc0170000, .target = 0xc0190710},
    {.source_group = 0xc0170000, .target = 0xc0190870},
    {.source_group = 0xc0170000, .target = 0xc01908cc},
    {.source_group = 0xc0170000, .target = 0xc01a5584},
    {.source_group = 0xc0180000, .target = 0xc015a018},
    {.source_group = 0xc0180000, .target = 0xc015a030},
    {.source_group = 0xc0180000, .target = 0xc015a04c},
    {.source_group = 0xc0180000, .target = 0xc015a064},
    {.source_group = 0xc0180000, .target = 0xc015a07c},
    {.source_group = 0xc0180000, .target = 0xc015a094},
    {.source_group = 0xc0180000, .target = 0xc015a0ac},
    {.source_group = 0xc0180000, .target = 0xc015a0c4},
    {.source_group = 0xc0180000, .target = 0xc015a0d8},
    {.source_group = 0xc0180000, .target = 0xc015a0e4},
    {.source_group = 0xc0180000, .target = 0xc015a0f0},
    {.source_group = 0xc0180000, .target = 0xc015a0fc},
    {.source_group = 0xc0180000, .target = 0xc015a108},
    {.source_group = 0xc0180000, .target = 0xc015a374},
    {.source_group = 0xc0180000, .target = 0xc015b0f8},
    {.source_group = 0xc0180000, .target = 0xc0194854},
    {.source_group = 0xc0180000, .target = 0xc0194958},
    {.source_group = 0xc0180000, .target = 0xc01a54ec},
    {.source_group = 0xc0188000, .target = 0xc0005ee8},
    {.source_group = 0xc0188000, .target = 0xc015a354},
    {.source_group = 0xc0188000, .target = 0xc015a3c8},
    {.source_group = 0xc0188000, .target = 0xc015a4cc},
    {.source_group = 0xc0188000, .target = 0xc015ade8},
    {.source_group = 0xc0188000, .target = 0xc015ae08},
    {.source_group = 0xc0188000, .target = 0xc015ae2c},
    {.source_group = 0xc0188000, .target = 0xc015ae50},
    {.source_group = 0xc0188000, .target = 0xc015af14},
    {.source_group = 0xc0188000, .target = 0xc015af30},
    {.source_group = 0xc0188000, .target = 0xc015afcc},
    {.source_group = 0xc0188000, .target = 0xc015afdc},
    {.source_group = 0xc0188000, .target = 0xc015aff0},
    {.source_group = 0xc0188000, .target = 0xc015b004},
    {.source_group = 0xc0188000, .target = 0xc015b018},
    {.source_group = 0xc0188000, .target = 0xc015b02c},
    {.source_group = 0xc0188000, .target = 0xc015b040},
    {.source_group = 0xc0188000, .target = 0xc015b054},
    {.source_group = 0xc0188000, .target = 0xc015b0c0},
    {.source_group = 0xc0188000, .target = 0xc015b0e4},
    {.source_group = 0xc0188000, .target = 0xc015b118},
    {.source_group = 0xc0188000, .target = 0xc015b134},
    {.source_group = 0xc0188000, .target = 0xc015b148},
    {.source_group = 0xc0188000, .target = 0xc015b290},
    {.source_group = 0xc0188000, .target = 0xc0165284},
    {.source_group = 0xc0188000, .target = 0xc01659b8},
    {.source_group = 0xc0188000, .target = 0xc0172d48},
    {.source_group = 0xc0188000, .target = 0xc0172d58},
    {.source_group = 0xc0188000, .target = 0xc0172d78},
    {.source_group = 0xc0188000, .target = 0xc0172d98},
    {.source_group = 0xc0188000, .target = 0xc017328c},
    {.source_group = 0xc0188000, .target = 0xc0173418},
    {.source_group = 0xc0188000, .target = 0xc01734d0},
    {.source_group = 0xc0188000, .target = 0xc017350c},
    {.source_group = 0xc0188000, .target = 0xc017355c},
    {.source_group = 0xc0188000, .target = 0xc0173780},
    {.source_group = 0xc0188000, .target = 0xc0174450},
    {.source_group = 0xc0188000, .target = 0xc017480c},
    {.source_group = 0xc0188000, .target = 0xc0174c2c},
    {.source_group = 0xc0188000, .target = 0xc0175890},
    {.source_group = 0xc0188000, .target = 0xc0192258},
    {.source_group = 0xc0188000, .target = 0xc0192354},
    {.source_group = 0xc0188000, .target = 0xc01945d4},
    {.source_group = 0xc0188000, .target = 0xc01a54ec},
    {.source_group = 0xc0188000, .target = 0xc01a5584},
    {.source_group = 0xc0188000, .target = 0xc01a6124},
    {.source_group = 0xc0190000, .target = 0xc0134b28},
    {.source_group = 0xc0190000, .target = 0xc0134b44},
    {.source_group = 0xc0190000, .target = 0xc0159744},
    {.source_group = 0xc0190000, .target = 0xc0159790},
    {.source_group = 0xc0190000, .target = 0xc01597dc},
    {.source_group = 0xc0190000, .target = 0xc0159828},
    {.source_group = 0xc0190000, .target = 0xc0159874},
    {.source_group = 0xc0190000, .target = 0xc01598c0},
    {.source_group = 0xc0190000, .target = 0xc0159910},
    {.source_group = 0xc0190000, .target = 0xc015b86c},
    {.source_group = 0xc0190000, .target = 0xc015b96c},
    {.source_group = 0xc0190000, .target = 0xc015b980},
    {.source_group = 0xc0190000, .target = 0xc015b990},
    {.source_group = 0xc0190000, .target = 0xc015f8d0},
    {.source_group = 0xc0190000, .target = 0xc0162098},
    {.source_group = 0xc0190000, .target = 0xc01620d4},
    {.source_group = 0xc0190000, .target = 0xc016210c},
    {.source_group = 0xc0190000, .target = 0xc01621d0},
    {.source_group = 0xc0190000, .target = 0xc0165984},
    {.source_group = 0xc0190000, .target = 0xc0173960},
    {.source_group = 0xc0190000, .target = 0xc0175e8c},
    {.source_group = 0xc0190000, .target = 0xc0187310},
    {.source_group = 0xc0190000, .target = 0xc018737c},
    {.source_group = 0xc0190000, .target = 0xc01873e8},
    {.source_group = 0xc0190000, .target = 0xc0187454},
    {.source_group = 0xc0190000, .target = 0xc0187fc8},
    {.source_group = 0xc0190000, .target = 0xc0187fdc},
    {.source_group = 0xc0190000, .target = 0xc0187ff0},
    {.source_group = 0xc0190000, .target = 0xc0189aa4},
    {.source_group = 0xc0190000, .target = 0xc0189ac4},
    {.source_group = 0xc0190000, .target = 0xc0189e08},
    {.source_group = 0xc0190000, .target = 0xc018bc00},
    {.source_group = 0xc0190000, .target = 0xc018bc10},
    {.source_group = 0xc0190000, .target = 0xc018cb9c},
    {.source_group = 0xc0190000, .target = 0xc018cbb4},
    {.source_group = 0xc0190000, .target = 0xc018ccb0},
    {.source_group = 0xc0190000, .target = 0xc019b980},
    {.source_group = 0xc0190000, .target = 0xc019d404},
    {.source_group = 0xc0190000, .target = 0xc019d500},
    {.source_group = 0xc0198000, .target = 0xc01944ac},
    {.source_group = 0xc0198000, .target = 0xc0194fe8},
    {.source_group = 0xc0198000, .target = 0xc01952d4},
    {.source_group = 0xc0198000, .target = 0xc0196150},
    {.source_group = 0xc0198000, .target = 0xc01ba400},
    {.source_group = 0xc01a0000, .target = 0xc00053e0},
    {.source_group = 0xc01a0000, .target = 0xc0005418},
    {.source_group = 0xc01a0000, .target = 0xc0005464},
    {.source_group = 0xc01a0000, .target = 0xc0005554},
    {.source_group = 0xc01a0000, .target = 0xc01348c8},
    {.source_group = 0xc01a0000, .target = 0xc0134a40},
    {.source_group = 0xc01a0000, .target = 0xc01589b0},
    {.source_group = 0xc01a0000, .target = 0xc01589e8},
    {.source_group = 0xc01a0000, .target = 0xc0158a8c},
    {.source_group = 0xc01a0000, .target = 0xc0158d64},
    {.source_group = 0xc01a0000, .target = 0xc0159758},
    {.source_group = 0xc01a0000, .target = 0xc0159770},
    {.source_group = 0xc01a0000, .target = 0xc01597a4},
    {.source_group = 0xc01a0000, .target = 0xc01597bc},
    {.source_group = 0xc01a0000, .target = 0xc01597f0},
    {.source_group = 0xc01a0000, .target = 0xc0159808},
    {.source_group = 0xc01a0000, .target = 0xc015983c},
    {.source_group = 0xc01a0000, .target = 0xc0159854},
    {.source_group = 0xc01a0000, .target = 0xc0159888},
    {.source_group = 0xc01a0000, .target = 0xc01598a0},
    {.source_group = 0xc01a0000, .target = 0xc01598d4},
    {.source_group = 0xc01a0000, .target = 0xc01598f0},
    {.source_group = 0xc01a0000, .target = 0xc01599e4},
    {.source_group = 0xc01a0000, .target = 0xc015a00c},
    {.source_group = 0xc01a0000, .target = 0xc015a024},
    {.source_group = 0xc01a0000, .target = 0xc015a03c},
    {.source_group = 0xc01a0000, .target = 0xc015a058},
    {.source_group = 0xc01a0000, .target = 0xc015a070},
    {.source_group = 0xc01a0000, .target = 0xc015a088},
    {.source_group = 0xc01a0000, .target = 0xc015a0a0},
    {.source_group = 0xc01a0000, .target = 0xc015a0b8},
    {.source_group = 0xc01a0000, .target = 0xc015a0cc},
    {.source_group = 0xc01a0000, .target = 0xc015a1ec},
    {.source_group = 0xc01a0000, .target = 0xc015a22c},
    {.source_group = 0xc01a0000, .target = 0xc015a260},
    {.source_group = 0xc01a0000, .target = 0xc015b0b4},
    {.source_group = 0xc01a0000, .target = 0xc015b284},
    {.source_group = 0xc01a0000, .target = 0xc015b89c},
    {.source_group = 0xc01a0000, .target = 0xc015b8ac},
    {.source_group = 0xc01a0000, .target = 0xc015b914},
    {.source_group = 0xc01a0000, .target = 0xc015f878},
    {.source_group = 0xc01a0000, .target = 0xc015f8c0},
    {.source_group = 0xc01a0000, .target = 0xc015f8d8},
    {.source_group = 0xc01a0000, .target = 0xc0162068},
    {.source_group = 0xc01a0000, .target = 0xc016207c},
    {.source_group = 0xc01a0000, .target = 0xc01620a4},
    {.source_group = 0xc01a0000, .target = 0xc01620b8},
    {.source_group = 0xc01a0000, .target = 0xc01620e0},
    {.source_group = 0xc01a0000, .target = 0xc01620f0},
    {.source_group = 0xc01a0000, .target = 0xc0162118},
    {.source_group = 0xc01a0000, .target = 0xc016212c},
    {.source_group = 0xc01a0000, .target = 0xc01621fc},
    {.source_group = 0xc01a0000, .target = 0xc0162220},
    {.source_group = 0xc01a0000, .target = 0xc01637a8},
    {.source_group = 0xc01a0000, .target = 0xc01637e0},
    {.source_group = 0xc01a0000, .target = 0xc01637f0},
    {.source_group = 0xc01a0000, .target = 0xc016387c},
    {.source_group = 0xc01a0000, .target = 0xc017327c},
    {.source_group = 0xc01a0000, .target = 0xc0173298},
    {.source_group = 0xc01a0000, .target = 0xc01732b0},
    {.source_group = 0xc01a0000, .target = 0xc0173410},
    {.source_group = 0xc01a0000, .target = 0xc0173434},
    {.source_group = 0xc01a0000, .target = 0xc017346c},
    {.source_group = 0xc01a0000, .target = 0xc01734d8},
    {.source_group = 0xc01a0000, .target = 0xc0173500},
    {.source_group = 0xc01a0000, .target = 0xc0173568},
    {.source_group = 0xc01a0000, .target = 0xc017357c},
    {.source_group = 0xc01a0000, .target = 0xc01735a4},
    {.source_group = 0xc01a0000, .target = 0xc01735b8},
    {.source_group = 0xc01a0000, .target = 0xc01735ec},
    {.source_group = 0xc01a0000, .target = 0xc017365c},
    {.source_group = 0xc01a0000, .target = 0xc01736c0},
    {.source_group = 0xc01a0000, .target = 0xc0173738},
    {.source_group = 0xc01a0000, .target = 0xc017374c},
    {.source_group = 0xc01a0000, .target = 0xc0173770},
    {.source_group = 0xc01a0000, .target = 0xc01737b0},
    {.source_group = 0xc01a0000, .target = 0xc0173954},
    {.source_group = 0xc01a0000, .target = 0xc017396c},
    {.source_group = 0xc01a0000, .target = 0xc017590c},
    {.source_group = 0xc01a0000, .target = 0xc0186e04},
    {.source_group = 0xc01a0000, .target = 0xc0186e1c},
    {.source_group = 0xc01a0000, .target = 0xc0186e34},
    {.source_group = 0xc01a0000, .target = 0xc01884c0},
    {.source_group = 0xc01a0000, .target = 0xc0188550},
    {.source_group = 0xc01a0000, .target = 0xc0188cdc},
    {.source_group = 0xc01a0000, .target = 0xc0189a94},
    {.source_group = 0xc01a0000, .target = 0xc0189ab4},
    {.source_group = 0xc01a0000, .target = 0xc0189df8},
    {.source_group = 0xc01a0000, .target = 0xc018a300},
    {.source_group = 0xc01a0000, .target = 0xc018a31c},
    {.source_group = 0xc01a0000, .target = 0xc018a33c},
    {.source_group = 0xc01a0000, .target = 0xc018a358},
    {.source_group = 0xc01a0000, .target = 0xc018a398},
    {.source_group = 0xc01a0000, .target = 0xc018a5b0},
    {.source_group = 0xc01a0000, .target = 0xc018a5c4},
    {.source_group = 0xc01a0000, .target = 0xc018a5e0},
    {.source_group = 0xc01a0000, .target = 0xc018a5fc},
    {.source_group = 0xc01a0000, .target = 0xc01ba3ec},
    {.source_group = 0xc01b8000, .target = 0xc019b564},
    {.source_group = 0xc01b8000, .target = 0xc01a5254},
    // Cross-group entries observed in the same PRU1 continuation.
    {.source_group = 0xc0000000, .target = 0xc0134adc},
    {.source_group = 0xc0000000, .target = 0xc0134aec},
    {.source_group = 0xc0000000, .target = 0xc0134af4},
    {.source_group = 0xc0000000, .target = 0xc0134afc},
    {.source_group = 0xc0000000, .target = 0xc0172154},
    {.source_group = 0xc0000000, .target = 0xc0173808},
    {.source_group = 0xc0130000, .target = 0xc0005474},
    {.source_group = 0xc0130000, .target = 0xc00054b0},
    {.source_group = 0xc0130000, .target = 0xc00054c0},
    {.source_group = 0xc0130000, .target = 0xc00054c8},
    {.source_group = 0xc0130000, .target = 0xc0172140},
    {.source_group = 0xc0130000, .target = 0xc0175e98},
    {.source_group = 0xc0130000, .target = 0xc0175ea0},
    {.source_group = 0xc0130000, .target = 0xc0175ea8},
    {.source_group = 0xc0130000, .target = 0xc01945d4},
    {.source_group = 0xc0130000, .target = 0xc01a5584},
    {.source_group = 0xc0170000, .target = 0xc000548c},
    {.source_group = 0xc0170000, .target = 0xc0134a8c},
    {.source_group = 0xc0170000, .target = 0xc0134aac},
    {.source_group = 0xc0170000, .target = 0xc018f064},
    {.source_group = 0xc0170000, .target = 0xc01900cc},
    {.source_group = 0xc0170000, .target = 0xc019079c},
    {.source_group = 0xc0170000, .target = 0xc0190878},
    {.source_group = 0xc0170000, .target = 0xc0190990},
    {.source_group = 0xc0170000, .target = 0xc01909c4},
    {.source_group = 0xc0170000, .target = 0xc01909d4},
    {.source_group = 0xc0188000, .target = 0xc0173824},
    {.source_group = 0xc0190000, .target = 0xc0005484},
    {.source_group = 0xc0190000, .target = 0xc0134b88},
    {.source_group = 0xc0190000, .target = 0xc0134b98},
    {.source_group = 0xc0190000, .target = 0xc0134ba8},
    {.source_group = 0xc0190000, .target = 0xc0134d48},
    {.source_group = 0xc0190000, .target = 0xc0134f6c},
    {.source_group = 0xc0190000, .target = 0xc0175f14},
    {.source_group = 0xc0190000, .target = 0xc0175f3c},
    {.source_group = 0xc01a0000, .target = 0xc0134a68},
    {.source_group = 0xc01a0000, .target = 0xc0134d0c},
    {.source_group = 0xc01a0000, .target = 0xc0134d78},
    {.source_group = 0xc01a0000, .target = 0xc0134d90},
    {.source_group = 0xc01a0000, .target = 0xc0134dec},
    {.source_group = 0xc01a0000, .target = 0xc0134e1c},
    {.source_group = 0xc01a0000, .target = 0xc0134e4c},
    {.source_group = 0xc01a0000, .target = 0xc0134e84},
    {.source_group = 0xc01a0000, .target = 0xc0134eb8},
    {.source_group = 0xc01a0000, .target = 0xc0134eec},
    {.source_group = 0xc01a0000, .target = 0xc0134f24},
    {.source_group = 0xc01a0000, .target = 0xc0173880},
    {.source_group = 0xc0170000, .target = 0xc018f0b0},
    {.source_group = 0xc0190000, .target = 0xc017388c},
    {.source_group = 0xc0188000, .target = 0xc01738ac},
    {.source_group = 0xc01a0000, .target = 0xc01738d4},
    {.source_group = 0xc01a0000, .target = 0xc01738fc},
    {.source_group = 0xc01a0000, .target = 0xc017391c},
    {.source_group = 0xc0170000, .target = 0xc00054d8},
    {.source_group = 0xc0000000, .target = 0xc015a130},
    {.source_group = 0xc0000000, .target = 0xc015a14c},
    {.source_group = 0xc0180000, .target = 0xc0006bc0},
    {.source_group = 0xc0180000, .target = 0xc0006bd8},
    {.source_group = 0xc0180000, .target = 0xc0006be4},
    {.source_group = 0xc0180000, .target = 0xc0006bf0},
    {.source_group = 0xc0180000, .target = 0xc0006bfc},
    {.source_group = 0xc0180000, .target = 0xc0006c18},
    {.source_group = 0xc0180000, .target = 0xc0006c24},
    {.source_group = 0xc0180000, .target = 0xc00054f0},
    {.source_group = 0xc0190000, .target = 0xc018f14c},
    {.source_group = 0xc01a0000, .target = 0xc0173898},
    {.source_group = 0xc0000000, .target = 0xc0172dac},
    {.source_group = 0xc0000000, .target = 0xc018fa04},
    {.source_group = 0xc0170000, .target = 0xc018bca8},
    {.source_group = 0xc0170000, .target = 0xc018c234},
    {.source_group = 0xc0170000, .target = 0xc018f910},
    {.source_group = 0xc0188000, .target = 0xc0190370},
    {.source_group = 0xc0190000, .target = 0xc018f5c4},
    {.source_group = 0xc0190000, .target = 0xc018f634},
    {.source_group = 0xc0190000, .target = 0xc01724f4},
    {.source_group = 0xc0190000, .target = 0xc01725fc},
    {.source_group = 0xc0190000, .target = 0xc0172640},
    {.source_group = 0xc0170000, .target = 0xc01905ec},
    {.source_group = 0xc0170000, .target = 0xc0190604},
    {.source_group = 0xc0170000, .target = 0xc019061c},
    {.source_group = 0xc0170000, .target = 0xc0190634},
    {.source_group = 0xc0170000, .target = 0xc0190648},
    {.source_group = 0xc0170000, .target = 0xc0190658},
    {.source_group = 0xc0170000, .target = 0xc0190678},
    {.source_group = 0xc0170000, .target = 0xc0190688},
    {.source_group = 0xc0170000, .target = 0xc01906e0},
    {.source_group = 0xc0170000, .target = 0xc01906f0},
    {.source_group = 0xc0188000, .target = 0xc0172dcc},
    {.source_group = 0xc0188000, .target = 0xc0172de0},
    {.source_group = 0xc0188000, .target = 0xc0172df0},
    {.source_group = 0xc0188000, .target = 0xc0172e04},
    {.source_group = 0xc0170000, .target = 0xc00002d0},
    {.source_group = 0xc0000000, .target = 0xc0005d14},
    {.source_group = 0xc0000000, .target = 0xc0005d1c},
    {.source_group = 0xc0000000, .target = 0xc0005d24},
    {.source_group = 0xc0000000, .target = 0xc0005d2c},
});

struct RuntimePartition {
  std::uint32_t base;
  std::uint32_t entry;
  std::span<const ArmRange> ranges;
  std::span<const RuntimeJump> jumps;

  [[nodiscard]] constexpr std::uint32_t variant(std::uint32_t address) const {
    return base + ((address - os_code_base) >> runtime_group_shift);
  }
};

constexpr RuntimePartition pre_mmu{.base = runtime_base_variant,
                                   .entry = runtime_entry,
                                   .ranges = runtime_ranges,
                                   .jumps = runtime_jumps};
// The first eligible IRQ replaces the startup image with the complete runtime
// image. Both use the same variant IDs before and after that installation.
constexpr RuntimePartition startup_mmu{
    .base = mmu_base_variant,
    .entry = mmu_enable_return,
    .ranges = std::span(mmu_ranges).first<startup_mmu_range_count>(),
    .jumps = std::span(mmu_jumps).first<startup_mmu_jump_count>()};
constexpr RuntimePartition post_mmu{
    .base = mmu_base_variant, .entry = mmu_enable_return, .ranges = mmu_ranges, .jumps = mmu_jumps};
constexpr RuntimePartition a1r_startup_mmu{
    .base = mmu_base_variant,
    .entry = mmu_enable_return,
    .ranges =
        std::span(arm_profile::a1r_mmu_ranges).first<arm_profile::a1r_startup_mmu_range_count>(),
    .jumps =
        std::span(arm_profile::a1r_mmu_jumps).first<arm_profile::a1r_startup_mmu_jump_count>()};
constexpr RuntimePartition a1r_post_mmu{.base = mmu_base_variant,
                                        .entry = mmu_enable_return,
                                        .ranges = arm_profile::a1r_mmu_ranges,
                                        .jumps = arm_profile::a1r_mmu_jumps};

struct RuntimeGroup {
  std::vector<armv5::CodeSpan> spans;
  std::vector<std::uint32_t> entries;
};

armv5::CodeSpan span(std::span<const std::byte> code,
                     ArmRange range,
                     const std::uint32_t &mode,
                     std::uint32_t base = os_code_base) {
  return {.address = range.start,
          .bytes = code.subspan(range.start - base, range.end - range.start),
          .processor_modes = std::span(&mode, 1)};
}

std::array<armv5::CodeSpan, 8> stack_and_bss(std::span<const std::byte> code) {
  return {span(code, {.start = cache_enable_return, .end = abort_stack}, supervisor),
          span(code, {.start = abort_stack, .end = undef_stack}, abort),
          span(code, {.start = undef_stack, .end = irq_stack}, undef),
          span(code, {.start = irq_stack, .end = fiq_stack}, irq),
          span(code, {.start = fiq_stack, .end = system_stack}, fiq),
          span(code, {.start = system_stack, .end = stack_setup_end}, system),
          span(code, {.start = bss_init, .end = runtime_entry}, system),
          span(code, {.start = region_helper, .end = region_helper + instruction_bytes}, system)};
}

void add_runtime_ranges(std::map<std::uint32_t, RuntimeGroup> &groups,
                        std::span<const std::byte> code,
                        const RuntimePartition &partition,
                        std::span<const ArmRange> ranges) {
  for (const auto range : ranges) {
    auto start = range.start;
    while (start < range.end) {
      const auto group_end = (start & ~(runtime_group_size - 1U)) + runtime_group_size;
      const auto end = std::min(range.end, group_end);
      groups[partition.variant(start)].spans.push_back(
          span(code, {.start = start, .end = end}, system));
      start = end;
    }
  }
}

std::map<std::uint32_t, RuntimeGroup> runtime_groups(std::span<const std::byte> code,
                                                     const RuntimePartition &partition) {
  std::map<std::uint32_t, RuntimeGroup> groups;
  add_runtime_ranges(groups, code, partition, partition.ranges);
  return groups;
}

void add_runtime_jumps(std::map<std::uint32_t, RuntimeGroup> &groups,
                       const RuntimePartition &partition,
                       std::vector<armv5::CodeTransition> &transitions) {
  groups.at(partition.variant(partition.entry)).entries.push_back(partition.entry);
  for (const auto jump : partition.jumps) {
    const auto destination = partition.variant(jump.target);
    groups.at(destination).entries.push_back(jump.target);
    transitions.push_back({.source_variant = partition.variant(jump.source_group),
                           .destination_variant = destination,
                           .address = jump.target});
  }
  for (auto &[id, group] : groups) {
    std::ranges::sort(group.entries);
    const auto duplicates = std::ranges::unique(group.entries);
    group.entries.erase(duplicates.begin(), duplicates.end());
  }
}

std::uint32_t add_irq_dispatch(std::map<std::uint32_t, RuntimeGroup> &groups,
                               const RuntimePartition &partition,
                               std::vector<armv5::CodeTransition> &transitions,
                               std::uint32_t dispatch) {
  const auto handler = partition.variant(dispatch);
  auto &entries = groups.at(handler).entries;
  if (std::ranges::find(entries, dispatch) == entries.end()) { entries.push_back(dispatch); }
  for (const auto &[id, group] : groups) {
    if (id == handler || std::ranges::any_of(transitions, [id, dispatch](const auto &edge) {
          return edge.source_variant == id && edge.address == dispatch;
        })) {
      continue;
    }
    transitions.push_back(
        {.source_variant = id, .destination_variant = handler, .address = dispatch});
  }
  return handler;
}

void add_panel_interrupt(std::map<std::uint32_t, RuntimeGroup> &groups,
                         const RuntimePartition &partition,
                         std::vector<armv5::CodeTransition> &transitions) {
  // The interrupt handler crosses into the original I2C0 driver from any running region.
  const auto handler = add_irq_dispatch(groups, partition, transitions, 0xc018c2d4);

  // Retain the panel delay's software returns. The core resumes an interrupted
  // instruction in its saved region on architectural IRQ return.
  std::set<std::uint32_t> returns;
  for (const auto &edge : transitions) {
    if (edge.source_variant == handler) { returns.insert(edge.address); }
  }
  constexpr ArmRange panel_delay{.start = 0xc0005eec, .end = 0xc00065cc};
  const auto destination = partition.variant(panel_delay.start);
  for (auto pc = panel_delay.start; pc < panel_delay.end; pc += instruction_bytes) {
    if (destination == handler || !returns.insert(pc).second) { continue; }
    groups.at(destination).entries.push_back(pc);
    transitions.push_back(
        {.source_variant = handler, .destination_variant = destination, .address = pc});
  }
}

void add_contact_scan_callback(std::map<std::uint32_t, RuntimeGroup> &groups,
                               const RuntimePartition &partition,
                               std::span<const std::byte> shared,
                               std::vector<armv5::CodeTransition> &transitions) {
  constexpr ArmRange callback{.start = 0x80000030, .end = 0x8000019c};
  constexpr std::uint32_t return_address = 0x80000054;
  const auto entry_variant = partition.variant(0xc0190000);
  const auto return_variant = partition.variant(0xc018ba38);
  // The timer dispatcher sees the registered SRAM entry from any runtime region.
  for (const auto &[id, group] : groups) {
    if (id != entry_variant) {
      transitions.push_back(
          {.source_variant = id, .destination_variant = entry_variant, .address = callback.start});
    }
  }
  for (const auto id : {entry_variant, return_variant}) {
    auto &group = groups.at(id);
    const auto start = id == entry_variant ? callback.start : return_address;
    group.spans.push_back(
        span(shared, {.start = start, .end = callback.end}, system, os_arm_shared_base));
    for (const auto range : arm_profile::a1r_contact_scan_veneers) {
      group.spans.push_back(span(shared, range, system, os_arm_shared_base));
    }
    group.entries.push_back(start);
    std::ranges::sort(group.entries);
  }
}

void add_delay_update_dispatch(const RuntimePartition &partition,
                               std::uint32_t callback_region,
                               const auto &transfer) {
  constexpr auto delay_update_callback = 0xc00801ecU;
  constexpr auto apply_delay_update = 0xc007fd58U;
  constexpr auto deferred_callback_return = 0xc0001594U;
  const auto delay_callback_region = partition.variant(delay_update_callback);
  // The deferred callback transfers to the timing update and shares the foreground return.
  const auto apply_delay_region = partition.variant(apply_delay_update);
  transfer(callback_region, delay_callback_region, delay_update_callback);
  transfer(delay_callback_region, apply_delay_region, apply_delay_update);
  transfer(apply_delay_region, callback_region, deferred_callback_return);
  constexpr auto transition_delay_taps = 0xc007fc00U;
  constexpr auto matching_taps_return = 0xc007fd88U;
  constexpr auto ping_pong_taps_return = 0xc007fdf0U;
  constexpr auto feedback_writer = 0xc00801f0U;
  constexpr auto get_delay_processor = 0xc0134cd0U;
  constexpr auto dispatch_delay_group = 0xc0134f84U;
  constexpr auto busy_delay = 0xc0005ee8U;
  const auto command_region = partition.variant(0xc0089c24U);
  const auto dispatch_region = partition.variant(dispatch_delay_group);
  const auto taps_region = partition.variant(transition_delay_taps);
  transfer(apply_delay_region, taps_region, transition_delay_taps);
  transfer(taps_region, apply_delay_region, matching_taps_return);
  transfer(taps_region, apply_delay_region, ping_pong_taps_return);
  // The DSP feedback writer also returns to the timing update through a tail call.
  const auto feedback_region = partition.variant(feedback_writer);
  transfer(feedback_region, apply_delay_region, matching_taps_return);
  transfer(feedback_region, apply_delay_region, ping_pong_taps_return);
  transfer(taps_region, partition.variant(busy_delay), busy_delay);
  transfer(command_region, dispatch_region, get_delay_processor);
  transfer(command_region, dispatch_region, dispatch_delay_group);
  for (const auto entry :
       {0xc0089c24U, 0xc008a898U, 0xc008b50cU, 0xc008c180U, 0xc008cdf4U, 0xc008da68U}) {
    transfer(taps_region, command_region, entry);
  }
  for (const auto entry :
       {0xc0089c34U, 0xc008a8a8U, 0xc008b51cU, 0xc008c190U, 0xc008ce04U, 0xc008da78U}) {
    transfer(dispatch_region, command_region, entry);
  }
  for (const auto entry : {0xc0134fa8U, 0xc0134fb4U, 0xc0134fc0U, 0xc0134fccU, 0xc0134fd8U}) {
    transfer(dispatch_region, dispatch_region, entry);
  }
  for (const auto entry : {0xc007fc44U,
                           0xc007fc50U,
                           0xc007fc64U,
                           0xc007fcacU,
                           0xc007fcb8U,
                           0xc007fcc4U,
                           0xc007fcd8U,
                           0xc007fce4U,
                           0xc007fcf0U,
                           0xc007fcfcU,
                           0xc007fd14U,
                           0xc007fd20U,
                           0xc007fd2cU,
                           0xc007fd40U}) {
    transfer(dispatch_region, taps_region, entry);
  }
  for (const auto entry : {0xc007fc58U, 0xc007fcccU, 0xc007fd34U, 0xc007fd48U}) {
    transfer(partition.variant(busy_delay), taps_region, entry);
  }
}

void add_application_timer_dispatch(std::map<std::uint32_t, RuntimeGroup> &groups,
                                    const RuntimePartition &partition,
                                    std::span<const std::byte> shared,
                                    std::vector<armv5::CodeTransition> &transitions) {
  constexpr auto dispatch_tail = 0x800010d0U;
  const auto owner = partition.variant(timer_runtime_helper.start);
  constexpr std::array shared_code{
      ArmRange{.start = dispatch_tail, .end = 0x80001260},
      ArmRange{.start = 0x800013a8, .end = 0x80001418},
      ArmRange{.start = 0x80001454, .end = 0x80001468},
      ArmRange{.start = 0x800017a0, .end = 0x800017a4},
      ArmRange{.start = 0x800017e8, .end = 0x800017ec},
      ArmRange{.start = 0x800017f8, .end = 0x800017fc},
      ArmRange{.start = 0x80001810, .end = 0x80001814},
  };
  for (const auto range : shared_code) {
    groups.at(owner).spans.push_back(span(shared, range, system, os_arm_shared_base));
  }
  const auto transfer = [&](std::uint32_t from, std::uint32_t to, std::uint32_t pc) {
    auto &entries = groups.at(to).entries;
    if (!std::ranges::contains(entries, pc)) { entries.push_back(pc); }
    if (from == to) { return; }
    const armv5::CodeTransition edge{
        .source_variant = from, .destination_variant = to, .address = pc};
    if (!std::ranges::contains(transitions, edge)) { transitions.push_back(edge); }
  };
  // The nested prefix stays local. The outer dispatch resumes in the timer
  // helper's region from whichever region the hardware IRQ interrupted.
  for (const auto &[id, group] : groups) { transfer(id, owner, dispatch_tail); }
  for (const auto pc : {0xc0158350U, 0xc0159c9cU, 0xc0172224U, 0xc0172228U, 0xc017245cU}) {
    transfer(owner, partition.variant(pc), pc);
  }
  constexpr auto returns = std::to_array<RuntimeJump>({
      {.source_group = 0xc0000000, .target = 0x80001218},
      {.source_group = 0xc0018000, .target = 0x80001218},
      {.source_group = 0xc0170000, .target = 0x800010ec},
      {.source_group = 0xc0170000, .target = 0x80001150},
      {.source_group = 0xc0170000, .target = 0x80001160},
      {.source_group = 0xc0170000, .target = 0x80001228},
      {.source_group = 0xc0158000, .target = 0x80001140},
      {.source_group = 0xc0158000, .target = 0x80001218},
      {.source_group = 0xc01b8000, .target = 0x800013a8},
  });
  for (const auto entry : returns) {
    transfer(partition.variant(entry.source_group), owner, entry.target);
  }
  // The foreground timer table also calls a shared SRAM veneer in place.
  constexpr auto foreground_resume = 0xc0159f08U;
  constexpr auto shared_callback = 0x800013a4U;
  const auto foreground = partition.variant(foreground_resume);
  transfer(foreground, foreground, shared_callback);
  transfer(foreground, foreground, timer_queue_poll.start);
  constexpr auto foreground_callback = 0xc000157cU;
  const auto callback_region = partition.variant(foreground_callback);
  transfer(foreground, callback_region, foreground_callback);
  transfer(callback_region, foreground, foreground_resume);
  add_delay_update_dispatch(partition, callback_region, transfer);
  transfer(callback_region, callback_region, timer_queue_poll.end - instruction_bytes);
  transfer(callback_region, owner, timer_runtime_helper.end - instruction_bytes);
  constexpr auto panel_dispatch = 0xc0162690U;
  constexpr auto panel_callback = 0x80000894U;
  const auto panel = partition.variant(panel_dispatch);
  transfer(panel, panel, panel_callback);
  constexpr auto queue_resume = 0x80001408U;
  for (const auto pc : {0xc016f9bcU, 0xc015d14cU, 0xc00042b0U}) {
    const auto queue = partition.variant(pc);
    transfer(owner, queue, pc);
    transfer(queue, owner, queue_resume);
  }
  transfer(owner, owner, timer_runtime_helper.end - instruction_bytes);
  const auto poll_result = partition.variant(0xc0018624);
  transfer(poll_result, poll_result, timer_queue_poll.end - instruction_bytes);
  for (auto &[id, group] : groups) { std::ranges::sort(group.entries); }
}

void add_application_uart_handler(RuntimeGroup &group,
                                  const OsArmMemoryView &memory,
                                  const RuntimePartition &partition,
                                  std::span<const armv5::CodeTransition> transitions,
                                  std::uint32_t id) {
  for (const auto range : arm_profile::a1r_uart_receive_sram) {
    group.spans.push_back(span(memory.shared, range, system, os_arm_shared_base));
  }
  for (const auto range : arm_profile::a1r_uart_receive_code) {
    group.spans.push_back(span(memory.code, range, system));
  }
  // Keep declared foreground transfers and let other interrupted variants
  // reach the queue helpers in the same variant as the receive handler.
  constexpr auto queue_entry = arm_profile::a1r_uart_receive_critical_ranges.front().start;
  if (std::ranges::any_of(transitions, [id](const auto &transfer) {
        return transfer.source_variant == id && transfer.address == queue_entry;
      })) {
    return;
  }
  for (const auto range : arm_profile::a1r_uart_receive_critical_ranges) {
    if (id != partition.variant(range.start)) {
      group.spans.push_back(span(memory.code, range, system));
    }
  }
}

}

armv5::NativeImage prepare_os_arm(std::span<const std::byte> code,
                                  std::span<const std::byte> arm0,
                                  OsArmProfile profile) {
  const bool application_profile = profile == OsArmProfile::a1r_application;
  constexpr std::size_t trampoline_bytes = 8;
  const std::array initial{
      span(code, {.start = os_code_base, .end = cache_enable_return}, supervisor),
      armv5::CodeSpan{
          .address = os_arm0_entry, .bytes = arm0.first(trampoline_bytes), .processor_modes = {}}};
  const auto bss = stack_and_bss(code);
  auto pre_groups = runtime_groups(code, pre_mmu);
  const auto &startup = application_profile ? a1r_startup_mmu : startup_mmu;
  auto post_groups = runtime_groups(code, startup);
  const std::array ttbr{span(code, {.start = ttbr_return, .end = domains_return}, system)};
  const std::array domains{span(code, {.start = domains_return, .end = mmu_enable_return}, system)};

  const std::array initial_entries{os_arm0_entry, os_code_base, cache_invalidate_return};
  const std::array bss_entries{cache_enable_return, stack_return, bss_init, region_helper};
  const std::array ttbr_entries{ttbr_return};
  const std::array domains_entries{domains_return, tlb_return};

  const armv5::Registers::System::Mapping entry_mapping{.control = os_arm0_control};
  auto cache_mapping = entry_mapping;
  cache_mapping.control |= icache_enable;
  auto ttbr_mapping = cache_mapping;
  ttbr_mapping.translation_table = table_base;
  auto domain_mapping = ttbr_mapping;
  domain_mapping.domains = firmware_domains;
  std::vector variants{
      armv5::CodeVariant{.spans = initial, .entries = initial_entries, .mapping = entry_mapping},
      armv5::CodeVariant{.id = 1, .spans = bss, .entries = bss_entries, .mapping = cache_mapping},
      armv5::CodeVariant{.id = 2, .spans = ttbr, .entries = ttbr_entries, .mapping = ttbr_mapping},
      armv5::CodeVariant{
          .id = 3, .spans = domains, .entries = domains_entries, .mapping = domain_mapping}};
  std::vector transitions{
      armv5::CodeTransition{.address = cache_invalidate_return},
      armv5::CodeTransition{.destination_variant = 1, .address = cache_enable_return},
      armv5::CodeTransition{.source_variant = 1,
                            .destination_variant = pre_mmu.variant(runtime_entry),
                            .address = runtime_entry},
      armv5::CodeTransition{.source_variant = pre_mmu.variant(ttbr_return - instruction_bytes),
                            .destination_variant = 2,
                            .address = ttbr_return},
      armv5::CodeTransition{
          .source_variant = 2, .destination_variant = 3, .address = domains_return},
      armv5::CodeTransition{.source_variant = 3, .destination_variant = 3, .address = tlb_return},
      armv5::CodeTransition{.source_variant = 3,
                            .destination_variant = startup.variant(mmu_enable_return),
                            .address = mmu_enable_return}};
  add_runtime_jumps(pre_groups, pre_mmu, transitions);
  add_runtime_jumps(post_groups, startup, transitions);
  for (const auto &[id, group] : pre_groups) {
    variants.push_back(
        {.id = id, .spans = group.spans, .entries = group.entries, .mapping = cache_mapping});
  }
  for (const auto &[id, group] : post_groups) {
    variants.push_back(
        {.id = id, .spans = group.spans, .entries = group.entries, .mapping = os_runtime_mapping});
  }
  return prepare_arm(
      {.identity = application_profile ? "lead-a1-os-1.36-a1r-arm0" : "lead-a1-os-1.36-arm0",
       .variants = variants,
       .layouts = {},
       .transitions = transitions,
       .interrupt_vectors = {}},
      {.callbacks = {}, .stable_polling = application_profile});
}

armv5::NativeImage prepare_os_irq(const OsArmMemoryView &memory, OsArmProfile profile) {
  const bool application_profile = profile == OsArmProfile::a1r_application;
  const auto &partition = application_profile ? a1r_post_mmu : post_mmu;
  auto groups = runtime_groups(memory.code, partition);
  if (application_profile) {
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_eeprom_ranges);
    add_runtime_ranges(
        groups, memory.code, partition, arm_profile::a1r_storage_continuation_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_post_command_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_foreground_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_timer_dispatch_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_midi_dispatch_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_midi_dispatch_continuation);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_midi_dispatch_voices);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_loaded_program_note_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_voice_list_completion);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_voice_dispatch_followup);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_voice_irq_return);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_midi_slot_control_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_midi_command_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_midi_effect_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_sysex_dispatch_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_sysex_live_program_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_sysex_read_program_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_sysex_program_media_ranges);
    add_runtime_ranges(
        groups, memory.code, partition, arm_profile::a1r_sysex_protected_program_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_panel_followup);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_startup_table_followup);
    add_runtime_ranges(
        groups, memory.code, partition, arm_profile::a1r_foreground_panel_eeprom_ranges);
    add_runtime_ranges(
        groups, memory.code, partition, arm_profile::a1r_foreground_panel_cleanup_ranges);
    add_runtime_ranges(
        groups, memory.code, partition, arm_profile::a1r_foreground_timer_callback_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_foreground_callback_ranges);
    add_runtime_ranges(
        groups, memory.code, partition, arm_profile::a1r_deferred_delay_update_ranges);
    add_runtime_ranges(groups, memory.code, partition, arm_profile::a1r_held_note_callback_ranges);
  }
  std::vector<armv5::CodeTransition> transitions;
  add_runtime_jumps(groups, partition, transitions);
  if (application_profile) {
    add_panel_interrupt(groups, partition, transitions);
    // The shared UART1 parser dispatches from whichever region it interrupted.
    constexpr auto sysex_body = 0xc01639e8U;
    constexpr auto sysex_completion = 0xc0163a50U;
    constexpr auto slot_enable_parser = 0xc0163d10U;
    static_cast<void>(add_irq_dispatch(groups, partition, transitions, sysex_body));
    static_cast<void>(add_irq_dispatch(groups, partition, transitions, sysex_completion));
    static_cast<void>(add_irq_dispatch(groups, partition, transitions, slot_enable_parser));
    add_contact_scan_callback(groups, partition, memory.shared, transitions);
    add_application_timer_dispatch(groups, partition, memory.shared, transitions);
  }
  const auto local = [&memory](ArmRange range, const std::uint32_t &mode) {
    return span(memory.local, range, mode, os_arm_local_base);
  };
  const std::array handler{local({.start = irq_vector, .end = irq_vector + instruction_bytes}, irq),
                           local({.start = irq_wrapper, .end = irq_system}, irq),
                           local({.start = irq_system, .end = irq_epilogue}, system),
                           local({.start = irq_epilogue, .end = irq_wrapper_end}, irq),
                           span(memory.code, timer_runtime_helper, system),
                           span(memory.code, timer_queue_callback, system),
                           span(memory.code, timer_queue_trampoline, system),
                           span(memory.shared, timer_queue_poll, system, os_arm_shared_base)};
  std::vector<armv5::CodeVariant> variants;
  variants.reserve(groups.size());
  const auto callbacks = application_profile
                             ? std::span<const ArmRange>(arm_profile::a1r_timer_callbacks)
                             : std::span<const ArmRange>(timer_callbacks);
  for (auto &[id, group] : groups) {
    group.spans.insert(group.spans.end(), handler.begin(), handler.end());
    for (const auto callback : callbacks) {
      group.spans.push_back(span(memory.shared, callback, system, os_arm_shared_base));
    }
    if (application_profile) {
      add_application_uart_handler(group, memory, partition, transitions, id);
    }
    variants.push_back(
        {.id = id, .spans = group.spans, .entries = group.entries, .mapping = os_runtime_mapping});
  }
  const std::array vectors{irq_vector};
  using Alignment = armv5::CompileOptions::DoublewordAlignment;
  // The original panel Store uses an ARM926 pair store from a word-aligned stack.
  const auto alignment = application_profile ? Alignment::word : Alignment::doubleword;
  return prepare_arm(
      {.identity = application_profile ? "lead-a1-os-1.36-a1r-runtime" : "lead-a1-os-1.36-runtime",
       .variants = variants,
       .layouts = {},
       .transitions = transitions,
       .interrupt_vectors = vectors},
      {.callbacks = {}, .doubleword_alignment = alignment, .stable_polling = application_profile});
}

}
