// SPDX-License-Identifier: GPL-3.0-only
#include "app/native_core_check.hpp"
#include "vi/board/serial_eeprom.hpp"
#include "vi/firmware/firmware.hpp"
#include "vi/firmware/image.hpp"
#include "vi/firmware/os_start.hpp"

#if defined(LEAD_A1_HAVE_JACK)
#include "app/jack_runtime.hpp"

#include <charconv>
#include <cstdint>
#include <system_error>
#endif

#include <array>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

#if defined(LEAD_A1_HAVE_JACK)
std::uint32_t parse_rate(const char *argument) {
  std::uint32_t rate{};
  const auto *end = argument + std::string_view(argument).size();
  const auto [next, error] = std::from_chars(argument, end, rate);
  if (error != std::errc{} || next != end) {
    throw std::invalid_argument("Expected a JACK sample rate in Hz");
  }
  return rate;
}
#endif

std::vector<char> read_bundle(const std::filesystem::path &path) {
  std::ifstream stream(path, std::ios::binary | std::ios::ate);
  if (!stream) { throw std::runtime_error("Cannot open firmware bundle"); }
  const auto length = stream.tellg();
  if (length < 0 || length > static_cast<std::streamoff>(lead_a1::maximum_bundle_bytes)) {
    throw std::runtime_error("Unsupported firmware input size");
  }
  std::vector<char> data(static_cast<std::size_t>(length));
  stream.seekg(0);
  if (!stream.read(data.data(), static_cast<std::streamsize>(data.size()))) {
    throw std::runtime_error("Cannot read complete firmware bundle");
  }
  return data;
}

std::vector<std::byte> read_eeprom(std::span<char *const> arguments) {
  if (arguments.empty()) { return {}; }
  if (arguments.size() != 2 || std::string_view(arguments[0]) != "--eeprom") {
    throw std::invalid_argument("Expected --eeprom EEPROM_IMAGE");
  }
  std::ifstream stream(arguments[1], std::ios::binary | std::ios::ate);
  const auto length = static_cast<std::streamoff>(lead_a1::SerialEeprom::size);
  if (!stream || stream.tellg() != length) {
    throw std::runtime_error("The virtual EEPROM requires a readable 256 KiB image");
  }
  std::vector<std::byte> data(lead_a1::SerialEeprom::size);
  stream.seekg(0);
  if (!stream.read(reinterpret_cast<char *>(data.data()), length)) {
    throw std::runtime_error("Cannot read the complete EEPROM image");
  }
  return data;
}

#if defined(LEAD_A1_HAVE_JACK)
void run_jack(std::span<char *const> arguments) {
  const auto sample_rate = parse_rate(arguments[2]);
  const auto bundle = read_bundle(arguments[3]);
  auto options = arguments.subspan(4);
  std::optional<std::filesystem::path> capture;
  if (options.size() >= 2 && std::string_view(options[options.size() - 2]) == "--capture-dac") {
    capture.emplace(options.back());
    options = options.first(options.size() - 2);
  }
  const auto eeprom = read_eeprom(options);
  lead_a1::run_jack_os(bundle, sample_rate, eeprom, std::move(capture));
}
#endif

void export_section(const std::filesystem::path &directory,
                    std::size_t index,
                    const lead_a1::ImageSection &section) {
  std::filesystem::create_directories(directory);
  const auto name =
      std::to_string(index) + "-" + std::string(section.tag.begin(), section.tag.end());
  std::ofstream stream(directory / (name + ".bin"), std::ios::binary);
  stream.write(reinterpret_cast<const char *>(section.bytes.data()),
               static_cast<std::streamsize>(section.bytes.size()));
  stream.close();
  if (!stream) { throw std::runtime_error("Cannot export complete decoded section"); }
}

void inspect(const std::filesystem::path &path,
             const std::optional<std::filesystem::path> &output) {
  const auto data = read_bundle(path);
  const auto bytes = std::as_bytes(std::span(data));
  const auto parts = lead_a1::inspect_bundle(bytes);
  // Validate both complete images before publishing any extracted bytes.
  std::array<lead_a1::FirmwareImage, lead_a1::bundle_part_count> images;
  for (std::size_t index = 0; index < parts.size(); ++index) {
    images[index] = lead_a1::decode_image(bytes.subspan(parts[index].offset, parts[index].length));
  }
  std::cout << "Structure/checksums only; verify OS/hash with tools/references.py.\n";
  for (std::size_t index = 0; index < parts.size(); ++index) {
    const auto &part = parts[index];
    std::cout << "part " << index << ": offset=" << part.offset << " bytes=" << part.length
              << " role=unresolved\n";
    std::cout << "  image version=" << images[index].version << " type=" << images[index].type
              << '\n';
    for (const auto &section : images[index].sections) {
      std::cout << "  " << std::string_view(section.tag.data(), section.tag.size())
                << " stored=" << section.stored_length << " decoded=" << section.bytes.size()
                << " load=0x" << std::hex << section.load_address << std::dec
                << " compressed=" << section.compressed << '\n';
      if (output) { export_section(*output, index, section); }
    }
  }
}

}

int main(int argc, char **argv) {
  const std::span<char *> arguments(argv, static_cast<std::size_t>(argc));
  if (arguments.size() == 2 && std::string_view(arguments[1]) == "--help") {
    std::cout << "Usage: lead-a1-emu FIRMWARE_BUNDLE [--eeprom EEPROM_IMAGE]\n"
#if defined(LEAD_A1_HAVE_JACK)
                 "       lead-a1-emu --jack SAMPLE_RATE FIRMWARE_BUNDLE [--eeprom EEPROM_IMAGE]\n"
                 "                   [--capture-dac NEW_FILE]\n"
#endif
                 "       lead-a1-emu --inspect FIRMWARE_BUNDLE\n"
                 "       lead-a1-emu --extract FIRMWARE_BUNDLE LOCAL_DIRECTORY\n"
                 "       lead-a1-emu --check-cores\n"
                 "Native parameter viewer: lead-a1-ui\n"
                 "Development build with incomplete firmware runtime.\n";
    return 0;
  }
#if defined(LEAD_A1_HAVE_JACK)
  if (arguments.size() >= 4 && std::string_view(arguments[1]) == "--jack") {
    try {
      run_jack(arguments);
      return 0;
    } catch (const std::exception &error) {
      std::cerr << "Firmware run failed: " << error.what() << '\n';
      return 1;
    }
  }
#endif
  if ((arguments.size() == 2 || arguments.size() == 4) &&
      !std::string_view(arguments[1]).starts_with('-')) {
    try {
      const auto bundle = read_bundle(arguments[1]);
      const auto eeprom = read_eeprom(arguments.subspan(2));
      lead_a1::run_os(bundle, {}, eeprom);
      return 0;
    } catch (const std::exception &error) {
      std::cerr << "Firmware run failed: " << error.what() << '\n';
      return 1;
    }
  }
  if (arguments.size() == 2 && std::string_view(arguments[1]) == "--check-cores") {
    try {
      lead_a1::check_native_cores();
      std::cout << "armv5::core and both sharc::core instances passed the owned execution check.\n";
      return 0;
    } catch (const std::exception &error) {
      std::cerr << "Native core check failed: " << error.what() << '\n';
      return 1;
    }
  }
  const bool inspection = arguments.size() == 3 && std::string_view(arguments[1]) == "--inspect";
  const bool extraction = arguments.size() == 4 && std::string_view(arguments[1]) == "--extract";
  if (!inspection && !extraction) {
    std::cerr << "Expected a firmware bundle or an inspection option. Use --help.\n";
    return 1;
  }
  try {
    const auto output =
        extraction ? std::optional<std::filesystem::path>{arguments[3]} : std::nullopt;
    inspect(arguments[2], output);
  } catch (const std::exception &error) {
    std::cerr << "Firmware inspection failed: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
