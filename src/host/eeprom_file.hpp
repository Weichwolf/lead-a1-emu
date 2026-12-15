// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstddef>
#include <filesystem>
#include <span>
#include <vector>

namespace lead_a1 {

[[nodiscard]] std::vector<std::byte> read_eeprom_image(const std::filesystem::path &path);

class EepromFile final {
public:
  explicit EepromFile(const std::filesystem::path &path);
  ~EepromFile();
  EepromFile(const EepromFile &) = delete;
  EepromFile &operator=(const EepromFile &) = delete;
  EepromFile(EepromFile &&) = delete;
  EepromFile &operator=(EepromFile &&) = delete;

  [[nodiscard]] std::vector<std::byte> load() const;
  void publish(std::span<const std::byte> image) const;

private:
  std::filesystem::path path_;
  int lock_;
};

}
