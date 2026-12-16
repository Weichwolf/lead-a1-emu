// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <algorithm>
#include <atomic>
#include <bit>
#include <cstddef>
#include <span>
#include <type_traits>
#include <vector>

namespace lead_a1 {

template <class Item> class SpscRing {
  static_assert(std::is_trivially_copyable_v<Item>);
  static_assert(std::atomic<std::size_t>::is_always_lock_free);

public:
  explicit SpscRing(std::size_t items)
      : items_(std::bit_ceil(items + 1)), mask_(items_.size() - 1) {}

  [[nodiscard]] std::size_t write_space() const noexcept {
    const auto read = read_.load(std::memory_order_acquire);
    const auto written = write_.load(std::memory_order_relaxed);
    return mask_ - occupancy(written, read);
  }

  [[nodiscard]] std::size_t read_space() const noexcept {
    return occupancy(write_.load(std::memory_order_acquire), read_.load(std::memory_order_relaxed));
  }

  [[nodiscard]] std::size_t send(std::span<const Item> source) noexcept {
    const auto count = std::min(source.size(), write_space());
    auto position = write_.load(std::memory_order_relaxed);
    for (const auto &item : source.first(count)) {
      items_[position] = item;
      position = (position + 1) & mask_;
    }
    if (count != 0) { write_.store(position, std::memory_order_release); }
    return count;
  }

  [[nodiscard]] bool receive(Item &item) noexcept {
    const auto position = read_.load(std::memory_order_relaxed);
    if (position == write_.load(std::memory_order_acquire)) { return false; }
    item = items_[position];
    read_.store((position + 1) & mask_, std::memory_order_release);
    return true;
  }

private:
  [[nodiscard]] std::size_t occupancy(std::size_t written, std::size_t read) const noexcept {
    return (written + items_.size() - read) & mask_;
  }

  std::vector<Item> items_;
  const std::size_t mask_;
  std::atomic<std::size_t> read_;
  std::atomic<std::size_t> write_;
};

}
