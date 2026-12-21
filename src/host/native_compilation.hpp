// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <deque>
#include <future>
#include <llvm/Support/MemoryBuffer.h>
#include <llvm/Support/thread.h>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace lead_a1::detail {

// Workers own their LLVM contexts and machines. Only the submitting thread
// publishes objects to the linker and cache, in submission order.
class NativeCompilation {
  using Object = std::unique_ptr<llvm::MemoryBuffer>;

  struct Pending {
    std::string name;
    std::future<Object> result;
    llvm::thread worker;

    template <class Compile> Pending(std::string_view symbol, Compile compile) : name(symbol) {
      std::packaged_task<Object()> task(std::move(compile));
      result = task.get_future();
      // LLVM scalar evolution recurses through nested loop PHIs.
      constexpr unsigned int stack_bytes = 8U << 20U;
      worker = llvm::thread(std::optional{stack_bytes}, std::move(task));
    }

    Pending(const Pending &) = delete;
    Pending &operator=(const Pending &) = delete;
    Pending(Pending &&) = delete;
    Pending &operator=(Pending &&) = delete;

    ~Pending() { worker.join(); }
  };

  std::deque<Pending> pending_;

  template <class Publish> void collect(Publish publish) {
    auto &unit = pending_.front();
    publish(unit.name, unit.result.get());
    pending_.pop_front();
  }

public:
  template <class Compile, class Publish>
  void submit(std::string_view name, Compile compile, Publish publish) {
    constexpr std::size_t parallel_units = 2;
    if (pending_.size() == parallel_units) { collect(publish); }
    pending_.emplace_back(name, std::move(compile));
  }

  template <class Publish> void finish(Publish publish) {
    while (!pending_.empty()) { collect(publish); }
  }
};

}
