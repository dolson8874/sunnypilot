#include <atomic>
#include <chrono>
#include <initializer_list>
#include <stdexcept>
#include <thread>

#include "common/tests/native_test.h"
#include "selfdrive/pandad/tici_power.h"

template <class Predicate>
void wait_until(Predicate ready) {
  const auto until = TiciPowerMonitor::Clock::now() + std::chrono::seconds(2);
  while (!ready()) {
    CHECK(TiciPowerMonitor::Clock::now() < until);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

int main() {
  return run_native_test([]() {
    std::atomic<int> calls{0};
    {
      TiciPowerMonitor disabled(false, [&]() { ++calls; return std::make_pair(13200, 1500); });
      CHECK(!disabled.snapshot().valid);
      CHECK(calls == 0);  // C4/PC and non-DOS configurations never access hwmon.
    }
    {
      TiciPowerMonitor power(true, [&]() { ++calls; return std::make_pair(13200, 1500); });
      wait_until([&]() { return power.snapshot().valid; });
      const auto sample = power.snapshot();
      CHECK(sample.voltage == 13200 && sample.current == 1500);
      CHECK(!power.snapshot(sample.stamp - std::chrono::milliseconds(1)).valid);
      CHECK(!power.snapshot(sample.stamp + std::chrono::milliseconds(2500)).valid);
    }
    for (const auto &reading : {std::make_pair(-1, 1500), std::make_pair(0, 1500), std::make_pair(13200, -1)}) {
      calls = 0;
      TiciPowerMonitor power(true, [&]() { ++calls; return reading; });
      wait_until([&]() { return calls.load() > 0; });
      CHECK(!power.snapshot().valid);
    }
    {
      calls = 0;
      TiciPowerMonitor power(true, [&]() -> std::pair<int, int> { ++calls; throw std::runtime_error("missing sensor"); });
      wait_until([&]() { return calls.load() > 0; });
      CHECK(!power.snapshot().valid);
    }
    {
      std::atomic<bool> entered{false}, release{false};
      TiciPowerMonitor power(true, [&]() {
        entered = true;
        while (!release) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        return std::make_pair(13300, 1600);
      });
      wait_until([&]() { return entered.load(); });
      const auto start = TiciPowerMonitor::Clock::now();
      const auto sample = power.snapshot();  // Does not wait for the blocked reader.
      const auto elapsed = TiciPowerMonitor::Clock::now() - start;
      release = true;  // Unblock the worker even if the following assertions fail.
      CHECK(!sample.valid);
      CHECK(elapsed < std::chrono::milliseconds(100));
      wait_until([&]() { return power.snapshot().valid; });
    }
  });
}
