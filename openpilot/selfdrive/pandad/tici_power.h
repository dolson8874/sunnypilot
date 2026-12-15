#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>
#include <pthread.h>
#include <sched.h>

// C3 hwmon reads can be slow. Never perform them on the CAN receive thread.
// The reader and its single snapshot live only for one pandad connection.
class TiciPowerMonitor {
public:
  using Clock = std::chrono::steady_clock;
  struct Sample {
    uint32_t voltage = 0;
    uint32_t current = 0;
    Clock::time_point stamp{};
    bool valid = false;
  };

  TiciPowerMonitor(bool enabled, std::function<std::pair<int, int>()> reader) {
    if (enabled) thread_ = std::thread([this, reader = std::move(reader)]() {
      // pandad starts with SCHED_FIFO. Sensor I/O must not inherit that policy.
      sched_param policy{};
      if (sched_setscheduler(0, SCHED_OTHER, &policy) != 0) return;
      pthread_setname_np(pthread_self(), "pandad_hwmon");
      while (true) {
        {
          std::lock_guard lock(mutex_);
          if (stopped_) break;
        }
        const auto start = Clock::now();
        Sample next;
        try {
          const auto [voltage, current] = reader();
          next.stamp = Clock::now();
          next.valid = voltage > 0 && current >= 0 && next.stamp - start < std::chrono::milliseconds(2500);
          if (next.valid) {
            next.voltage = voltage;
            next.current = current;
          }
        } catch (...) {
          next.stamp = Clock::now();
        }
        std::unique_lock lock(mutex_);
        sample_ = next;
        if (condition_.wait_for(lock, std::chrono::milliseconds(500), [this]() { return stopped_; })) break;
      }
    });
  }

  ~TiciPowerMonitor() {
    {
      std::lock_guard lock(mutex_);
      stopped_ = true;
    }
    condition_.notify_one();
    if (thread_.joinable()) thread_.join();
  }

  Sample snapshot(Clock::time_point now = Clock::now()) {
    std::unique_lock lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock() || !sample_.valid || now < sample_.stamp ||
        now - sample_.stamp >= std::chrono::milliseconds(2500)) return {};
    return sample_;
  }

private:
  // The thread is declared last: it cannot access uninitialized state.
  std::mutex mutex_;
  std::condition_variable condition_;
  bool stopped_ = false;
  Sample sample_;
  std::thread thread_;
};
