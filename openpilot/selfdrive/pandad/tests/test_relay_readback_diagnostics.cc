#include <cassert>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include "selfdrive/pandad/can_irq_diagnostics.h"
int main(int argc, char **argv) {
  assert(argc == 2);
  const int test = std::atoi(argv[1]);
  CanIrqDiagnostics monitor(true);
  monitor.observe_health(100, 0, false);
  unsigned calls = 0, relay_calls = 0;
  uint64_t now = 0, last_read = 0;
  std::vector<std::string> logs;
  auto report = [&](const std::string &s) { assert(s.size() < 640); logs.push_back(s); };
  auto read = [&](uint16_t slot, uint8_t *out, uint16_t length) -> int {
    assert(!last_read || now - last_read >= 1000000000ULL);
    last_read = now; calls++;
    if (slot == 0xffff) {
      can_irq_snapshot_info_t i{CAN_IRQ_SNAPSHOT_MAGIC, 1, 64, 9, 1};
      assert(length == sizeof(i)); std::memcpy(out, &i, sizeof(i)); return sizeof(i);
    }
    assert(length == 64);
    std::memset(out, 0, length);
    if (slot != RELAY_READBACK_SELECTOR) return length;
    relay_calls++;
    if (test == 1) return 0;  // Old firmware, no new retry loop.
    if (test == 2) return -7;
    if (test == 3) return 17;
    relay_readback_snapshot_t r{};
    r.magic = RELAY_READBACK_MAGIC; r.version = 1; r.size = 64;
    r.flags = RELAY_READBACK_FIRST_VALID | RELAY_READBACK_EVALUATED | RELAY_READBACK_RECOVERED;
    r.first_uptime_s = 1; r.last_uptime_s = 100; r.recoveries = 1;
    r.first_pin1 = (10U << 8U) | 21U; r.first_pin2 = (11U << 8U) | 21U;
    r.last_pin1 = (10U << 8U) | 29U; r.last_pin2 = (11U << 8U) | 29U;
    r.harness_status = 1; r.first_context = r.last_context = 1;
    r.first_rx_overflow = 10; r.last_rx_overflow = 10;
    if (test == 4) r.version = 2;
    if (test == 5) r.last_pin1 = 0;  // Wrong pin source.
    std::memcpy(out, &r, sizeof(r)); return sizeof(r);
  };
  for (uint64_t second = 1; second <= 40; second++) {
    now = second * 1000000000ULL;
    bool onroad = second >= 14 && second < 24;
    if (test == 6) onroad = true;
    if (test == 7) onroad = false;
    monitor.observe_onroad(onroad);
    if (test == 8 && second == 26) monitor.observe_health(1, 0, false);
    for (int i = 0; i < 20; i++) monitor.poll(now, test != 7, read, report);
  }
  if (test == 6 || test == 7) { assert(calls == 0 && logs.empty()); return 0; }
  if (test >= 1 && test <= 5) { assert(relay_calls == 1); return 0; }
  assert(relay_calls == (test == 8 ? 3U : 2U));
  assert(logs.size() >= 2);
  assert(logs.front().find("Panda relay readback v=1") != std::string::npos);
  assert(logs.front().find("current_mismatch=0 evaluated=1 recovered=1") != std::string::npos);
  assert(logs.front().find("first_rx_overflow=10 last_rx_overflow=10") != std::string::npos);
  assert(logs[1].find("source=offroad_cache") != std::string::npos);
  assert(logs[1].find("host_observed_ns=1000000000") != std::string::npos);
}
