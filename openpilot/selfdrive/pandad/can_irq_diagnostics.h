#pragma once

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#include "panda/board/can_irq_snapshot.h"

// One optional 8/64-byte read per second. No health ABI or safety state changes.
class CanIrqDiagnostics {
public:
  void observe_onroad(bool onroad) {
    if (onroad && !was_onroad) {
      // A capture may have been logged before loggerd opened the new route.
      // Re-read within the existing 1 Hz budget. This is the same retained MCU
      // event, with its original uptime/timer, not a new interrupt or fault.
      records = {};
    }
    was_onroad = onroad;
  }

  void observe_uptime(uint32_t uptime) {
    if (have_uptime && uptime < last_uptime) {
      discovered = false;
      unsupported = false;
      index = 0;
      records = {};
      session_ns = 0;
    }
    have_uptime = true;
    last_uptime = uptime;
  }

  template <typename Read, typename Report>
  void poll(uint64_t now, Read read, Report report) {
    if (unsupported || (now < next_read_ns)) return;
    next_read_ns = now + 1000000000ULL;
    if (!session_ns) session_ns = now;
    if (!discovered) {
      can_irq_snapshot_info_t info{};
      int n = read(0xffffU, reinterpret_cast<uint8_t *>(&info), sizeof(info));
      if (n == 0) {
        unsupported = true;  // older firmware
        failure(now, report, "unsupported_firmware", n);
        return;
      }
      if (n != int(sizeof(info))) { failure(now, report, "capability", n); return; }
      if (info.magic != CAN_IRQ_SNAPSHOT_MAGIC || info.version != CAN_IRQ_SNAPSHOT_VERSION ||
          info.record_size != sizeof(can_irq_snapshot_t) || info.capacity != CAN_IRQ_SNAPSHOT_COUNT || info.supported != 1U) {
        unsupported = true;
        failure(now, report, "unsupported_format", n);
        return;
      }
      discovered = true;
      return;
    }
    can_irq_snapshot_t record{};
    int n = read(index, reinterpret_cast<uint8_t *>(&record), sizeof(record));
    uint8_t slot = index;
    index = (index + 1U) % CAN_IRQ_SNAPSHOT_COUNT;
    if (n != int(sizeof(record))) { failure(now, report, "record", n); return; }
    const can_irq_snapshot_t empty{};
    if (memcmp(&record, &empty, sizeof(record)) == 0) return;  // not captured
    if (record.magic != CAN_IRQ_SNAPSHOT_MAGIC || record.version != CAN_IRQ_SNAPSHOT_VERSION ||
        record.size != sizeof(record) || record.index != slot || (record.flags & CAN_IRQ_SNAPSHOT_VALID) == 0U ||
        (record.flags & ~7U) != 0U || record.can_number != slot / 3U || record.irq >= 102U ||
        record.nvic_enabled > 1U || record.nvic_pending > 1U || record.count <= record.limit) {
      failure(now, report, "invalid_record", n);
      return;
    }
    if (memcmp(&record, &records[slot], sizeof(record)) == 0) return;
    records[slot] = record;
    char line[640];
    snprintf(line, sizeof(line),
      "Panda CAN IRQ retained v=1 host_session_ns=%llu host_observed_ns=%llu host_onroad=%u phase=before_handler "
      "can_controller_index=%u irq=%u fault=0x%08x count=%u limit=%u window=%u mcu_uptime_s=%u mcu_timer_us=%u "
      "ier=0x%08x rf0r=0x%08x msr=0x%08x esr=0x%08x nvic_enabled=%u nvic_pending=%u power_save=%u flipped=%u",
      static_cast<unsigned long long>(session_ns), static_cast<unsigned long long>(now),
      unsigned(was_onroad),
      record.can_number, record.irq, record.fault, record.count, record.limit, record.window,
      record.uptime_s, record.timer_us, record.ier, record.rf0r, record.msr, record.esr,
      record.nvic_enabled, record.nvic_pending,
      unsigned((record.flags & CAN_IRQ_SNAPSHOT_POWER_SAVE) != 0U), unsigned((record.flags & CAN_IRQ_SNAPSHOT_FLIPPED) != 0U));
    report(std::string(line));
  }

private:
  template <typename Report>
  void failure(uint64_t now, Report report, const char *stage, int count) {
    if (now < next_error_ns) return;
    next_error_ns = now + 30000000000ULL;
    char line[192];
    snprintf(line, sizeof(line), "Panda CAN IRQ diagnostic unavailable stage=%s response=%d host_observed_ns=%llu",
             stage, count, static_cast<unsigned long long>(now));
    report(std::string(line));
  }
  bool have_uptime = false, discovered = false, unsupported = false;
  bool was_onroad = false;
  uint32_t last_uptime = 0;
  uint8_t index = 0;
  uint64_t next_read_ns = 0, next_error_ns = 0, session_ns = 0;
  std::array<can_irq_snapshot_t, CAN_IRQ_SNAPSHOT_COUNT> records{};
};
