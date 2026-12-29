#pragma once

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#include "panda/board/can_irq_snapshot.h"
#include "panda/board/relay_readback_snapshot.h"

// At most one 8/64-byte read/second and one scan per connection/MCU epoch.
// Read only with confirmed idle context; an optional failure stops the scan.
class CanIrqDiagnostics {
public:
  explicit CanIrqDiagnostics(bool relay_enabled = false) : relay_enabled(relay_enabled) {}
  void observe_onroad(bool onroad) {
    if (onroad && !was_onroad) {
      // Loggerd may have missed an offroad report. Replay only the local cache,
      // with its original observation time; never query EP0 for an onroad log.
      replay_cached = true;
    }
    if (!onroad && was_onroad) relay_scanned = false;
    was_onroad = onroad;
  }

  void observe_uptime(uint32_t uptime) {
    if (have_uptime && uptime < last_uptime) {
      discovered = false;
      unsupported = false;
      index = 0;
      records = {};
      observed_ns = {};
      session_ns = 0;
      scan_done = false;
      relay_scanned = false;
      relay_record = {};
      relay_observed_ns = 0;
      // A failed USB exchange can leave EP0 uncertain. Only a new handle, not
      // a clock/uptime change or onroad transition, may retry that exchange.
    }
    have_uptime = true;
    last_uptime = uptime;
  }

  template <typename Read, typename Report>
  void poll(uint64_t now, bool known_idle, Read read, Report report) {
    if (replay_cached) {
      replay_cached = false;
      for (uint8_t slot = 0; slot < CAN_IRQ_SNAPSHOT_COUNT; slot++) {
        if ((records[slot].flags & CAN_IRQ_SNAPSHOT_VALID) != 0U) {
          report_record(slot, now, true, report);
        }
      }
      if (relay_observed_ns) report_relay(now, true, report);
    }
    if (was_onroad || !known_idle || suspended || unsupported || (now < next_read_ns)) return;
    // The one readback record takes priority over the nine-slot IRQ scan.
    if (relay_enabled && !relay_scanned && !relay_unsupported) {
      next_read_ns = now + 1000000000ULL;
      relay_scanned = true;
      relay_readback_snapshot_t record{};
      int n = read(RELAY_READBACK_SELECTOR, reinterpret_cast<uint8_t *>(&record), sizeof(record));
      if (n == 0) { relay_unsupported = true; return; }  // Older firmware.
      if (n != int(sizeof(record))) { suspend(now, report, "relay_record", n); return; }
      const relay_readback_snapshot_t empty{};
      if (memcmp(&record, &empty, sizeof(record)) == 0) return;  // Before first harness tick.
      if (record.magic != RELAY_READBACK_MAGIC || record.version != 1U || record.size != sizeof(record) ||
          (record.flags & ~15U) != 0U || record.harness_status > 2U ||
          (record.first_context & ~15U) != 0U || (record.last_context & ~15U) != 0U ||
          record.first_uptime_s > record.last_uptime_s ||
          (record.last_pin1 & ~0x1f7fU) != 0U || (record.last_pin2 & ~0x1f7fU) != 0U ||
          ((record.last_pin1 >> 8U) & 31U) != 10U || ((record.last_pin2 >> 8U) & 31U) != 11U ||
          (record.last_context & 3U) != record.harness_status ||
          ((record.flags & RELAY_READBACK_RECOVERED) && !(record.flags & RELAY_READBACK_FIRST_VALID))) {
        suspend(now, report, "invalid_relay_record", n); return;
      }
      if (memcmp(&record, &relay_record, sizeof(record)) != 0) {
        relay_record = record;
        relay_observed_ns = now;
        report_relay(now, false, report);
      }
      return;
    }
    if (scan_done) return;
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
      if (n != int(sizeof(info))) { suspend(now, report, "capability", n); return; }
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
    index++;
    scan_done = index == CAN_IRQ_SNAPSHOT_COUNT;
    if (n != int(sizeof(record))) { suspend(now, report, "record", n); return; }
    const can_irq_snapshot_t empty{};
    if (memcmp(&record, &empty, sizeof(record)) == 0) return;  // not captured
    if (record.magic != CAN_IRQ_SNAPSHOT_MAGIC || record.version != CAN_IRQ_SNAPSHOT_VERSION ||
        record.size != sizeof(record) || record.index != slot || (record.flags & CAN_IRQ_SNAPSHOT_VALID) == 0U ||
        (record.flags & ~7U) != 0U || record.can_number != slot / 3U || record.irq >= 102U ||
        record.nvic_enabled > 1U || record.nvic_pending > 1U || record.count <= record.limit) {
      suspend(now, report, "invalid_record", n);
      return;
    }
    if (memcmp(&record, &records[slot], sizeof(record)) == 0) return;
    records[slot] = record;
    observed_ns[slot] = now;
    report_record(slot, now, false, report);
  }

private:
  template <typename Report>
  void report_relay(uint64_t now, bool cached, Report report) {
    const auto &r = relay_record;
    char line[640];
    snprintf(line, sizeof(line),
      "Panda relay readback v=1 first_valid=%u current_mismatch=%u evaluated=%u recovered=%u recoveries=%u "
      "first_uptime_s=%u first_timer_us=%u last_uptime_s=%u last_timer_us=%u consecutive=%u "
      "first_pc10=0x%08x first_pc11=0x%08x last_pc10=0x%08x last_pc11=0x%08x "
      "first_context=0x%x last_context=0x%x first_rx_overflow=%u last_rx_overflow=%u "
      "host_observed_ns=%llu host_reported_ns=%llu phase=after_comparison source=%s",
      unsigned((r.flags & RELAY_READBACK_FIRST_VALID) != 0U), unsigned((r.flags & RELAY_READBACK_MISMATCH) != 0U),
      unsigned((r.flags & RELAY_READBACK_EVALUATED) != 0U), unsigned((r.flags & RELAY_READBACK_RECOVERED) != 0U),
      r.recoveries, r.first_uptime_s, r.first_timer_us, r.last_uptime_s, r.last_timer_us, r.consecutive,
      r.first_pin1, r.first_pin2, r.last_pin1, r.last_pin2, r.first_context, r.last_context,
      r.first_rx_overflow, r.last_rx_overflow,
      static_cast<unsigned long long>(relay_observed_ns), static_cast<unsigned long long>(now),
      cached ? "offroad_cache" : "offroad_usb");
    report(std::string(line));
  }
  template <typename Report>
  void report_record(uint8_t slot, uint64_t now, bool cached, Report report) {
    const auto &record = records[slot];
    char line[640];
    snprintf(line, sizeof(line),
      "Panda CAN IRQ retained v=1 host_session_ns=%llu host_observed_ns=%llu host_onroad=%u phase=before_handler "
      "can_controller_index=%u irq=%u fault=0x%08x count=%u limit=%u window=%u mcu_uptime_s=%u mcu_timer_us=%u "
      "ier=0x%08x rf0r=0x%08x msr=0x%08x esr=0x%08x nvic_enabled=%u nvic_pending=%u power_save=%u flipped=%u "
      "host_reported_ns=%llu source=%s",
      static_cast<unsigned long long>(session_ns), static_cast<unsigned long long>(observed_ns[slot]),
      unsigned(was_onroad),
      record.can_number, record.irq, record.fault, record.count, record.limit, record.window,
      record.uptime_s, record.timer_us, record.ier, record.rf0r, record.msr, record.esr,
      record.nvic_enabled, record.nvic_pending,
      unsigned((record.flags & CAN_IRQ_SNAPSHOT_POWER_SAVE) != 0U), unsigned((record.flags & CAN_IRQ_SNAPSHOT_FLIPPED) != 0U),
      static_cast<unsigned long long>(now), cached ? "offroad_cache" : "offroad_usb");
    report(std::string(line));
  }

  template <typename Report>
  void suspend(uint64_t now, Report report, const char *stage, int count) {
    suspended = true;
    failure(now, report, stage, count);
  }

  template <typename Report>
  void failure(uint64_t now, Report report, const char *stage, int count) {
    if (now < next_error_ns) return;
    next_error_ns = now + 30000000000ULL;
    char line[256];
    snprintf(line, sizeof(line), "Panda CAN IRQ diagnostic unavailable stage=%s response=%d host_observed_ns=%llu optional_usb_suspended=%u",
             stage, count, static_cast<unsigned long long>(now), unsigned(suspended || unsupported));
    report(std::string(line));
  }
  bool relay_enabled = false, relay_scanned = false, relay_unsupported = false;
  relay_readback_snapshot_t relay_record{};
  uint64_t relay_observed_ns = 0;
  bool have_uptime = false, discovered = false, unsupported = false;
  bool was_onroad = false, replay_cached = false, suspended = false, scan_done = false;
  uint32_t last_uptime = 0;
  uint8_t index = 0;
  uint64_t next_read_ns = 0, next_error_ns = 0, session_ns = 0;
  std::array<can_irq_snapshot_t, CAN_IRQ_SNAPSHOT_COUNT> records{};
  std::array<uint64_t, CAN_IRQ_SNAPSHOT_COUNT> observed_ns{};
};
