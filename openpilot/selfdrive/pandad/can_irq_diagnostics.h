#pragma once

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#include "panda/board/can_irq_snapshot.h"
#include "panda/board/relay_readback_snapshot.h"

// At most one 8/64-byte read/second; initial scan and bounded new-fault recovery.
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
      mcu_epoch++;
      discovered = false;
      unsupported = false;
      index = 0;
      records = {};
      contexts = {};
      context_observed_ns = {};
      from_debug = {};
      observed_ns = {};
      session_ns = 0;
      scan_done = false;
      requested_slots = attempted_slots = debug_seen_slots = 0;
      seen_faults = 0;
      raw_ignition_known = false;
      relay_scanned = false;
      relay_record = {};
      relay_observed_ns = 0;
      // A failed USB exchange can leave EP0 uncertain. Only a new handle, not
      // a clock/uptime change or onroad transition, may retry that exchange.
    }
    have_uptime = true;
    last_uptime = uptime;
  }

  // Observe only the unmodified regular health response, before forced Offroad
  // or spoofed ignition changes. These calls perform no USB transfer.
  void observe_health(uint32_t uptime, uint32_t faults, bool ignition) {
    observe_uptime(uptime);
    raw_ignition_known = true;
    raw_ignition_on = ignition;
    const uint32_t new_faults = (faults & 0x1cU) & ~seen_faults;  // MCU CAN1/2/3 fault bits.
    seen_faults |= faults & 0x1cU;
    for (uint8_t controller = 0; controller < 3; controller++) {
      if ((new_faults & (1U << (controller + 2U))) != 0U) {
        for (uint8_t kind = 0; kind < 3; kind++) request_slot(controller * 3U + kind);
      }
    }
  }

  void invalidate_health() { raw_ignition_known = false; }

  void observe_debug_irq(uint32_t irq) {
    // F4 CMSIS IRQ identities, not Panda wire buses. Same fault bit may cover
    // another IRQ later; a new complete MCU first-report can request that slot.
    for (uint8_t slot = 0; slot < CAN_IRQ_SNAPSHOT_COUNT; slot++) {
      const uint16_t bit = uint16_t(1U << slot);
      if (irq == f4_irqs[slot] && (debug_seen_slots & bit) == 0U) {
        debug_seen_slots |= bit;
        // A previously empty generic health-driven read is not a capture of
        // this later, specifically identified first IRQ. Allow one such read.
        if ((records[slot].flags & CAN_IRQ_SNAPSHOT_VALID) == 0U) {
          attempted_slots &= uint16_t(~bit);
          requested_slots |= bit;
        }
      }
    }
  }

  static bool valid_record(const can_irq_snapshot_t &record, uint8_t slot) {
    return slot < CAN_IRQ_SNAPSHOT_COUNT && record.magic == CAN_IRQ_SNAPSHOT_MAGIC && record.version == CAN_IRQ_SNAPSHOT_VERSION &&
      record.size == sizeof(record) && record.index == slot && (record.flags & CAN_IRQ_SNAPSHOT_VALID) != 0U &&
      (record.flags & ~7U) == 0U && record.can_number == slot / 3U && record.irq == f4_irqs[slot] &&
      record.fault == (1U << (slot / 3U + 2U)) && record.nvic_enabled <= 1U && record.nvic_pending <= 1U && record.count > record.limit && record.limit > 0U;
  }

  enum class DebugRecordResult { ADDED, DUPLICATE, CONFLICT, INVALID };

  static bool valid_context(const can_irq_context_t &context, uint8_t slot, uint32_t irq) {
    return slot < CAN_IRQ_SNAPSHOT_COUNT && irq == f4_irqs[slot] &&
      (context.config_flags & ~15U) == 0U &&
      (context.config_flags & (CAN_IRQ_CONTEXT_VALID | CAN_IRQ_CONTEXT_DOS_GPIO)) ==
        (CAN_IRQ_CONTEXT_VALID | CAN_IRQ_CONTEXT_DOS_GPIO) &&
      context.init_phase <= CAN_IRQ_CONFIG_RETURNED && context.safety_mode <= 0xffffU && context.safety_param <= 0xffffU;
  }

  template <typename Report>
  DebugRecordResult observe_debug_context(uint8_t slot, uint32_t irq, const can_irq_context_t &context, uint64_t now, Report report) {
    if (!valid_context(context, slot, irq)) return DebugRecordResult::INVALID;
    if ((contexts[slot].config_flags & CAN_IRQ_CONTEXT_VALID) != 0U) {
      return std::memcmp(&context, &contexts[slot], sizeof(context)) == 0 ? DebugRecordResult::DUPLICATE : DebugRecordResult::CONFLICT;
    }
    const auto &record = records[slot];
    if ((record.flags & CAN_IRQ_SNAPSHOT_VALID) != 0U &&
        (record.uptime_s != context.uptime_s || record.timer_us != context.timer_us)) return DebugRecordResult::CONFLICT;
    contexts[slot] = context;
    context_observed_ns[slot] = now;
    // A companion may arrive first. Do not join it to a different observation
    // or request another USB read; wait for the matching retained record.
    report_context(slot, now, false, report);
    return DebugRecordResult::ADDED;
  }

  template <typename Report>
  DebugRecordResult observe_debug_record(const can_irq_snapshot_t &record, uint64_t now, Report report) {
    const uint8_t slot = record.index;
    if (!valid_record(record, slot)) return DebugRecordResult::INVALID;
    if ((records[slot].flags & CAN_IRQ_SNAPSHOT_VALID) != 0U) {
      // First record wins within the observed MCU epoch. A replay or conflict
      // cannot replace it or create another USB query.
      return std::memcmp(&record, &records[slot], sizeof(record)) == 0 ? DebugRecordResult::DUPLICATE : DebugRecordResult::CONFLICT;
    }
    records[slot] = record;
    observed_ns[slot] = now;
    from_debug[slot] = true;
    requested_slots &= uint16_t(~(1U << slot));
    report_record(slot, now, false, report);
    return DebugRecordResult::ADDED;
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
    if (was_onroad || !known_idle || !raw_ignition_known || raw_ignition_on ||
        suspended || unsupported || (now < next_read_ns)) return;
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
    if (scan_done && requested_slots == 0U) return;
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
    uint8_t slot = index;
    if (scan_done) {
      for (slot = 0; slot < CAN_IRQ_SNAPSHOT_COUNT; slot++) {
        if ((requested_slots & (1U << slot)) != 0U) break;
      }
      attempted_slots |= uint16_t(1U << slot);
    } else {
      index++;
      scan_done = index == CAN_IRQ_SNAPSHOT_COUNT;
    }
    requested_slots &= uint16_t(~(1U << slot));
    int n = read(slot, reinterpret_cast<uint8_t *>(&record), sizeof(record));
    if (n != int(sizeof(record))) { suspend(now, report, "record", n); return; }
    const can_irq_snapshot_t empty{};
    if (memcmp(&record, &empty, sizeof(record)) == 0) return;  // not captured
    if (!valid_record(record, slot)) {
      suspend(now, report, "invalid_record", n);
      return;
    }
    if (memcmp(&record, &records[slot], sizeof(record)) == 0) return;
    records[slot] = record;
    observed_ns[slot] = now;
    from_debug[slot] = false;
    report_record(slot, now, false, report);
  }

private:
  void request_slot(uint8_t slot) {
    if ((records[slot].flags & CAN_IRQ_SNAPSHOT_VALID) == 0U &&
        (attempted_slots & (1U << slot)) == 0U) requested_slots |= uint16_t(1U << slot);
  }
  inline static constexpr std::array<uint32_t, CAN_IRQ_SNAPSHOT_COUNT> f4_irqs{19, 20, 22, 63, 64, 66, 74, 75, 77};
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
  void report_context(uint8_t slot, uint64_t now, bool cached, Report report) {
    const auto &r = records[slot];
    const auto &c = contexts[slot];
    if ((r.flags & CAN_IRQ_SNAPSHOT_VALID) == 0U || (c.config_flags & CAN_IRQ_CONTEXT_VALID) == 0U ||
        r.uptime_s != c.uptime_s || r.timer_us != c.timer_us) return;
    char line[896];
    std::snprintf(line, sizeof(line),
      "Panda CAN IRQ context v=1 slot=%u irq=%u mcu_uptime_s=%u mcu_timer_us=%u "
      "btr=0x%08x mcr=0x%08x safety_mode=%u safety_param=%u init_phase=%u config_flags=0x%x "
      "pb_moder=0x%08x pb_afr0=0x%08x pb_afr1=0x%08x pb_odr=0x%08x pc_odr=0x%08x "
      "host_observed_ns=%llu host_reported_ns=%llu host_mcu_epoch=%llu joined=1 phase=before_handler source=%s",
      unsigned(slot), r.irq, c.uptime_s, c.timer_us, c.btr, c.mcr, c.safety_mode, c.safety_param,
      c.init_phase, c.config_flags, c.pb_moder, c.pb_afr0, c.pb_afr1, c.pb_odr, c.pc_odr,
      static_cast<unsigned long long>(context_observed_ns[slot]), static_cast<unsigned long long>(now),
      static_cast<unsigned long long>(mcu_epoch),
      cached ? "mcu_b6_context_cache" : "mcu_b6_context");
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
      static_cast<unsigned long long>(now), from_debug[slot] ? (cached ? "mcu_b6_cache" : "mcu_b6_retained") :
        (cached ? "offroad_cache" : "offroad_usb"));
    report(std::string(line));
    report_context(slot, now, cached, report);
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
  bool raw_ignition_known = false, raw_ignition_on = false;
  uint16_t requested_slots = 0, attempted_slots = 0, debug_seen_slots = 0;
  uint32_t seen_faults = 0;
  uint32_t last_uptime = 0;
  uint8_t index = 0;
  uint64_t next_read_ns = 0, next_error_ns = 0, session_ns = 0;
  uint64_t mcu_epoch = 0;
  std::array<can_irq_snapshot_t, CAN_IRQ_SNAPSHOT_COUNT> records{};
  std::array<can_irq_context_t, CAN_IRQ_SNAPSHOT_COUNT> contexts{};
  std::array<uint64_t, CAN_IRQ_SNAPSHOT_COUNT> context_observed_ns{};
  std::array<bool, CAN_IRQ_SNAPSHOT_COUNT> from_debug{};
  std::array<uint64_t, CAN_IRQ_SNAPSHOT_COUNT> observed_ns{};
};
