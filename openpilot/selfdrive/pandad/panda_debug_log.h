#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <string>
#include <string_view>

#include "selfdrive/pandad/can_irq_debug_parser.h"

// Only pandad's existing debug reader feeds this host cache. No USB or files.
// Debug text is not an MCU snapshot or an acknowledgement of log delivery.
class PandaDebugLog {
public:
  static constexpr size_t CHUNK_BYTES = 1024, LINE_BYTES = 512, MAX_LINES = 32;
  static constexpr uint64_t RETAIN_NS = 300000000000ULL;

  void observe_uptime(uint32_t uptime) {
    if (have_uptime && uptime < last_uptime) {
      cleared_on_reset += lines.size();
      partial_dropped += partial.size();
      lines.clear();
      partial.clear();
      discarding = false;
      epoch++;
      active = false;
      requested = true;
    }
    have_uptime = true;
    last_uptime = uptime;
  }

  template <typename Irq>
  void append(std::string_view data, uint64_t now, Irq irq) {
    append(data, now, irq, [](const can_irq_snapshot_t &, uint64_t) { return CanIrqDiagnostics::DebugRecordResult::ADDED; });
  }

  template <typename Irq, typename Capture>
  void append(std::string_view data, uint64_t now, Irq irq, Capture capture) {
    append(data, now, irq, capture, [](uint8_t, uint32_t, const can_irq_context_t &, uint64_t) {
      return CanIrqDiagnostics::DebugRecordResult::ADDED;
    });
  }

  template <typename Irq, typename Capture, typename Context>
  void append(std::string_view data, uint64_t now, Irq irq, Capture capture, Context context) {
    if (closed) return;
    expire(now);
    // Existing reader result only: no extra USB transaction. Empty strings
    // mean no payload delivered here, not necessarily an empty MCU buffer.
    reader_polls++;
    reader_bytes += data.size();
    if (!data.empty()) {
      if (!first_payload_ns) first_payload_ns = now;
      last_payload_ns = now;
    }
    const size_t count = std::min(data.size(), CHUNK_BYTES);
    for (size_t i = 0; i < count; i++) {
      const char c = data[i];
      if (c == '\r') continue;
      if (c == '\n') {
        if (!discarding && interesting(partial)) {
          unsigned number, fault, calls, limit, window;
          if (std::sscanf(partial.c_str(), "CAN IRQ rate first: irq=0x%x fault=0x%x count=0x%x limit=0x%x window=0x%x",
                          &number, &fault, &calls, &limit, &window) == 5 && calls > limit && limit > 0) irq(number);
          const bool is_context = partial.rfind(CAN_IRQ_CONTEXT_PREFIX, 0) == 0;
          if (partial.rfind(CAN_IRQ_DEBUG_PREFIX, 0) == 0 || is_context) {
            CanIrqDebugRecord parsed;
            CanIrqDebugContext companion;
            if (is_context ? !parse_can_irq_context(partial, companion) : !parse_can_irq_debug(partial, parsed)) {
              invalid_records++;
              partial.clear();
              discarding = false;
              continue;
            }
            const auto accepted = is_context ? context(companion.slot, companion.irq, companion.record, now) : capture(parsed.record, now);
            if (accepted != CanIrqDiagnostics::DebugRecordResult::ADDED) {
              if (accepted == CanIrqDiagnostics::DebugRecordResult::CONFLICT) conflicting_records++;
              else if (accepted == CanIrqDiagnostics::DebugRecordResult::INVALID) invalid_records++;
              else duplicate_records++;
              partial.clear();
              discarding = false;
              continue;
            }
          }
          bool duplicate = false;
          for (const auto &line : lines) duplicate |= line.text == partial;
          if (duplicate) duplicates++;
          else if (lines.size() == MAX_LINES) { queue_dropped++; queue_dropped_bytes += partial.size(); }
          else lines.push_back({partial, ++sequence, partial_ns, now});
        }
        partial.clear();
        discarding = false;
      } else if (!discarding) {
        if (partial.empty()) partial_ns = now;
        if (partial.size() < LINE_BYTES && c != '\0') partial += c;
        else {
          truncated++;
          partial_dropped += partial.size() + 1;
          partial.clear();
          discarding = true;
        }
      } else {
        partial_dropped++;
      }
    }
    if (count != data.size()) {
      input_dropped += data.size() - count;
      partial_dropped += partial.size();
      partial.clear();
      discarding = true;  // Do not join across missing bytes.
    }
  }

  template <typename Report>
  void poll(uint64_t now, bool onroad, bool logger_running, Report report) {
    if (closed) return;
    expire(now);
    if (onroad && (!was_onroad || (logger_running && !was_ready))) requested = true;
    was_onroad = onroad;
    was_ready = logger_running;
    if (!onroad) { active = false; return; }
    if (!logger_running) return;
    if (requested && !active && now >= next_start_ns) {
      active = true;
      requested = false;
      pass = 1;
      cursor = 0;
      next_emit_ns = now;
      next_start_ns = now + 30000000000ULL;
      if (!session_ns) session_ns = now;
    }
    if (!active || now < next_emit_ns) return;
    next_emit_ns = now + 100000000ULL;
    unsigned emitted = 0;
    for (const auto &line : lines) {
      if (line.sequence <= cursor) continue;
      char text[1024];
      std::snprintf(text, sizeof(text),
        "Panda initial debug retained host_session_ns=%llu host_mcu_epoch=%llu cache_seq=%llu host_observed_ns=%llu "
        "host_completed_ns=%llu host_reported_ns=%llu source=host_boot_cache complete=1 replay_pass=%u text=%s",
        static_cast<unsigned long long>(session_ns), static_cast<unsigned long long>(epoch),
        static_cast<unsigned long long>(line.sequence), static_cast<unsigned long long>(line.observed_ns),
        static_cast<unsigned long long>(line.completed_ns), static_cast<unsigned long long>(now), pass, line.text.c_str());
      report(std::string(text));
      cursor = line.sequence;
      if (++emitted == 4) return;
    }
    if (pass == 1) { pass = 2; cursor = 0; next_emit_ns = now + 2000000000ULL; }
    else { active = false; summary(now, false, report); }
  }

  template <typename Report>
  void finish(uint64_t now, Report report) {
    if (closed) return;
    closed = true;
    if (interesting(partial)) {
      char text[1024];
      std::snprintf(text, sizeof(text),
        "Panda initial debug incomplete host_mcu_epoch=%llu host_observed_ns=%llu host_reported_ns=%llu "
        "complete=0 source=host_partial text=%s", static_cast<unsigned long long>(epoch),
        static_cast<unsigned long long>(partial_ns), static_cast<unsigned long long>(now), partial.c_str());
      report(std::string(text));
    }
    partial_dropped += partial.size();
    partial.clear();
    active = false;
    summary(now, true, report);
  }

private:
  struct Line { std::string text; uint64_t sequence, observed_ns, completed_ns; };
  static bool interesting(const std::string &line) {
    return line.rfind("CAN IRQ rate first", 0) == 0 || line.rfind("Temporary fault occurred", 0) == 0 ||
           line.rfind(CAN_IRQ_DEBUG_PREFIX, 0) == 0 || line.rfind(CAN_IRQ_CONTEXT_PREFIX, 0) == 0 ||
           line.rfind(CAN_SERVICE_DEBUG_PREFIX, 0) == 0;
  }
  void expire(uint64_t now) {
    if (!partial.empty() && now >= partial_ns && now - partial_ns >= RETAIN_NS) {
      partial_dropped += partial.size();
      partial.clear();
      discarding = true;
      expired_partials++;
    }
    while (!lines.empty() && now >= lines.front().observed_ns && now - lines.front().observed_ns >= RETAIN_NS) {
      lines.pop_front();
      expired++;
    }
  }
  template <typename Report>
  void summary(uint64_t now, bool closing, Report report) {
    char text[1024];
    std::snprintf(text, sizeof(text),
      "Panda initial debug summary host_reported_ns=%llu host_mcu_epoch=%llu closing=%u retained=%zu queue_dropped=%llu "
      "queue_dropped_bytes=%llu input_dropped=%llu truncated_lines=%llu partial_dropped_bytes=%llu duplicate_lines=%llu expired=%llu "
      "cleared_on_reset=%llu expired_partials=%llu invalid_records=%llu duplicate_records=%llu conflicting_records=%llu "
      "reader_polls=%llu reader_bytes=%llu first_payload_ns=%llu last_payload_ns=%llu mcu_debug_loss=unknown delivery=best_effort",
      static_cast<unsigned long long>(now), static_cast<unsigned long long>(epoch), unsigned(closing), lines.size(),
      static_cast<unsigned long long>(queue_dropped), static_cast<unsigned long long>(queue_dropped_bytes),
      static_cast<unsigned long long>(input_dropped),
      static_cast<unsigned long long>(truncated), static_cast<unsigned long long>(partial_dropped),
      static_cast<unsigned long long>(duplicates), static_cast<unsigned long long>(expired),
      static_cast<unsigned long long>(cleared_on_reset), static_cast<unsigned long long>(expired_partials),
      static_cast<unsigned long long>(invalid_records), static_cast<unsigned long long>(duplicate_records),
      static_cast<unsigned long long>(conflicting_records), static_cast<unsigned long long>(reader_polls),
      static_cast<unsigned long long>(reader_bytes), static_cast<unsigned long long>(first_payload_ns), static_cast<unsigned long long>(last_payload_ns));
    report(std::string(text));
  }
  std::deque<Line> lines;
  std::string partial;
  bool closed = false, have_uptime = false, discarding = false, was_onroad = false, was_ready = false, active = false, requested = false;
  uint32_t last_uptime = 0;
  unsigned pass = 0;
  uint64_t epoch = 0, sequence = 0, partial_ns = 0, cursor = 0, next_emit_ns = 0, next_start_ns = 0, session_ns = 0;
  uint64_t reader_polls = 0, reader_bytes = 0, first_payload_ns = 0, last_payload_ns = 0;
  uint64_t invalid_records = 0, duplicate_records = 0, conflicting_records = 0;
  uint64_t queue_dropped = 0, queue_dropped_bytes = 0, input_dropped = 0, truncated = 0, partial_dropped = 0, duplicates = 0, expired = 0, cleared_on_reset = 0, expired_partials = 0;
};
