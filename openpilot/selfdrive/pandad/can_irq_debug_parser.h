#pragma once

#include <cstdint>
#include <string_view>
#include "selfdrive/pandad/can_irq_diagnostics.h"

inline bool parse_can_irq_hex(std::string_view text, size_t &position, std::string_view key, uint32_t &value) {
  if (text.substr(position, 1) != " ") return false;
  position++;
  if (text.substr(position, key.size()) != key) return false;
  position += key.size();
  if (text.substr(position, 3) != "=0x") return false;
  position += 3;
  if (text.size() - position < 8) return false;
  value = 0;
  for (unsigned i = 0; i < 8; i++) {
    const char c = text[position++];
    unsigned digit;
    if (c >= '0' && c <= '9') digit = c - '0';
    else if (c >= 'a' && c <= 'f') digit = c - 'a' + 10;
    else if (c >= 'A' && c <= 'F') digit = c - 'A' + 10;
    else return false;
    value = (value << 4) | digit;
  }
  return true;
}

struct CanIrqDebugRecord {
  can_irq_snapshot_t record{};
  uint32_t pass = 0;
};

// Exact bounded diagnostic text, not a vehicle signal decoder. Never accept
// partial fields, decimal guesses or trailing data as a complete RAM snapshot.
inline bool parse_can_irq_debug(std::string_view text, CanIrqDebugRecord &out) {
  if (text.size() > CAN_IRQ_DEBUG_LINE_BYTES || text.substr(0, sizeof(CAN_IRQ_DEBUG_PREFIX) - 1) != CAN_IRQ_DEBUG_PREFIX) return false;
  size_t position = sizeof(CAN_IRQ_DEBUG_PREFIX) - 1;
  auto field = [&](std::string_view key, uint32_t &value) { return parse_can_irq_hex(text, position, key, value); };
  can_irq_snapshot_t r{};
  r.magic = CAN_IRQ_SNAPSHOT_MAGIC;
  r.version = CAN_IRQ_SNAPSHOT_VERSION;
  r.size = sizeof(r);
  uint32_t slot = 0, flags = 0, pass = 0;
  // Packed members may be unaligned: parse through an aligned temporary.
  uint32_t values[14]{};
  if (!(field("slot", slot) && field("pass", pass) && field("irq", values[0]) && field("fault", values[1]) &&
        field("count", values[2]) && field("limit", values[3]) && field("window", values[4]) && field("uptime_s", values[5]) &&
        field("timer_us", values[6]) && field("ier", values[7]) && field("rf0r", values[8]) && field("msr", values[9]) &&
        field("esr", values[10]) && field("nvic_enabled", values[11]) && field("nvic_pending", values[12]) &&
        field("flags", flags) && field("can_number", values[13])) || position != text.size() ||
      slot >= CAN_IRQ_SNAPSHOT_COUNT || flags > 255 || pass == 0 || pass > CAN_IRQ_DEBUG_PASSES) return false;
  r.index = slot; r.flags = flags;
  r.irq = values[0]; r.fault = values[1]; r.count = values[2]; r.limit = values[3]; r.window = values[4];
  r.uptime_s = values[5]; r.timer_us = values[6]; r.ier = values[7]; r.rf0r = values[8]; r.msr = values[9];
  r.esr = values[10]; r.nvic_enabled = values[11]; r.nvic_pending = values[12]; r.can_number = values[13];
  if (!CanIrqDiagnostics::valid_record(r, slot)) return false;
  out.record = r;
  out.pass = pass;
  return true;
}

struct CanIrqDebugContext {
  can_irq_context_t record{};
  uint32_t slot = 0, irq = 0, pass = 0;
};

inline bool parse_can_irq_context(std::string_view text, CanIrqDebugContext &out) {
  if (text.size() > CAN_IRQ_DEBUG_LINE_BYTES || text.substr(0, sizeof(CAN_IRQ_CONTEXT_PREFIX) - 1) != CAN_IRQ_CONTEXT_PREFIX) return false;
  size_t position = sizeof(CAN_IRQ_CONTEXT_PREFIX) - 1;
  auto field = [&](std::string_view key, uint32_t &value) { return parse_can_irq_hex(text, position, key, value); };
  CanIrqDebugContext parsed;
  auto &c = parsed.record;
  if (!(field("slot", parsed.slot) && field("pass", parsed.pass) && field("irq", parsed.irq) &&
        field("uptime_s", c.uptime_s) && field("timer_us", c.timer_us) && field("btr", c.btr) &&
        field("mcr", c.mcr) && field("safety_mode", c.safety_mode) && field("safety_param", c.safety_param) &&
        field("init_phase", c.init_phase) && field("config_flags", c.config_flags) &&
        field("pb_moder", c.pb_moder) && field("pb_afr0", c.pb_afr0) && field("pb_afr1", c.pb_afr1) &&
        field("pb_odr", c.pb_odr) && field("pc_odr", c.pc_odr)) || position != text.size() ||
      parsed.slot >= CAN_IRQ_SNAPSHOT_COUNT || parsed.pass == 0 || parsed.pass > CAN_IRQ_DEBUG_PASSES ||
      !CanIrqDiagnostics::valid_context(c, parsed.slot, parsed.irq)) return false;
  out = parsed;
  return true;
}
