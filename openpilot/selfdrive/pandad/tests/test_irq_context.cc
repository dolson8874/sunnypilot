#include <cassert>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>
#include "selfdrive/pandad/panda_debug_log.h"

static std::string replace(std::string s, const std::string &a, const std::string &b) {
  const auto i = s.find(a); assert(i != std::string::npos); s.replace(i, a.size(), b); return s;
}

int main(int argc, char **argv) {
  assert(argc == 3);
  const int test = std::stoi(argv[1]);
  std::ifstream f(argv[2]);
  const std::string text((std::istreambuf_iterator<char>(f)), {});
  const auto middle = text.find('\n', 1);
  assert(middle != std::string::npos && text.back() == '\n');
  const auto base = text.substr(1, middle - 1);
  const auto companion = text.substr(middle + 1, text.size() - middle - 2);
  CanIrqDebugRecord parsed; CanIrqDebugContext context;
  assert(parse_can_irq_debug(base, parsed));
  assert(parse_can_irq_context(companion, context));
  assert(context.slot == 5 && context.irq == 66 && context.record.btr == 0x81080004);
  assert(context.record.timer_us == parsed.record.timer_us && context.record.config_flags == 11);
  using Result = CanIrqDiagnostics::DebugRecordResult;

  if (test == 0) {
    // Every split, then ordinary USB-sized chunks: no line-boundary assumption.
    for (size_t cut = 0; cut <= text.size(); cut++) {
      CanIrqDiagnostics diag; PandaDebugLog logs; std::vector<std::string> reports;
      auto report = [&](const std::string &s) { reports.push_back(s); };
      auto accept = [&](const can_irq_snapshot_t &r, uint64_t now) { return diag.observe_debug_record(r, now, report); };
      auto accept_context = [&](uint8_t slot, uint32_t irq, const can_irq_context_t &c, uint64_t now) {
        return diag.observe_debug_context(slot, irq, c, now, report);
      };
      auto feed = [&](std::string_view part, uint64_t now) {
        for (size_t i = 0; i < part.size(); i += 64) logs.append(part.substr(i, 64), now, [](uint32_t) {}, accept, accept_context);
      };
      diag.observe_health(30, 8, true); logs.observe_uptime(30); diag.observe_onroad(true);
      feed(std::string_view(text).substr(0, cut), 100);
      feed(std::string_view(text).substr(cut), 101);
      assert(reports.size() == 2 && reports[1].find("joined=1") != std::string::npos);
      assert(reports[1].find("host_mcu_epoch=0") != std::string::npos);
      assert(reports[1].find("btr=0x81080004") != std::string::npos);
      unsigned reads = 0;
      diag.poll(200, true, [&](uint16_t, uint8_t *, uint16_t) { reads++; return 0; }, report);
      assert(reads == 0 && reports.size() == 4);
      assert(reports.back().find("source=mcu_b6_context_cache") != std::string::npos);
      for (int i = 0; i < 40; i++) logs.poll(1000000000ULL + i * 100000000ULL, true, true, report);
      assert(reports.back().find("truncated_lines=0") != std::string::npos);
    }
  } else if (test == 1) {
    CanIrqDiagnostics diag; std::vector<std::string> reports;
    auto report = [&](const std::string &s) { reports.push_back(s); };
    assert(diag.observe_debug_context(5, 66, context.record, 10, report) == Result::ADDED);
    assert(reports.empty());  // A companion alone cannot assert a join.
    assert(diag.observe_debug_record(parsed.record, 11, report) == Result::ADDED);
    assert(reports.size() == 2);
    assert(diag.observe_debug_context(5, 66, context.record, 12, report) == Result::DUPLICATE);
    auto changed = context.record; changed.btr = 0;
    assert(diag.observe_debug_context(5, 66, changed, 13, report) == Result::CONFLICT);
    assert(reports.size() == 2);
    CanIrqDiagnostics other;
    changed = context.record; changed.timer_us++;
    assert(other.observe_debug_context(5, 66, changed, 14, report) == Result::ADDED);
    assert(other.observe_debug_record(parsed.record, 15, report) == Result::ADDED);
    assert(reports.size() == 3);  // Different observation: base only, no join.
    CanIrqDiagnostics base_first;
    base_first.observe_debug_record(parsed.record, 16, report);
    assert(base_first.observe_debug_context(5, 66, changed, 17, report) == Result::CONFLICT);
  } else if (test == 2) {
    std::vector<std::string> bad = {
      companion + " tail", companion.substr(0, companion.size() - 1),
      replace(companion, "slot=0x00000005", "slot=0x00000105"),
      replace(companion, "irq=0x00000042", "irq=0x00000041"),
      replace(companion, "pass=0x00000001", "pass=0x00000003"),
      replace(companion, "config_flags=0x0000000b", "config_flags=0x0000001b"),
      replace(companion, "config_flags=0x0000000b", "config_flags=0x00000003"),
      replace(companion, "init_phase=0x00000003", "init_phase=0x00000005"),
      replace(companion, "safety_param=0x00000007", "safety_param=0x00010000"),
      replace(companion, "btr=0x81080004", "btr=800"), std::string(513, 'x'),
    };
    PandaDebugLog logs; unsigned accepts = 0;
    for (const auto &s : bad) {
      assert(!parse_can_irq_context(s, context));
      logs.append(s + "\n", 1, [](uint32_t) {}, [](const can_irq_snapshot_t &, uint64_t) { assert(false); return Result::INVALID; },
        [&](uint8_t, uint32_t, const can_irq_context_t &, uint64_t) { accepts++; return Result::ADDED; });
    }
    assert(accepts == 0);
  } else if (test == 3) {
    CanIrqDiagnostics diag; PandaDebugLog logs; std::vector<std::string> reports;
    auto report = [&](const std::string &s) { reports.push_back(s); };
    auto accept = [&](const can_irq_snapshot_t &r, uint64_t now) { return diag.observe_debug_record(r, now, report); };
    auto accept_context = [&](uint8_t slot, uint32_t irq, const can_irq_context_t &c, uint64_t now) {
      return diag.observe_debug_context(slot, irq, c, now, report);
    };
    diag.observe_health(40, 8, false); logs.observe_uptime(40);
    logs.append(companion.substr(0, 100), 10, [](uint32_t) {}, accept, accept_context);
    diag.observe_health(1, 8, false); logs.observe_uptime(1);
    logs.append(companion.substr(100) + "\n", 11, [](uint32_t) {}, accept, accept_context);
    assert(reports.empty());
    logs.append(text, 12, [](uint32_t) {}, accept, accept_context);
    assert(reports.size() == 2 && reports[1].find("host_mcu_epoch=1") != std::string::npos);
    logs.append(companion + "\n", 13, [](uint32_t) {}, accept, accept_context);
    logs.finish(14, report);
    assert(reports.back().find("duplicate_records=1") != std::string::npos);
  } else if (test == 4) {
    CanIrqDiagnostics diag; PandaDebugLog logs; std::vector<std::string> reports;
    auto report = [&](const std::string &s) { reports.push_back(s); };
    for (int i = 0; i < 40; i++) logs.append("Temporary fault occurred: " + std::to_string(i) + "\n", 1, [](uint32_t) {});
    logs.append(text, 2, [](uint32_t) {},
      [&](const can_irq_snapshot_t &r, uint64_t now) { return diag.observe_debug_record(r, now, report); },
      [&](uint8_t slot, uint32_t irq, const can_irq_context_t &c, uint64_t now) { return diag.observe_debug_context(slot, irq, c, now, report); });
    assert(reports.size() == 2);  // Canonical records survive text queue overflow.
    logs.finish(3, report); logs.finish(4, report);
    assert(reports.size() == 3 && reports.back().find("queue_dropped=10") != std::string::npos);
  } else assert(false);
}
