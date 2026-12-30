#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <string>

#include "tools/cabana/core/can_data.h"
#include "tools/cabana/dbc/dbc.h"

// Store the DBC name, not a Signal pointer that an edit/reload can invalidate.
struct SignalValueFilter {
  enum class Compare { Greater, Equal, NotEqual, Less };
  std::string signal_name;
  Compare compare = Compare::Equal;
  double value = 0;

  bool active() const { return !signal_name.empty(); }
  bool operator==(const SignalValueFilter &other) const {
    return signal_name == other.signal_name && compare == other.compare && value == other.value;
  }
  static bool fits(const cabana::Signal &sig, size_t size) {
    if (sig.size <= 0 || sig.start_bit < 0) return false;
    const int last = sig.is_little_endian ? sig.start_bit + sig.size - 1 : flipBitPos(sig.start_bit) + sig.size - 1;
    return last >= 0 && static_cast<size_t>(last / 8) < size;
  }
  bool matches(const cabana::Msg *msg, const uint8_t *data, size_t size) const {
    if (!active()) return true;
    const auto *sig = msg ? msg->sig(signal_name) : nullptr;
    double decoded = 0;
    if (!sig || !fits(*sig, size) || (sig->multiplexor && !fits(*sig->multiplexor, size)) ||
        !std::isfinite(value) || !sig->getValue(data, size, &decoded) || !std::isfinite(decoded)) return false;
    switch (compare) {
      case Compare::Greater: return decoded > value;
      case Compare::Equal: return decoded == value;
      case Compare::NotEqual: return decoded != value;
      case Compare::Less: return decoded < value;
    }
    return false;
  }
  std::string text() const {
    const char *op = compare == Compare::Greater ? ">" : compare == Compare::Equal ? "=" : compare == Compare::NotEqual ? "!=" : "<";
    return signal_name + " " + op + " " + doubleToString(value);
  }
};

// Main-thread display cache. Only accepted samples contribute to live colors and
// bit-flip counts. Replay seeks and event-history replacement must rebuild it.
struct FilteredMessageData {
  CanData data;
  size_t next = 0;
  uint64_t through = 0;
  double first_sec = 0;

  void reset() { *this = {}; }
  void update(const std::vector<const CanEvent *> &events, const MessageId &id, const cabana::Msg *msg,
              const SignalValueFilter &filter, uint64_t now, const std::function<double(uint64_t)> &to_seconds, double speed) {
    if (now < through || next > events.size()) reset();
    through = now;
    const std::vector<uint8_t> no_mask;
    for (; next < events.size() && events[next]->mono_time <= now; ++next) {
      const auto *event = events[next];
      if (event->src != id.source || event->address != id.address || !filter.matches(msg, event->dat, event->size)) continue;
      const double sec = to_seconds(event->mono_time);
      if (!data.count) first_sec = sec;
      const double frequency = sec > first_sec ? data.count / (sec - first_sec) : 1.0;
      data.compute(id, event->dat, event->size, sec, speed, no_mask, frequency);
    }
  }
};
