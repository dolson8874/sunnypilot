#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <vector>
#include <libusb-1.0/libusb.h>

#include "panda/board/health.h"
#include "selfdrive/pandad/can_irq_diagnostics.h"

static constexpr unsigned control_timeout_ms = 100;
static int usb_result = LIBUSB_ERROR_TIMEOUT;
static unsigned usb_calls = 0, heartbeat_calls = 0;
static std::vector<std::string> reports;
static health_t health{};
static bool linked = true;
static void report_log(const char *, const char *line) { reports.emplace_back(line); }
static void error_log(const char *, ...) {}
#define LOGW(...) report_log(__VA_ARGS__)
#define LOGE(...) error_log(__VA_ARGS__)
#define LOGE_100(...) error_log(__VA_ARGS__)

extern "C" const char * LIBUSB_CALL libusb_error_name(int) { return "mock"; }
extern "C" int LIBUSB_CALL libusb_control_transfer(libusb_device_handle *, uint8_t, uint8_t request,
    uint16_t, uint16_t, unsigned char *data, uint16_t length, unsigned int) {
  usb_calls++;
  if (request == 0xd2 && usb_result == int(sizeof(health))) {
    assert(length == sizeof(health));
    std::memcpy(data, &health, sizeof(health));
  }
  return usb_result;
}

class PandaUsbHandle {
public:
  std::atomic<bool> connected = true, comms_healthy = true;
  libusb_device_handle *device = nullptr;
  void mark_failed(const char *, uint8_t, int, int, unsigned, int);
  int control_read(uint8_t, uint16_t, uint16_t, unsigned char *, uint16_t, unsigned = 0);
  int can_irq_diagnostic_read(uint16_t, unsigned char *, uint16_t);
};

namespace cereal::PandaState {
enum class PandaType { DOS, RED_PANDA };
}
struct PubMaster {};
class Panda {
public:
  cereal::PandaState::PandaType hw_type = cereal::PandaState::PandaType::DOS;
  PandaUsbHandle usb;
  PandaUsbHandle *handle = &usb;
  CanIrqDiagnostics can_irq_diagnostics{true};
  bool connected() const { return linked && usb.connected; }
  void send_heartbeat(bool, bool) { heartbeat_calls++; }
  std::optional<health_t> get_state();
  std::optional<can_health_t> get_can_state(uint16_t);
  void poll_can_irq_diagnostics(uint64_t, bool, std::optional<bool>);
};

// Publisher/CAN-health handling is isolated here; the production state helper,
// optional guard, health reader and USB methods below are compiled unchanged.
static std::optional<bool> send_panda_states(PubMaster *, Panda *panda, bool, bool, bool) {
  auto result = panda->get_state();
  return result ? std::make_optional((result->flags_pkt & HEALTH_FLAG_IGNITION_LINE) != 0U) : std::nullopt;
}
#include "irq_lifecycle_under_test.h"

int main(int argc, char **argv) {
  assert(argc == 2);
  int test = std::stoi(argv[1]);
  static_assert(sizeof(health_t) == 49);
  Panda panda;
  if (test == 14) {
    unsigned long long now;
    unsigned onroad;
    int ignition;
    while (std::scanf("%llu %u %d", &now, &onroad, &ignition) == 3) {
      std::optional<bool> observed;
      if (ignition >= 0) observed = ignition != 0;
      panda.poll_can_irq_diagnostics(now, onroad != 0, observed);
    }
    std::printf("optional_usb_calls=%u\n", usb_calls);
    return 0;
  }
  if (test < 9) {
    bool onroad = test >= 3 && test < 6;
    std::optional<bool> ignition;
    if (test % 3 != 0) ignition = test % 3 == 1;
    if (test == 6) panda.hw_type = cereal::PandaState::PandaType::RED_PANDA;
    if (test == 7) linked = false;
    if (test == 8) ignition = false;
    for (uint64_t i = 1; i <= 100; i++) panda.poll_can_irq_diagnostics(i * 1000000000ULL, onroad, ignition);
    // Only test 2 and 8 are known idle DOS connections. Their first timeout
    // suspends further traffic; all other contexts perform no optional read.
    assert(usb_calls == ((test == 2 || test == 8) ? 1U : 0U));
    return 0;
  }
  if (test == 9 || test == 10) {
    usb_result = sizeof(health);
    health.flags_pkt = test == 9 ? HEALTH_FLAG_IGNITION_LINE : 0U;
    auto ignition = process_panda_state(&panda, nullptr, false, false, true, false, false);
    assert(ignition.has_value() && *ignition == (test == 9));
    assert(heartbeat_calls == 1);
    return 0;
  }
  if (test == 11 || test == 12) {
    usb_result = test == 11 ? 0 : 48;
    auto ignition = process_panda_state(&panda, nullptr, false, false, false, false, false);
    assert(!ignition.has_value() && heartbeat_calls == 0);
    auto count = usb_calls;
    panda.poll_can_irq_diagnostics(1000000000ULL, false, ignition);
    assert(usb_calls == count);
    return 0;
  }
  assert(test == 13);
  usb_result = LIBUSB_ERROR_OVERFLOW;
  auto ignition = process_panda_state(&panda, nullptr, false, false, true, false, false);
  assert(!ignition.has_value() && !panda.usb.connected && !panda.usb.comms_healthy);
  auto count = usb_calls;
  panda.poll_can_irq_diagnostics(1000000000ULL, false, ignition);
  assert(!panda.get_state().has_value() && usb_calls == count);
  // Reconnection is a fresh object, not a flag reset or old request retry.
  Panda reconnected;
  usb_result = sizeof(health);
  assert(reconnected.get_state().has_value() && usb_calls == count + 1);
  assert(panda.usb.connected == false && reconnected.usb.connected == true);
}
