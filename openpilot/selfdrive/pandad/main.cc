#include <cassert>
#include <string_view>

#include "selfdrive/pandad/pandad.h"
#include "common/swaglog.h"
#include "common/util.h"
#include "common/hardware/hw.h"

int main(int argc, char *argv[]) {
  LOGW("starting pandad");

  if (!Hardware::PC()) {
    int err;
    err = util::set_realtime_priority(54);
    assert(err == 0);
    err = util::set_core_affinity({3});
    assert(err == 0);
  }

  std::string serial = (argc > 1) ? argv[1] : "";
  if (argc == 4 && std::string_view(argv[2]) == "--tici-red-panda" && !serial.empty() && argv[3][0] != '\0') {
    if (Hardware::get_device_type() != cereal::InitData::DeviceType::TICI) return 1;
    pandad_main_thread(serial, argv[3]);
  } else if (argc <= 2) {
    pandad_main_thread(serial);
  } else {
    return 1;
  }
  return 0;
}
