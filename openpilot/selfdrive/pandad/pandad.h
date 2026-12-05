#pragma once

#include <string>
#include <utility>

#include "common/params.h"
#include "selfdrive/pandad/panda.h"

void pandad_main_thread(std::string serial, const std::string &red_serial = {});

// deprecated devices
static const std::vector<cereal::PandaState::PandaType> SUPPORTED_PANDA_TYPES = {
  cereal::PandaState::PandaType::DOS,
  cereal::PandaState::PandaType::RED_PANDA,
  cereal::PandaState::PandaType::TRES,
  cereal::PandaState::PandaType::CUATRO,
};


class PandaSafety {
public:
  PandaSafety(Panda *panda) : panda_(panda) {}
  // A false result requires ending the session and stopping the Panda heartbeat.
  bool configureSafetyMode(bool is_onroad, bool ignition_on);
  static std::pair<cereal::CarParams::SafetyModel, uint16_t> getSafetyConfig(
      cereal::CarParams::Reader car_params, cereal::PandaState::PandaType panda_type = cereal::PandaState::PandaType::UNKNOWN);
  bool getOffroadMode();

private:
  bool updateMultiplexingMode();
  std::vector<std::string> fetchCarParams();
  bool setSafetyMode(const std::vector<std::string> &params_string);

  bool initialized_ = false;
  bool log_once_ = false;
  bool safety_configured_ = false;
  bool prev_obd_multiplexing_ = false;
  Panda *panda_;
  Params params_;
};
