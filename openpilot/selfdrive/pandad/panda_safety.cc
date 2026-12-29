#include "selfdrive/pandad/pandad.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "common/swaglog.h"
#include "selfdrive/car/landrover/diagnostic_query.h"

bool PandaSafety::configureSafetyMode(bool is_onroad, bool ignition_on) {
  using Model = cereal::CarParams::SafetyModel;
  if (!is_onroad) {
    initialized_ = false;
    safety_configured_ = false;
    log_once_ = false;
    return true;
  }

  const bool external_red = panda_->hw_type == cereal::PandaState::PandaType::RED_PANDA;
  if (safety_configured_ || (external_red && !ignition_on) || !updateMultiplexingMode()) {
    return true;
  }

  auto car_params = fetchCarParams();
  if (car_params.empty()) {
    return true;
  }
  LOGW("got %lu bytes CarParams", car_params[0].size());
  LOGW("got %lu bytes CarParamsSP", car_params[1].size());
  if (!setSafetyMode(car_params)) {
    if (!panda_->set_safety_model(Model::NO_OUTPUT)) {
      LOGE("KA4 Red Panda: could not restore NO_OUTPUT");
    }
    return false;
  }
  safety_configured_ = true;
  return true;
}

bool PandaSafety::updateMultiplexingMode() {
  const bool normal_can1 = landrover::reserves_normal_can1(params_.get("CarPlatformBundle"), params_.getBool("DefenderCan1Reserved"));
  bool requested = params_.getBool("ObdMultiplexingEnabled");
  if (normal_can1 && requested) {
    // Do not apply a stale OBD ON value even before card starts its first VIN query.
    params_.remove("ObdMultiplexingApplied");
    if (params_.putBool("ObdMultiplexingEnabled", false) != 0) return false;
    requested = false;
  }
  const std::string applied = params_.get("ObdMultiplexingApplied");
  if (!initialized_ || requested != prev_obd_multiplexing_ || applied != (requested ? "1" : "0")) {
    if (!initialized_ || normal_can1) {
      params_.remove("ObdMultiplexingApplied");
    }

    // Publish the actual mode even if this Panda connected while OFF was already requested.
    const uint16_t safety_param = requested ? 0U : 1U;
    if (!panda_->set_safety_model(cereal::CarParams::SafetyModel::ELM327, safety_param)) {
      return false;
    }
    if (normal_can1) {
      // Confirm the MCU mode after the control write, not merely the requested Params value.
      const auto health = panda_->get_state();
      if (!health || health->safety_mode_pkt != static_cast<uint8_t>(cereal::CarParams::SafetyModel::ELM327) ||
          health->safety_param_pkt != safety_param) {
        LOGE("Defender: normal CAN1 mode readback unavailable or mismatched; FW query remains blocked");
        return false;
      }
    }
    if (params_.putBool("ObdMultiplexingApplied", requested) != 0) {
      return false;
    }
    prev_obd_multiplexing_ = requested;
    initialized_ = true;
  }
  return true;
}

// TODO-SP: Use structs instead of vector
std::vector<std::string> PandaSafety::fetchCarParams() {
  if (!params_.getBool("FirmwareQueryDone")) {
    return {};
  }

  if (!log_once_) {
    LOGW("Finished FW query, Waiting for params to set safety model");
    log_once_ = true;
  }

  if (!params_.getBool("ControlsReady")) {
    return {};
  }
  auto car_params = params_.get("CarParams");
  auto car_params_sp = params_.get("CarParamsSP");
  if (car_params.empty() || car_params_sp.empty()) {
    return {};
  }
  return {car_params, car_params_sp};
}

std::pair<cereal::CarParams::SafetyModel, uint16_t> PandaSafety::getSafetyConfig(
    cereal::CarParams::Reader car_params, cereal::PandaState::PandaType panda_type) {
  using Model = cereal::CarParams::SafetyModel;
  using PandaType = cereal::PandaState::PandaType;
  const auto configs = car_params.getSafetyConfigs();
  if (configs.size() == 0) {
    return {cereal::CarParams::SafetyModel::NO_OUTPUT, 0U};
  }
  const auto model = configs[0].getSafetyModel();
  if ((panda_type == PandaType::DOS && model == Model::HYUNDAI_CANFD) ||
      (panda_type == PandaType::RED_PANDA &&
       (configs.size() != 1 || model != Model::HYUNDAI_CANFD || car_params.getPassive() ||
        car_params.getCarFingerprint() != "KIA_CARNIVAL_4TH_GEN"))) {
    return {Model::NO_OUTPUT, 0U};
  }
  // ID 35 was Land Rover in the old fork; upstream now assigns it to BYD.
  if (car_params.getBrand() == "landrover" && model == cereal::CarParams::SafetyModel::BYD) {
    LOGE("Refusing legacy Land Rover safety ID 35; regenerate CarParams with the matching firmware");
    return {cereal::CarParams::SafetyModel::NO_OUTPUT, 0U};
  }
  return {model, configs[0].getSafetyParam()};
}

// TODO-SP: Use structs instead of vector
bool PandaSafety::setSafetyMode(const std::vector<std::string> &params_string) {
  using Model = cereal::CarParams::SafetyModel;
  AlignedBuffer aligned_buf;
  AlignedBuffer aligned_buf_sp;

  capnp::FlatArrayMessageReader cmsg(aligned_buf.align(params_string[0].data(), params_string[0].size()));
  cereal::CarParams::Reader car_params = cmsg.getRoot<cereal::CarParams>();

  capnp::FlatArrayMessageReader cmsg_sp(aligned_buf_sp.align(params_string[1].data(), params_string[1].size()));
  cereal::CarParamsSP::Reader car_params_sp = cmsg_sp.getRoot<cereal::CarParamsSP>();

  uint16_t alternative_experience = car_params.getAlternativeExperience();
  uint16_t safety_param_sp = car_params_sp.getSafetyParam();

  auto [safety_model, safety_param] = getSafetyConfig(car_params, panda_->hw_type);

  const bool external_red = panda_->hw_type == cereal::PandaState::PandaType::RED_PANDA;
  if (external_red && safety_model == Model::NO_OUTPUT) {
    LOGW("KA4 Red Panda: NO_OUTPUT for fingerprint=%s passive=%d safety_configs=%u",
         car_params.getCarFingerprint().cStr(), car_params.getPassive(), car_params.getSafetyConfigs().size());
    return panda_->set_safety_model(Model::NO_OUTPUT);
  }

  LOGW("setting safety model: %d, param: %d, alternative experience: %d, param_sp: %d", (int)safety_model, safety_param, alternative_experience, safety_param_sp);
  const bool experience_written = panda_->set_alternative_experience(alternative_experience, safety_param_sp);
  if (external_red && !experience_written) {
    LOGE("KA4 Red Panda: alternative experience write failed");
    return false;
  }
  const bool mode_written = panda_->set_safety_model(safety_model, safety_param);
  if (!external_red) {
    return true;
  }
  if (!mode_written) {
    LOGE("KA4 Red Panda: safety mode write failed");
    return false;
  }
  const auto health = panda_->get_state();
  if (!health) {
    LOGE("KA4 Red Panda: safety mode readback unavailable");
    return false;
  }
  if (health->safety_mode_pkt != static_cast<uint8_t>(safety_model) || health->safety_param_pkt != safety_param) {
    LOGE("KA4 Red Panda: safety readback mismatch, requested model=%d param=%u, reported model=%u param=%u",
         static_cast<int>(safety_model), safety_param, health->safety_mode_pkt, health->safety_param_pkt);
    return false;
  }
  if (!(health->flags_pkt & (HEALTH_FLAG_IGNITION_LINE | HEALTH_FLAG_IGNITION_CAN))) {
    LOGE("KA4 Red Panda: ignition lost while applying safety mode");
    return false;
  }
  LOGW("KA4 Red Panda: Hyundai CAN FD safety active, param=%u", safety_param);
  return true;
}

bool PandaSafety::getOffroadMode() {
  auto offroad_mode = params_.getBool("OffroadMode");
  return offroad_mode;
}
