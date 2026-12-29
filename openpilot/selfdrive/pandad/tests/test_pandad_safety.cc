#include <capnp/message.h>
#include <capnp/serialize.h>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <tuple>

#include "common/tests/native_test.h"
#include "selfdrive/pandad/pandad.h"
#include "selfdrive/car/landrover/diagnostic_query.h"

void test_safety_config() {
  using Model = cereal::CarParams::SafetyModel;
  CHECK(static_cast<int>(Model::BYD) == 35);
  CHECK(static_cast<int>(Model::LANDROVER) == 39);

  capnp::MallocMessageBuilder message;
  auto params = message.initRoot<cereal::CarParams>();
  params.setBrand("landrover");
  auto config = params.initSafetyConfigs(1)[0];
  config.setSafetyParam(1);
  config.setSafetyModel(Model::BYD);
  auto [model, param] = PandaSafety::getSafetyConfig(params.asReader());
  CHECK(model == Model::NO_OUTPUT);
  CHECK(param == 0);

  config.setSafetyModel(Model::LANDROVER);
  std::tie(model, param) = PandaSafety::getSafetyConfig(params.asReader());
  CHECK(model == Model::LANDROVER);
  CHECK(param == 1);

  params.setBrand("byd");
  config.setSafetyModel(Model::BYD);
  std::tie(model, param) = PandaSafety::getSafetyConfig(params.asReader());
  CHECK(model == Model::BYD);
  CHECK(param == 1);

  params.setBrand("landrover");
  config.setSafetyModel(Model::NO_OUTPUT);
  std::tie(model, param) = PandaSafety::getSafetyConfig(params.asReader());
  CHECK(model == Model::NO_OUTPUT);

  params.initSafetyConfigs(0);
  std::tie(model, param) = PandaSafety::getSafetyConfig(params.asReader());
  CHECK(model == Model::NO_OUTPUT);
  CHECK(param == 0);

  using PandaType = cereal::PandaState::PandaType;
  params.setBrand("hyundai");
  params.setCarFingerprint("KIA_CARNIVAL_4TH_GEN");
  config = params.initSafetyConfigs(1)[0];
  config.setSafetyModel(Model::HYUNDAI_CANFD);
  config.setSafetyParam(16);
  std::tie(model, param) = PandaSafety::getSafetyConfig(params.asReader(), PandaType::RED_PANDA);
  CHECK(model == Model::HYUNDAI_CANFD);
  CHECK(param == 16);
  CHECK(PandaSafety::getSafetyConfig(params.asReader(), PandaType::DOS).first == Model::NO_OUTPUT);
  CHECK(PandaSafety::getSafetyConfig(params.asReader(), PandaType::TRES).first == Model::HYUNDAI_CANFD);

  params.setPassive(true);
  CHECK(PandaSafety::getSafetyConfig(params.asReader(), PandaType::RED_PANDA).first == Model::NO_OUTPUT);
  params.setPassive(false);
  params.setCarFingerprint("KIA_EV6");
  CHECK(PandaSafety::getSafetyConfig(params.asReader(), PandaType::RED_PANDA).first == Model::NO_OUTPUT);
  params.setCarFingerprint("KIA_CARNIVAL_4TH_GEN");
  params.initSafetyConfigs(2)[0].setSafetyModel(Model::HYUNDAI_CANFD);
  CHECK(PandaSafety::getSafetyConfig(params.asReader(), PandaType::RED_PANDA).first == Model::NO_OUTPUT);
}

namespace {

using Model = cereal::CarParams::SafetyModel;
bool safety_write_succeeds = true;
std::vector<uint16_t> obd_writes;
bool experience_write_succeeds = true;
bool vehicle_write_succeeds = true;
bool no_output_write_succeeds = true;
std::vector<Model> red_safety_writes;
unsigned health_reads = 0;
std::optional<health_t> red_health;
std::optional<health_t> dos_health;

}  // namespace

// Link PandaSafety to a Panda double so the test exercises real Params without a USB device.
Panda::Panda(std::string, bool) {}

bool Panda::set_safety_model(cereal::CarParams::SafetyModel model, uint16_t param) {
  if (hw_type == cereal::PandaState::PandaType::RED_PANDA) {
    red_safety_writes.push_back(model);
    if (model == Model::NO_OUTPUT) return no_output_write_succeeds;
    if (model == Model::HYUNDAI_CANFD) {
      CHECK(param == 16);
      return vehicle_write_succeeds;
    }
  }
  CHECK(model == cereal::CarParams::SafetyModel::ELM327);
  obd_writes.push_back(param);
  return safety_write_succeeds;
}

bool Panda::set_alternative_experience(uint16_t, uint16_t) {
  CHECK(hw_type == cereal::PandaState::PandaType::RED_PANDA);
  return experience_write_succeeds;
}

std::optional<health_t> Panda::get_state() {
  ++health_reads;
  if (hw_type == cereal::PandaState::PandaType::DOS) return dos_health;
  CHECK(hw_type == cereal::PandaState::PandaType::RED_PANDA);
  return red_health;
}

void test_obd_multiplexing() {
  char path[] = "/tmp/pandad-obd-test-XXXXXX";
  CHECK(mkdtemp(path) != nullptr);
  CHECK(setenv("PARAMS_ROOT", path, 1) == 0);
  {
    Params params;
    Panda panda("test");
    PandaSafety initial(&panda);
    CHECK(initial.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied") == "0");
    CHECK(obd_writes == std::vector<uint16_t>{1});

    CHECK(params.putBool("ObdMultiplexingEnabled", true) == 0);
    CHECK(initial.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied") == "1");
    CHECK(obd_writes.back() == 0);

    CHECK(params.putBool("ObdMultiplexingEnabled", false) == 0);
    PandaSafety reconnected(&panda);
    safety_write_succeeds = false;
    CHECK(reconnected.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied").empty());
    CHECK(obd_writes.back() == 1);

    safety_write_succeeds = true;
    CHECK(reconnected.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied") == "0");
    CHECK(obd_writes.back() == 1);

    CHECK(params.remove("ObdMultiplexingApplied") == 0);
    CHECK(reconnected.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied") == "0");

    CHECK(params.putBool("ObdMultiplexingEnabled", true) == 0);
    PandaSafety reconnected_with_obd_on(&panda);
    CHECK(reconnected_with_obd_on.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied") == "1");
    CHECK(obd_writes.back() == 0);
  }
  std::filesystem::remove_all(path);
}

void test_defender_normal_can1() {
  CHECK(!landrover::reserves_normal_can1(""));
  CHECK(!landrover::reserves_normal_can1("invalid json"));
  CHECK(!landrover::reserves_normal_can1("[]"));
  CHECK(!landrover::reserves_normal_can1(R"({"platform": 123})"));
  CHECK(!landrover::reserves_normal_can1(R"({"platform":"RANGEROVER_VOGUE_2017"})"));
  CHECK(landrover::reserves_normal_can1(R"({"platform":"LANDROVER_DEFENDER_2023"})"));
  CHECK(landrover::reserves_normal_can1("", true));
  CHECK(!landrover::reserves_normal_can1(R"({"platform":"RANGEROVER_VOGUE_2017"})", true));
  char path[] = "/tmp/pandad-defender-obd-test-XXXXXX";
  CHECK(mkdtemp(path) != nullptr);
  CHECK(setenv("PARAMS_ROOT", path, 1) == 0);
  {
    Params params;
    Panda panda("test");
    panda.hw_type = cereal::PandaState::PandaType::DOS;
    CHECK(params.put("CarPlatformBundle", R"({"platform":"LANDROVER_DEFENDER_2023"})") == 0);
    // Previous OBD ON must never reach the physical mux on startup or reconnect.
    CHECK(params.putBool("ObdMultiplexingEnabled", true) == 0);
    CHECK(params.putBool("ObdMultiplexingApplied", true) == 0);
    obd_writes.clear();
    health_reads = 0;
    PandaSafety startup(&panda);
    dos_health = std::nullopt;
    CHECK(startup.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingEnabled") == "0");
    CHECK(params.get("ObdMultiplexingApplied").empty());
    CHECK(obd_writes == std::vector<uint16_t>{1});
    health_t ready = {};
    ready.safety_mode_pkt = static_cast<uint8_t>(Model::ELM327);
    ready.safety_param_pkt = 0;  // reported OBD route is not an acknowledgement
    dos_health = ready;
    CHECK(startup.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied").empty());
    ready.safety_param_pkt = 1;
    ready.safety_mode_pkt = static_cast<uint8_t>(Model::NO_OUTPUT);
    dos_health = ready;
    CHECK(startup.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied").empty());
    ready.safety_mode_pkt = static_cast<uint8_t>(Model::ELM327);
    dos_health = ready;
    CHECK(startup.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied") == "0");
    CHECK(health_reads == 4);
    CHECK(startup.configureSafetyMode(true, true));
    CHECK(health_reads == 4);  // no new polling after a confirmed, unchanged mode

    CHECK(params.putBool("ObdMultiplexingEnabled", true) == 0);
    PandaSafety reconnect(&panda);
    safety_write_succeeds = false;
    CHECK(reconnect.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied").empty());
    CHECK(health_reads == 4);
    safety_write_succeeds = true;
    CHECK(reconnect.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied") == "0");
    for (const auto param : obd_writes) CHECK(param == 1);

    CHECK(reconnect.configureSafetyMode(false, false));
    dos_health = std::nullopt;
    CHECK(reconnect.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied").empty());
    dos_health = ready;
    CHECK(reconnect.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied") == "0");
    // Current, transient live-CAN1 reservation also requires a genuine readback.
    CHECK(params.remove("CarPlatformBundle") == 0);
    CHECK(params.putBool("DefenderCan1Reserved", true) == 0);
    CHECK(params.putBool("ObdMultiplexingEnabled", true) == 0);
    PandaSafety live_observed(&panda);
    dos_health = std::nullopt;
    CHECK(live_observed.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied").empty());
    CHECK(obd_writes.back() == 1);
    dos_health = ready;
    CHECK(live_observed.configureSafetyMode(true, true));
    CHECK(params.get("ObdMultiplexingApplied") == "0");
    CHECK(params.putBool("DefenderCan1Reserved", false) == 0);
    // Previous auto-identification data must not select a protected port policy.
    CHECK(params.get("CarPlatformBundle").empty());
    CHECK(params.put("CarParamsPersistent", "old Defender history") == 0);
    CHECK(params.putBool("ObdMultiplexingEnabled", true) == 0);
    PandaSafety unselected(&panda);
    CHECK(unselected.configureSafetyMode(true, true));
    CHECK(obd_writes.back() == 0);
    CHECK(params.get("ObdMultiplexingApplied") == "1");
    health_reads = 0;  // preserve the independent Red Panda regression's counters
  }
  std::filesystem::remove_all(path);
}

void test_red_panda_safety_activation() {
  char path[] = "/tmp/pandad-red-safety-test-XXXXXX";
  CHECK(mkdtemp(path) != nullptr);
  CHECK(setenv("PARAMS_ROOT", path, 1) == 0);
  {
    Params params;
    Panda panda("test");
    panda.hw_type = cereal::PandaState::PandaType::RED_PANDA;
    capnp::MallocMessageBuilder message, message_sp;
    auto car_params = message.initRoot<cereal::CarParams>();
    car_params.setCarFingerprint("KIA_CARNIVAL_4TH_GEN");
    auto config = car_params.initSafetyConfigs(1)[0];
    config.setSafetyModel(Model::HYUNDAI_CANFD);
    config.setSafetyParam(16);
    message_sp.initRoot<cereal::CarParamsSP>();
    auto save = [&params](const char *key, capnp::MallocMessageBuilder &builder) {
      auto words = capnp::messageToFlatArray(builder);
      auto bytes = words.asBytes();
      CHECK(params.put(key, reinterpret_cast<const char *>(bytes.begin()), bytes.size()) == 0);
    };
    CHECK(params.putBool("ObdMultiplexingEnabled", false) == 0);

    PandaSafety startup(&panda);
    CHECK(startup.configureSafetyMode(false, true));
    CHECK(startup.configureSafetyMode(true, false));
    CHECK(red_safety_writes.empty());
    CHECK(startup.configureSafetyMode(true, true));
    CHECK(red_safety_writes == std::vector<Model>{Model::ELM327});
    CHECK(params.putBool("FirmwareQueryDone", true) == 0);
    CHECK(startup.configureSafetyMode(true, true));
    save("CarParams", message);
    CHECK(params.putBool("ControlsReady", true) == 0);
    CHECK(startup.configureSafetyMode(true, true));
    CHECK(red_safety_writes == std::vector<Model>{Model::ELM327});
    save("CarParamsSP", message_sp);

    health_t ready = {};
    ready.flags_pkt = HEALTH_FLAG_IGNITION_CAN;
    ready.safety_mode_pkt = static_cast<uint8_t>(Model::HYUNDAI_CANFD);
    ready.safety_param_pkt = 16;
    red_health = ready;
    CHECK(startup.configureSafetyMode(true, true));
    CHECK((red_safety_writes == std::vector<Model>{Model::ELM327, Model::HYUNDAI_CANFD}));
    CHECK(health_reads == 1);
    CHECK(startup.configureSafetyMode(true, true));
    CHECK(red_safety_writes.size() == 2);
    CHECK(health_reads == 1);
    CHECK(startup.configureSafetyMode(false, false));
    CHECK(startup.configureSafetyMode(true, true));
    CHECK(health_reads == 2);

    auto check_failure = [&](bool experience_ok, bool write_ok, std::optional<health_t> health, bool restore_ok = true) {
      red_safety_writes.clear();
      health_reads = 0;
      experience_write_succeeds = experience_ok;
      vehicle_write_succeeds = write_ok;
      no_output_write_succeeds = restore_ok;
      red_health = health;
      PandaSafety failed(&panda);
      CHECK(!failed.configureSafetyMode(true, true));
      CHECK(red_safety_writes.front() == Model::ELM327);
      CHECK(red_safety_writes.back() == Model::NO_OUTPUT);
      CHECK(red_safety_writes.size() == (experience_ok ? 3U : 2U));
      CHECK(health_reads == (experience_ok && write_ok ? 1U : 0U));
    };
    check_failure(false, true, ready);
    check_failure(true, false, ready);
    check_failure(true, true, std::nullopt);
    auto mismatch = ready;
    mismatch.safety_mode_pkt = static_cast<uint8_t>(Model::NO_OUTPUT);
    check_failure(true, true, mismatch);
    mismatch = ready;
    mismatch.safety_param_pkt = 17;
    check_failure(true, true, mismatch, false);
    mismatch = ready;
    mismatch.flags_pkt = 0;
    check_failure(true, true, mismatch);

    red_safety_writes.clear();
    health_reads = 0;
    car_params.setPassive(true);
    save("CarParams", message);
    PandaSafety passive(&panda);
    CHECK(passive.configureSafetyMode(true, true));
    CHECK((red_safety_writes == std::vector<Model>{Model::ELM327, Model::NO_OUTPUT}));
    CHECK(health_reads == 0);
  }
  std::filesystem::remove_all(path);
}

// Optional sanitized historical input: arrays of ELM327 parameters, in recorded order.
// The successful readback injected below is a PC assumption, never a corrected vehicle log.
void replay_defender_obd_requests(const char *fixture) {
  std::ifstream input(fixture);
  CHECK(input.good());
  const std::string text((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
  std::string error;
  const auto routes = json11::Json::parse(text, error);
  CHECK(error.empty() && routes.is_array());
  for (const auto &route : routes.array_items()) {
    CHECK(route.is_array());
    char path[] = "/tmp/pandad-obd-replay-XXXXXX";
    CHECK(mkdtemp(path) != nullptr);
    CHECK(setenv("PARAMS_ROOT", path, 1) == 0);
    {
      Params params;
      CHECK(params.put("CarPlatformBundle", R"({"platform":"LANDROVER_DEFENDER_2023"})") == 0);
      Panda panda("test");
      panda.hw_type = cereal::PandaState::PandaType::DOS;
      PandaSafety safety(&panda);
      obd_writes.clear();
      health_t observed = {};
      observed.safety_mode_pkt = static_cast<uint8_t>(Model::ELM327);
      for (const auto &param : route.array_items()) {
        CHECK(param.is_number() && (param.int_value() == 0 || param.int_value() == 1));
        CHECK(params.putBool("ObdMultiplexingEnabled", param.int_value() == 0) == 0);
        observed.safety_param_pkt = param.int_value();
        dos_health = observed;
        CHECK(safety.configureSafetyMode(true, true));
        if (param.int_value() == 0) CHECK(params.get("ObdMultiplexingApplied").empty());
        observed.safety_param_pkt = 1;
        dos_health = observed;  // conditional successful readback after the new normal-port write
        CHECK(safety.configureSafetyMode(true, true));
        CHECK(params.get("ObdMultiplexingApplied") == "0");
      }
      CHECK(!obd_writes.empty());
      for (const auto param : obd_writes) CHECK(param == 1);
    }
    std::filesystem::remove_all(path);
  }
}

int main(int argc, char **argv) {
  return run_native_test([&] {
    test_safety_config();
    test_obd_multiplexing();
    test_defender_normal_can1();
    test_red_panda_safety_activation();
    if (argc == 2) replay_defender_obd_requests(argv[1]);
  });
}
