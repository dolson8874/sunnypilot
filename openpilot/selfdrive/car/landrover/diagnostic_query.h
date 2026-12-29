#pragma once

#include <cstdlib>
#include <string>

#include "json11/json11.hpp"

namespace landrover {

inline bool reserves_normal_can1(const std::string &selection, bool live_can1 = false) {
  std::string error;
  const auto bundle = json11::Json::parse(selection, error);
  const auto platform = error.empty() && bundle.is_object() ? bundle["platform"].string_value() : "";
  // Match car_helpers' explicit selection / FINGERPRINT precedence. Never use auto-ID history.
  const char *env_platform = std::getenv("FINGERPRINT");
  const std::string candidate = !platform.empty() ? platform : (env_platform != nullptr ? env_platform : "");
  return candidate.empty() ? live_can1 : candidate == "LANDROVER_DEFENDER_2023";
}

}  // namespace landrover
