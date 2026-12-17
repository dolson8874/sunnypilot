"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json
import time

from openpilot.cereal import custom, messaging
from opendbc.car.structs import car
from opendbc.car.hyundai.values import CAR as HYUNDAI_CAR, UNSUPPORTED_LONGITUDINAL_CAR
from opendbc.car.subaru.values import CAR as SUBARU_CAR, SubaruFlags
from opendbc.car.toyota.values import CAR as TOYOTA_CAR, ToyotaFlags
from opendbc.sunnypilot.car.interfaces import has_bsm
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.common.hardware import HARDWARE
from opendbc.car.landrover.values import CAR as LANDROVER_CAR
from openpilot.sunnypilot.modeld_v2.blendful_runner import selected_model_support
from openpilot.sunnypilot.models.blendful_support import support_status
from openpilot.sunnypilot.modeld_v2.lane_preference_policy import stationary_edit_allowed, driving_edit_allowed
from openpilot.sunnypilot.models.helpers import get_active_source


# Wire-protocol version for the capabilities payload. Bump on breaking changes
# only; additive fields are backward-compatible and do not require a bump.
PROTOCOL_VERSION = 1

# All capability fields that rules may reference.
# Non-boolean fields must have defaults in CAPABILITY_DEFAULTS.
CAPABILITY_FIELDS = (
  "protocol_version",
  "has_longitudinal_control",
  "has_icbm",
  "icbm_available",
  "torque_allowed",
  "brand",
  "pcm_cruise",
  "alpha_long_available",
  "steer_control_type",
  "has_bsm",
  "is_release",
  "is_sp_release",
  "is_development",
  "tesla_has_vehicle_bus",
  "has_stop_and_go",
  "stock_longitudinal",
  "device_type",
  "subaru_has_sng",
  "hyundai_alpha_long_available",
  "toyota_enhanced_bsm_available",
  "toyota_tss2",
  "custom_model_active",
  "blendful_supported",
  "blendful_support_status",
  "blendful_support_reason",
  "lane_preference_edit_allowed",
  "landrover_supported",
  "defender_radar_supported",
  "defender_gear_supported",
  "flexray_logging_supported",
  "ui_recording_supported",
)

CAPABILITY_LABELS: dict[str, str] = {
  "protocol_version": "Capabilities protocol version",
  "has_longitudinal_control": "sunnypilot longitudinal control",
  "has_icbm": "ICBM enabled",
  "icbm_available": "ICBM available",
  "torque_allowed": "torque steering (not available for angle or curvature steering vehicles)",
  "brand": "Vehicle brand",
  "pcm_cruise": "PCM cruise",
  "alpha_long_available": "Alpha Longitudinal available",
  "steer_control_type": "Steer control type",
  "has_bsm": "BSM available",
  "is_release": "Release branch",
  "is_sp_release": "SP release branch",
  "is_development": "Development branch",
  "tesla_has_vehicle_bus": "Tesla vehicle bus",
  "has_stop_and_go": "Stop and Go",
  "stock_longitudinal": "stock longitudinal",
  "device_type": "Device type",
  "subaru_has_sng": "Subaru Stop-and-Go available",
  "hyundai_alpha_long_available": "Hyundai Alpha Longitudinal available",
  "toyota_enhanced_bsm_available": "Toyota Enhanced BSM available",
  "toyota_tss2": "Toyota TSS2 platform",
  "custom_model_active": "Non-Default model selected",
  "blendful_supported": "Model output specification compatible with Blendful",
  "blendful_support_status": "Blendful specification review status",
  "blendful_support_reason": "Blendful specification review reason",
  "lane_preference_edit_allowed": "Lane position can be changed in the current driving state",
  "landrover_supported": "Supported Land Rover vehicle selected",
  "defender_radar_supported": "Defender radar display supported on this device and branch",
  "defender_gear_supported": "Defender gear display supported on this device and branch",
  "flexray_logging_supported": "Defender FlexRay logging supported on this branch",
  "ui_recording_supported": "Screen recording supported on this device and branch",
}

# Fields read from the car (CarParams*, CarPlatformBundle). Until a car is seen these stay at
# their defaults, so a rule failing on one of them means "start the vehicle", not a real reason.
CAR_CAPABILITY_FIELDS = (
  "landrover_supported",
  "defender_radar_supported",
  "defender_gear_supported",
  "flexray_logging_supported",
  "ui_recording_supported",
  "has_longitudinal_control",
  "has_icbm",
  "icbm_available",
  "torque_allowed",
  "brand",
  "pcm_cruise",
  "alpha_long_available",
  "steer_control_type",
  "has_bsm",
  "tesla_has_vehicle_bus",
  "has_stop_and_go",
  "subaru_has_sng",
  "hyundai_alpha_long_available",
  "toyota_tss2",
  "toyota_enhanced_bsm_available",
)

# Explicit defaults for non-boolean capability fields
CAPABILITY_DEFAULTS: dict[str, bool | str | int] = {
  "brand": "",
  "steer_control_type": "",
  "device_type": "",
  "protocol_version": PROTOCOL_VERSION,
}


def _bundle_field(bundle: dict | None, key: str) -> str:
  return bundle.get(key, "") if isinstance(bundle, dict) else ""


def _resolve_brand_capabilities(caps: dict, bundle_platform: str, CP) -> None:
  """Set brand-specific capabilities from bundle platform or CarParams fallback.

  Bundle (manual car selection) is a pre-fingerprint approximation.
  CarParams (auto-fingerprint) is the authoritative post-fingerprint source.
  Mirrors the per-brand update_settings() logic in device UI layouts.
  """
  brand = caps["brand"]

  if brand == "hyundai":
    if bundle_platform:
      try:
        unsupported = set().union(*UNSUPPORTED_LONGITUDINAL_CAR.values())
        caps["hyundai_alpha_long_available"] = HYUNDAI_CAR[bundle_platform] not in unsupported
      except KeyError:
        cloudlog.exception(f"capabilities: unknown hyundai platform {bundle_platform!r}")
    elif CP is not None:
      caps["hyundai_alpha_long_available"] = bool(CP.alphaLongitudinalAvailable)

  elif brand == "subaru":
    if bundle_platform:
      try:
        flags = SUBARU_CAR[bundle_platform].config.flags
        caps["subaru_has_sng"] = not bool(flags & (SubaruFlags.GLOBAL_GEN2 | SubaruFlags.HYBRID))
        caps["has_stop_and_go"] = caps["subaru_has_sng"]
      except KeyError:
        cloudlog.exception(f"capabilities: unknown subaru platform {bundle_platform!r}")
    elif CP is not None:
      caps["subaru_has_sng"] = not bool(CP.flags & (SubaruFlags.GLOBAL_GEN2 | SubaruFlags.HYBRID))
      caps["has_stop_and_go"] = caps["subaru_has_sng"]

  elif brand == "toyota":
    if bundle_platform:
      try:
        flags = TOYOTA_CAR[bundle_platform].config.flags
        caps["toyota_tss2"] = bool(flags & ToyotaFlags.TSS2)
        caps["toyota_enhanced_bsm_available"] = not bool(flags & ToyotaFlags.SECOC)
      except KeyError:
        cloudlog.exception(f"capabilities: unknown toyota platform {bundle_platform!r}")
    elif CP is not None:
      caps["toyota_tss2"] = bool(CP.flags & ToyotaFlags.TSS2)
      caps["toyota_enhanced_bsm_available"] = not bool(CP.flags & ToyotaFlags.SECOC)


def generate_capabilities(params: Params | None = None, *, sm=None, now=None) -> dict:
  """Generate a SettingsCapabilities dict from CarParams + boolean params.

  When CarPlatformBundle is present, brand and platform come from the bundle
  (mirrors Raylib). CarParams* deserialization is the fallback before the bundle
  is written (early after first pairing).
  """
  params = params or Params()

  caps: dict = {field: CAPABILITY_DEFAULTS.get(field, False) for field in CAPABILITY_FIELDS}

  # Wire-protocol version is always set explicitly.
  caps["protocol_version"] = PROTOCOL_VERSION

  # Hardware + boolean params (no CarParams dependency)
  caps["device_type"] = HARDWARE.get_device_type()
  caps["is_release"] = False  # params.get_bool("IsReleaseBranch")
  caps["is_sp_release"] = params.get_bool("IsReleaseSpBranch")
  caps["is_development"] = params.get_bool("IsDevelopmentBranch")
  caps["stock_longitudinal"] = params.get_bool("ToyotaEnforceStockLongitudinal")

  # runner the manager launches (process_config.is_tinygrad_model); with a chestnut the big slot decides
  caps["custom_model_active"] = params.get("ModelRunnerTypeCache") == custom.ModelManagerSP.Runner.tinygrad

  bundle = params.get("CarPlatformBundle")
  bundle_brand = _bundle_field(bundle, "brand")
  bundle_platform = _bundle_field(bundle, "platform")

  # Bundle-first brand resolution; CP is fallback only.
  if bundle_brand:
    caps["brand"] = bundle_brand

  # CarParams-derived capabilities
  CP = None
  CP_bytes = params.get("CarParamsPersistent")
  if CP_bytes is not None:
    try:
      CP = messaging.log_from_bytes(CP_bytes, car.CarParams)
      caps["alpha_long_available"] = bool(CP.alphaLongitudinalAvailable)
      if CP.alphaLongitudinalAvailable:
        caps["has_longitudinal_control"] = params.get_bool("AlphaLongitudinalEnabled")
      else:
        caps["has_longitudinal_control"] = bool(CP.openpilotLongitudinalControl)
      # CP.steerControlType is the physical control mode (torque / angle / curvature).
      # CP.lateralTuning.which() returns the tuning class (pid / torque / indi)
      # which is a separate concept and is not interchangeable.
      caps["steer_control_type"] = str(CP.steerControlType)
      caps["torque_allowed"] = CP.steerControlType == car.CarParams.SteerControlType.torque
      if not caps["brand"] and CP.brand:
        caps["brand"] = str(CP.brand)
      caps["pcm_cruise"] = bool(CP.pcmCruise)
      # Generic SnG fallback. Brand-specific opaque flags below override.
      caps["has_stop_and_go"] = bool(CP.openpilotLongitudinalControl)
    except Exception:
      CP = None
      cloudlog.exception("capabilities: failed to deserialize CarParamsPersistent")

  # CarParamsSP-derived capabilities
  CP_SP = None
  CP_SP_bytes = params.get("CarParamsSPPersistent")
  if CP_SP_bytes is not None:
    try:
      CP_SP = messaging.log_from_bytes(CP_SP_bytes, custom.CarParamsSP)
      caps["icbm_available"] = bool(CP_SP.intelligentCruiseButtonManagementAvailable)
      caps["has_icbm"] = bool(CP_SP.intelligentCruiseButtonManagementAvailable) and params.get_bool("IntelligentCruiseButtonManagement")
      caps["tesla_has_vehicle_bus"] = bool(CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS)
    except Exception:
      cloudlog.exception("capabilities: failed to deserialize CarParamsSPPersistent")

  if CP is not None:
    caps["has_bsm"] = has_bsm(CP, CP_SP)

  _resolve_brand_capabilities(caps, bundle_platform, CP)

  # Static branch feature contract only; this module has no UI framework imports.
  from openpilot.selfdrive.ui.landrover.features import FEATURES
  from openpilot.sunnypilot.sunnylink.settings_policy import fresh, selected_platform
  now = time.monotonic() if now is None else now
  live = fresh(sm, 'deviceState', now)
  offroad = not sm['deviceState'].started if live else params.get_bool('IsOffroad')
  platform = selected_platform(params, CP, offroad)
  defender = platform == LANDROVER_CAR.LANDROVER_DEFENDER_2023
  caps['landrover_supported'] = platform in (LANDROVER_CAR.LANDROVER_DEFENDER_2023, LANDROVER_CAR.RANGEROVER_VOGUE_2017)
  tici = caps['device_type'] == 'tici'
  caps['defender_radar_supported'] = defender and tici and FEATURES.radar
  caps['defender_gear_supported'] = defender and tici and FEATURES.gear
  caps['flexray_logging_supported'] = defender and tici and FEATURES.flexray
  caps['ui_recording_supported'] = caps['landrover_supported'] and tici and FEATURES.recording
  source = get_active_source(chestnut=bool(sm['deviceState'].chestnutPresent) if live else None,
                            chestnut_active=params.get('ChestnutActive'), chestnut_loading=params.get('ChestnutLoading'), offroad=offroad)
  blendful = selected_model_support(params, source)
  caps['blendful_supported'] = blendful.supported
  caps['blendful_support_status'] = support_status(blendful)
  caps['blendful_support_reason'] = blendful.detail
  available = caps['blendful_supported'] and params.get_bool('Blendful')
  caps['lane_preference_edit_allowed'] = bool(available and live and (offroad or
    stationary_edit_allowed(sm, now) or driving_edit_allowed(sm, now)))

  return caps


def generate_capabilities_json(params: Params | None = None) -> str:
  """Generate SettingsCapabilities as a JSON string."""
  return json.dumps(generate_capabilities(params), separators=(",", ":"))
