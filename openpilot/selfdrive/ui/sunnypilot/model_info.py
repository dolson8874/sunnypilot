"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import contextlib
import math
import os
import time

from opendbc.car.landrover.values import CAR as LANDROVER
from openpilot.common.hardware.hw import Paths
from openpilot.system.ui.lib.multilang import tr
from openpilot.sunnypilot.modeld_v2.constants import PREFERENCE_LEVELS, PREFERENCE_MAX_LEVEL, PREFERENCE_PARAM, read_lane_preference
from openpilot.selfdrive.ui.ui_state import ui_state, ChestnutState
from openpilot.sunnypilot.models.fetcher import get_cached_bundles
from openpilot.sunnypilot.models.helpers import get_active_source, get_selected_bundle, resolve_bundle_by_ref
from openpilot.sunnypilot.models.model_name import DEFAULT_BIG_MODEL, DEFAULT_MODEL


def model_cache_size_mb() -> float:
  """Bytes on disk under the model cache directory, in MB."""
  model_root = Paths.model_root()
  total = 0
  if os.path.isdir(model_root):
    for name in os.listdir(model_root):
      with contextlib.suppress(OSError):
        total += os.path.getsize(os.path.join(model_root, name))
  return total / (1024 ** 2)


def active_source() -> str:
  return get_active_source(chestnut=ui_state.chestnut_present,
                           chestnut_active=ui_state.chestnut_active, chestnut_loading=ui_state.chestnut_loading,
                           offroad=ui_state.is_offroad())


def bundles_for_source(source: str):
  if source == active_source():
    return ui_state.sm["modelManagerSP"].availableBundles
  return get_cached_bundles(ui_state.params, source)


def default_model(source: str) -> str:
  return DEFAULT_BIG_MODEL if source == 'chestnut' else DEFAULT_MODEL


def default_model_name(source: str) -> str:
  return f"{default_model(source)} (Default)"


def big_model_state() -> str | None:
  """'failed' | 'loading' | None, from the same state the icons render."""
  return {ChestnutState.UNCOMPILED: 'failed',
          ChestnutState.FAILED: 'failed',
          ChestnutState.LOADING: 'loading'}.get(ui_state.chestnut_state)


def carrying_model() -> tuple[str | None, str | None, str | None]:
  """(source, internal name, display name) of what actually drives. Runner-matched:
  when a Default big cannot carry, stock modeld runs the Default small, never the
  small slot's pick; a custom big has no automatic fallback yet -> (None, None, None)."""
  source = active_source()
  if source == "chestnut":
    bundle = get_selected_bundle(ui_state.params, "chestnut")
    if bundle:
      return "chestnut", bundle.internalName, bundle.displayName
    name = default_model_name("chestnut")
    return "chestnut", name, name
  if ui_state.chestnut_present:
    if get_selected_bundle(ui_state.params, "chestnut") is None:
      name = default_model_name("qcom")
      return "qcom", name, name
    return None, None, None
  bundle = get_selected_bundle(ui_state.params, "qcom")
  if bundle:
    return "qcom", bundle.internalName, bundle.displayName
  name = default_model_name("qcom")
  return "qcom", name, name


def queued_name(current_ref) -> str | None:
  ref = ui_state.params.get("ModelManager_DownloadRef")
  if ref and ref != current_ref:
    source_bundles = {source: bundles_for_source(source) for source in ("qcom", "chestnut")}
    if resolved := resolve_bundle_by_ref(ref, source_bundles):
      return resolved[0].internalName
  return None


def model_info() -> tuple[str, str, str]:
  """returns (active source, active model name, other model name)

  Names come from the params slots, never modelManagerSP.activeBundle — the
  manager republishes a tick after a chestnut change, so the stale bundle
  would flash the wrong model."""
  source = active_source()
  other = "qcom" if source == "chestnut" else "chestnut"
  active_bundle = get_selected_bundle(ui_state.params, source)
  other_bundle = get_selected_bundle(ui_state.params, other)

  active_name = active_bundle.displayName if active_bundle else default_model_name(source)
  other_name = other_bundle.displayName if other_bundle else default_model_name(other)
  return source, active_name, other_name


# mirrors the manager's ModelCache keys; the manager restamps them on a successful fetch
MODEL_SYNC_KEYS = ("ModelManager_LastSyncTime", "ModelManager_LastSyncTime_Chestnut")
MODEL_SYNC_TIMEOUT = 20.0
BELOW_STEER_SPEED_WARNING = "belowSteerSpeed/warning"


def refresh_model_list() -> None:
  # zeroing the sync keys makes the manager refetch each manifest on its next tick
  for key in MODEL_SYNC_KEYS:
    ui_state.params.put(key, 0)


def refresh_in_progress(started_at: float | None) -> bool:
  """Whether a user refresh is still outstanding. A failed fetch never restamps the
  sync keys, so the spinner is bounded by MODEL_SYNC_TIMEOUT rather than sticking."""
  if started_at is None or time.monotonic() - started_at > MODEL_SYNC_TIMEOUT:
    return False
  return not all(ui_state.params.get(key) for key in MODEL_SYNC_KEYS)


def lane_preference_available() -> bool:
  return ui_state.active_runner_tinygrad and ui_state.params.get_bool("Blendful")


def current_lane_preference() -> int:
  use_legacy = ui_state.CP is not None and ui_state.CP.carFingerprint == LANDROVER.LANDROVER_DEFENDER_2023
  return read_lane_preference(ui_state.params, use_legacy_defender_preference=use_legacy)


def lane_preference_label(level: int, *, compact: bool = False) -> str:
  if level not in PREFERENCE_LEVELS or not level:
    return tr("0 Center")
  if compact:
    return (tr("Left {}") if level < 0 else tr("Right {}")).format(abs(level))
  percent = abs(level) * 100 // PREFERENCE_MAX_LEVEL
  return (tr("-{} Left {}%") if level < 0 else tr("+{} Right {}%")).format(abs(level), percent)


def lane_preference_edit_allowed() -> bool:
  if ui_state.is_offroad():
    return True
  sm = ui_state.sm
  now = time.monotonic()
  for service in ("carState", "selfdriveState"):
    if not (sm.valid[service] and 0 <= now - sm.recv_time[service] <= 0.25):
      return False
  cs, ss = sm["carState"], sm["selfdriveState"]
  informational = str(ss.alertSize) == "none" or ss.alertType == BELOW_STEER_SPEED_WARNING
  if cs.standstill and math.isfinite(cs.vEgo) and abs(cs.vEgo) <= 0.1:
    return cs.canValid and informational
  return onroad_lane_preference_edit_allowed()


def onroad_lane_preference_edit_allowed() -> bool:
  if ui_state.is_offroad() or not lane_preference_available():
    return False
  sm = ui_state.sm
  now = time.monotonic()
  services = ("carState", "carControl", "selfdriveState", "selfdriveStateSP", "modelV2")
  if not all(sm.valid[s] and 0 <= now - sm.recv_time[s] <= 0.25 for s in services):
    return False
  cs, cc, ss = sm["carState"], sm["carControl"], sm["selfdriveState"]
  if (not cs.canValid or not math.isfinite(cs.vEgo) or cs.steerFaultTemporary or cs.steerFaultPermanent or
      cs.steeringPressed or cs.leftBlinker or cs.rightBlinker or str(sm["modelV2"].meta.laneChangeState) != "off"):
    return False
  mads = sm["selfdriveStateSP"].mads
  if str(ss.state) == "overriding" or str(mads.state) in ("overriding", "paused"):
    return False
  if ss.alertType == BELOW_STEER_SPEED_WARNING:
    return bool(ss.enabled or mads.enabled)
  return str(ss.alertSize) == "none" and bool(cc.latActive)


def lane_preference_status(level: int) -> str:
  if ui_state.is_offroad():
    return ""
  sm = ui_state.sm
  service = "modelDataV2SP"
  data = sm[service]
  if sm.valid[service] and 0 <= time.monotonic() - sm.recv_time[service] <= 0.25:
    if data.blendfulPreferenceReady and data.blendfulPreference == level:
      return tr("Applied")
  return tr("Pending")


def save_lane_preference(level: int, *, allow_onroad: bool = False, from_driving_view: bool = False) -> bool:
  allowed = onroad_lane_preference_edit_allowed() if from_driving_view else (
    lane_preference_edit_allowed() if allow_onroad else ui_state.is_offroad())
  if level not in PREFERENCE_LEVELS or not allowed or not lane_preference_available():
    return False
  ui_state.params.put(PREFERENCE_PARAM, level)
  return True
