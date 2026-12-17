"""Runner adapters for the existing Blendful controller, not a model/runner selector.

The two reviewed parsers expose device x-forward/y-right/z-down positions in m,
plan samples at T_IDXS seconds and lane samples at X_IDXS meters. Shape alone is
not evidence for a new parser's coordinate convention or units.
"""
from dataclasses import dataclass
import math
import time

import numpy as np

from openpilot.cereal import log
from openpilot.common.params import UnknownKeyName
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.modeld_v2.blendful import Blendful, CENTER_MIN_LANE_PROB, MIN_SPEED
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants, read_lane_preference
from openpilot.sunnypilot.models.model_name import DEFAULT_MODEL_REF, DEFAULT_BIG_MODEL_REF

SUPPORT_PARAM = "BlendfulModelSupport"
CONTRACT_REVISION = 1
MAX_FRAME_AGE_NS = 250_000_000  # Five periods of the reviewed 20 Hz contract.
PARSERS = {"openpilot.selfdrive.modeld.parse_model_outputs", "openpilot.sunnypilot.modeld_v2.parse_model_outputs"}
SHAPES = {"plan": (1, 33, 15), "lane_lines": (1, 4, 33, 2),
          "lane_lines_stds": (1, 4, 33, 2), "lane_lines_prob": (1, 8)}


@dataclass(frozen=True)
class BlendfulContract:
  supported: bool
  detail: str


def model_key(runner: str, chestnut: bool, ref: str | None = None) -> str:
  if runner == "stock":
    ref = DEFAULT_BIG_MODEL_REF if chestnut else DEFAULT_MODEL_REF
  return f"{runner}:{'chestnut' if chestnut else 'qcom'}:{ref or 'unknown'}"


def selected_model_support(params, source: str) -> 'BlendfulContract':
  from openpilot.cereal import custom
  from openpilot.sunnypilot.models.helpers import ACTIVE_BUNDLE_KEYS
  runner = {custom.ModelManagerSP.Runner.stock: 'stock', custom.ModelManagerSP.Runner.tinygrad: 'tinygrad'}.get(
    params.get('ModelRunnerTypeCache'), 'unknown')
  bundle = params.get(ACTIVE_BUNDLE_KEYS[source])
  ref = bundle.get('ref') if isinstance(bundle, dict) else None
  return cached_support(params, model_key(runner, source == 'chestnut', ref))


def parsed_input_error(output: dict) -> str | None:
  if not isinstance(output, dict):
    return "outputType"
  for key, shape in SHAPES.items():
    value = output.get(key)
    if not isinstance(value, np.ndarray) or value.shape != shape or value.dtype.kind != "f":
      return f"outputShape:{key}"
    if not np.isfinite(value).all():
      return f"outputFinite:{key}"
  probs = output['lane_lines_prob']
  if np.any((probs < 0) | (probs > 1)):
    return "probabilityRange"
  if np.any(output['lane_lines_stds'] <= 0):
    return "laneUncertainty"
  for key, shapes in [('action', ((1, 2), (1, 4))), ('desired_curvature', ((1, 1),))]:
    if key in output:
      value = output[key]
      if (not isinstance(value, np.ndarray) or value.shape not in shapes or value.dtype.kind != 'f' or
          not np.isfinite(value).all()):
        return f"actionInput:{key}"
  return None


def verify_parser_contract(parser_class, slices: dict, constants) -> BlendfulContract:
  """Check actual artifact slices with its reviewed parser without running inference."""
  if parser_class.__module__ not in PARSERS:
    return BlendfulContract(False, "parserContract")
  try:
    freq = getattr(constants, 'MODEL_FREQ', getattr(constants, 'MODEL_RUN_FREQ', None))
    if (freq != 20 or constants.PLAN_WIDTH != 15 or constants.LANE_LINES_WIDTH != 2 or
        not np.array_equal(constants.X_IDXS, ModelConstants.X_IDXS) or
        not np.array_equal(constants.T_IDXS, ModelConstants.T_IDXS)):
      return BlendfulContract(False, "axisContract")
    raw = {}
    for key in ('plan', 'lane_lines', 'lane_lines_prob', 'action', 'desired_curvature'):
      sl = slices.get(key)
      if sl is None and key in ('action', 'desired_curvature'):
        continue
      if not isinstance(sl, slice) or sl.step not in (None, 1):
        return BlendfulContract(False, f"outputMissing:{key}")
      size = sl.stop - sl.start
      if not 0 < size <= 32768:
        return BlendfulContract(False, f"outputSize:{key}")
      raw[key] = np.zeros((1, size), dtype=np.float32)
    output = parser_class(ignore_missing=True).parse_outputs(raw)
    error = parsed_input_error(output)
    return BlendfulContract(error is None, error or "compatible")
  except (ValueError, TypeError, AttributeError, IndexError, KeyError, OverflowError):
    return BlendfulContract(False, "parserLayout")


def effective_output_slices(vision: dict, policies: list[dict], policy_keys: list[str]) -> dict:
  """Describe modeld_v2's existing on/off-policy merge; do not select a policy."""
  result = dict(vision)
  on_keys = {key for name, policy in zip(policy_keys, policies, strict=True) if 'on' in name.lower() for key in policy}
  for name, policy in zip(policy_keys, policies, strict=True):
    result.update({key: value for key, value in policy.items()
                   if not ('off' in name and key in ('plan', 'planplus', 'action') and key in on_keys)})
  return result


def cached_support(params, key: str) -> BlendfulContract:
  try:
    records = params.get(SUPPORT_PARAM)
  except (OSError, ValueError, UnknownKeyName):
    return BlendfulContract(False, "cacheUnavailable")
  if isinstance(records, dict) and records.get('revision') == CONTRACT_REVISION:
    models = records.get('models')
    entry = models.get(key) if isinstance(models, dict) else None
    if isinstance(entry, dict) and type(entry.get('supported')) is bool:
      return BlendfulContract(entry['supported'], str(entry.get('detail', 'unknown')))
  return BlendfulContract(False, "notVerified")


def boot_time_ns() -> int:
  # Camera/VIPC EOF uses CLOCK_BOOTTIME; monotonic alone excludes Linux suspend.
  return time.clock_gettime_ns(getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC))


class BlendfulRunner:
  def __init__(self, params, fingerprint: str):
    self.params, self.fingerprint = params, fingerprint
    self.enabled = params.get_bool('Blendful')
    self.preference = read_lane_preference(params, fingerprint)
    self.controller = Blendful(guard_lane_center=True, preference=self.preference)
    self.contract = BlendfulContract(False, 'notVerified')
    self._model = None
    self._last_eof = 0
    self._read_at = time.monotonic()
    self._block = None
    self._called = False
    self._reported_details: set[str] = set()
    self._reason = None
    self.base_curvature = 0.0
    self._support_attempted = False
    self._support_complete = False

  def refresh(self, frame: int) -> None:
    # Keep the existing modeld_v2 toggle and preference polling cadence.
    if frame % 60 == 0:
      self.enabled = self.params.get_bool('Blendful')
    now = time.monotonic()
    if self.enabled and now - self._read_at >= 0.25:
      self._read_at = now
      self.preference = read_lane_preference(self.params, self.fingerprint)
      self.controller.preference = self.preference

  def _bind(self, model) -> None:
    if model is self._model:
      return
    self._model = model
    self.controller = Blendful(guard_lane_center=True, preference=self.preference)
    self._block = None
    self._last_eof = 0
    self._reported_details.clear()
    self.contract = getattr(model, 'blendful_contract', BlendfulContract(False, 'parserContract'))
    self._key = getattr(model, 'blendful_key', 'unknown')
    self._support_attempted = self._support_complete = False
    cloudlog.info('Blendful parser contract: %s, supported=%s, detail=%s', self._key, self.contract.supported, self.contract.detail)

  def _save_support(self, report: BlendfulContract) -> None:
    try:
      records = self.params.get(SUPPORT_PARAM)
      models = records.get('models') if isinstance(records, dict) and records.get('revision') == CONTRACT_REVISION else None
      models = dict(models) if isinstance(models, dict) else {}
      entry = {'supported': report.supported, 'detail': report.detail}
      if models.get(self._key) != entry:
        models.pop(self._key, None)
        models[self._key] = entry
        models = dict(list(models.items())[-8:])
        self.params.put(SUPPORT_PARAM, {'revision': CONTRACT_REVISION, 'models': models})
    except Exception:
      # This optional UI cache must not terminate the model's action publisher.
      cloudlog.exception('Blendful support cache write failed')

  def _report_rejection(self, detail: str) -> None:
    # Runtime status remains in modelDataV2SP; repeated bad frames must not flood logs.
    if detail not in self._reported_details and len(self._reported_details) < 16:
      self._reported_details.add(detail)
      cloudlog.warning('Blendful input rejected: %s', detail)

  def prepare(self, model, output: dict, sm, desire, lane_change_state, calibrated_seen: bool,
              timestamp_eof: int, *, frames_synced: bool = True, now_ns: int | None = None) -> None:
    self._bind(model)
    self.output = output
    # Confirm the loaded runner's actual parsed result, including while OFF.
    # A first bad frame can be followed by recovery, without writing a cache on every frame.
    runtime_error = parsed_input_error(output) if self.contract.supported and (self.enabled or not self._support_complete) else None
    if not self._support_complete:
      report = self.contract if not self.contract.supported else BlendfulContract(runtime_error is None, runtime_error or 'compatible')
      if not self._support_attempted or report.supported:
        self._save_support(report)
        self._support_attempted = True
      self._support_complete = report.supported or not self.contract.supported
    self.v_ego = float(sm['carState'].vEgo)
    self._called = False
    now_ns = boot_time_ns() if now_ns is None else now_ns
    timestamp_valid = isinstance(timestamp_eof, int) and 0 < timestamp_eof <= now_ns
    reason, detail = None, None
    if not self.enabled:
      reason = 'disabled'
    elif not self.contract.supported:
      reason, detail = 'inputInvalid', self.contract.detail
    elif desire != log.Desire.none or lane_change_state != log.LaneChangeState.off:
      reason = 'inactive'
    else:
      services = ['carState', 'carControl', 'extrinsicsCalibration']
      cs = sm['carState']
      if (not sm.all_alive(services) or not timestamp_valid or now_ns - timestamp_eof > MAX_FRAME_AGE_NS or
          timestamp_eof <= self._last_eof):
        reason = 'inputStale'
      elif not sm.all_freq_ok(services):
        reason = 'inputFrequency'
      elif not sm.all_valid(services) or not cs.canValid or not math.isfinite(self.v_ego):
        reason = 'inputInvalid'
      elif not frames_synced:
        reason, detail = 'inputInvalid', 'cameraSync'
      elif not calibrated_seen or sm['extrinsicsCalibration'].calStatus != log.ExtrinsicsCalibration.Status.calibrated:
        reason = 'uncalibrated'
      elif (not sm['carControl'].latActive or cs.steeringPressed or cs.leftBlinker or cs.rightBlinker or
            cs.steerFaultTemporary or cs.steerFaultPermanent):
        reason = 'inactive'
      elif (detail := runtime_error) is not None:
        reason = 'inputInvalid'
      elif self.v_ego < MIN_SPEED:
        reason = 'lowSpeed'
    if timestamp_valid:
      self._last_eof = max(self._last_eof, timestamp_eof)
    self._reason = reason
    if detail:
      self._report_rejection(detail)

  def __call__(self, curvature: float) -> float:
    # The runner invokes this once, at its existing pre-smoothing action boundary.
    if self._called:
      return 0.0
    self._called = True
    self.base_curvature = float(curvature)
    reason = self._reason if math.isfinite(curvature) else 'inputInvalid'
    if reason:
      if self._block != reason:
        self.controller = Blendful(guard_lane_center=True, preference=self.preference)
      self._block = reason
      self.controller.reason = reason
      self.controller.model_curvature = curvature
      return 0.0
    self._block = None
    try:
      correction = self.controller.update(self.output, self.v_ego, True, curvature)
      if math.isfinite(correction):
        return correction
    except (ValueError, TypeError, FloatingPointError, np.linalg.LinAlgError):
      pass
    self._report_rejection('invalidFit')
    self.controller = Blendful(guard_lane_center=True, preference=self.preference)
    self.controller.reason = 'inputInvalid'
    self.controller.model_curvature = curvature
    return 0.0

  def fill(self, data) -> None:
    bf = self.controller
    data.blendfulCurvature = bf.curvature
    data.blendfulReason = bf.reason
    data.blendfulPreference = bf.preference
    data.blendfulPreferenceReady = (bf.preference_ready and not bf.going_around and
                                   min(bf.l_prob, bf.r_prob) >= CENTER_MIN_LANE_PROB)
    data.blendfulTrust = float(bf.trust)
    data.modelCurvature = self.base_curvature
    data.blendfulGoingAround = bool(bf.going_around)
    data.blendfulLeftProb, data.blendfulRightProb = bf.l_prob, bf.r_prob
    data.blendfulLaneWidth = float(bf.lane_width.x)
    data.blendfulCenterGeometry = bf.center_geometry
    if bf.center_errors is not None:
      data.blendfulCenterError15, data.blendfulCenterError20, data.blendfulCenterError25 = map(float, bf.center_errors)
    data.blendfulConfirmFrames = bf.center_frames
    data.blendfulFitCurvature = bf.fit_curvature
    data.blendfulCenterLimit = bf.center_limit
    if bf.center_lane_stds is not None:
      data.blendfulLeftLaneStd, data.blendfulRightLaneStd = [std.tolist() for std in bf.center_lane_stds]
