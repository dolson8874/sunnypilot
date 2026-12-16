"""Read-only radar candidate geometry. No neural lead/path or control outputs.

The corridor is a short constant-curvature hypothesis, not a lane detector.
Its uncertainty envelope is a rejection heuristic, not a confidence interval.
"""
from dataclasses import asdict, dataclass
import math

import numpy as np

from openpilot.common.transformations.orientation import rot_from_euler
from opendbc.car.landrover.radar_interface import SCAN_TIMEOUT_NS


MOTION_SELECTION_REVISION = 1
MOTION_AGE_NS = 150_000_000
CALIBRATION_AGE_NS = 30_000_000_000
CORRIDOR_HALF_WIDTH_M = 1.15
BASE_POSITION_UNCERTAINTY_M = .25
MAX_RANGE_M = 60.
MAX_LOOKAHEAD_S = 2.5
STOP_HOLD_NS = 2_000_000_000


@dataclass(frozen=True)
class Motion:
  time_ns: int = 0
  car_ns: int = 0
  sensor_ns: int = 0
  calibration_ns: int = 0
  speed: float = 0.
  yaw: float = 0.
  yaw_std: float = 0.
  vehicle_yaw: float = 0.
  curvature: float = 0.
  curvature_error: float = 0.
  curvature_rate: float = 0.
  standstill: bool = False
  reason: str | None = 'NO_MOTION'
  moving_ns: int = 0
  source: str = 'negative_calibrated_deviceMotion_z'

  def record(self):
    values = asdict(self)
    if self.reason is not None:
      # Missing measurements must not look like observed zero speed/yaw.
      for field in ('speed', 'yaw', 'yaw_std', 'vehicle_yaw', 'curvature', 'curvature_error', 'curvature_rate'):
        values[field] = None
      values['source'] = None
      values['standstill'] = True if self.standstill else None
    for field in ('time_ns', 'car_ns', 'sensor_ns', 'calibration_ns', 'moving_ns'):
      if not values[field]:
        values[field] = None
    for field, value in values.items():
      if isinstance(value, float) and not math.isfinite(value):
        values[field] = None
    return {'revision': MOTION_SELECTION_REVISION, **values,
            'yaw_unit': 'rad/s', 'curvature_unit': '1/m', 'positive': 'left',
            'source_semantics': 'IMU/camera fusion; vehicle_yaw is steering-derived, not independent truth',
            'model_lead_or_path_used': False, 'uncertainty_semantics': 'display rejection envelope, not calibrated probability'}


class MotionEstimator:
  """Receiver-thread adapter, bounded state; never changes CarState or learners."""
  def __init__(self):
    self.latest = Motion()
    self._moving = None

  def update(self, sm, now_ns):
    def invalid(reason):
      self._moving = None
      self.latest = Motion(time_ns=now_ns, reason=reason)
      return self.latest

    services = ('carState', 'deviceMotion', 'extrinsicsCalibration')
    if not all(sm.valid.get(s, False) for s in services):
      return invalid('INVALID_MOTION_INPUT')
    car_ns, event_ns, calibration_ns = (int(sm.logMonoTime[s]) for s in services)
    if not (0 <= now_ns-car_ns <= MOTION_AGE_NS and 0 <= now_ns-event_ns <= MOTION_AGE_NS
            and 0 <= now_ns-calibration_ns <= CALIBRATION_AGE_NS):
      return invalid('STALE_MOTION_INPUT')
    car, device, cal = (sm[s] for s in services)
    sensor_ns = int(device.timestamp)
    a = device.angularVelocityDevice
    if (str(cal.calStatus) != 'calibrated' or len(cal.rpyCalib) != 3 or not np.isfinite(cal.rpyCalib).all()
        or not (device.inputsOK and device.sensorsOK and device.posenetOK and a.valid)
        or not (0 <= event_ns-sensor_ns <= MOTION_AGE_NS)):
      return invalid('UNCALIBRATED_OR_INVALID_MOTION')
    # Same frame transformation as PoseCalibrator/paramsd; FRD Z is right-positive.
    if not all(math.isfinite(v) and v > 0 for v in (a.xStd, a.yStd, a.zStd)):
      return invalid('INVALID_MOTION_UNCERTAINTY')
    row = rot_from_euler(cal.rpyCalib).T[2]
    yaw = -float(row @ np.array([a.x, a.y, a.z]))
    std = float(np.linalg.norm(row * [a.xStd, a.yStd, a.zStd]))
    speed, vehicle_yaw = float(car.vEgo), float(car.yawRate)
    if (not all(math.isfinite(x) for x in (speed, yaw, std, vehicle_yaw)) or speed < 0
        or not 0 < std <= .05 or abs(yaw) >= 1. or abs(vehicle_yaw) >= 1.):
      return invalid('INVALID_MOTION_VALUE')
    if str(car.gearShifter) not in ('drive', 'sport', 'low', 'eco', 'manumatic'):
      return invalid('NOT_FORWARD_GEAR')
    if car.leftBlinker or car.rightBlinker:
      return invalid('TURN_OR_LANE_CHANGE')

    stopped = bool(car.standstill) or speed < 1.
    previous = self._moving
    if previous is not None and (event_ns < previous.time_ns or sensor_ns < previous.sensor_ns):
      return invalid('MOTION_CLOCK_RESET')
    if stopped:
      if previous is None or not 0 <= event_ns-previous.moving_ns <= STOP_HOLD_NS:
        self.latest = Motion(time_ns=event_ns, car_ns=car_ns, sensor_ns=sensor_ns,
                             calibration_ns=calibration_ns, standstill=True, reason='STOPPED_WITHOUT_RECENT_HEADING')
        return self.latest
      if abs(yaw) > .02:
        return invalid('STOPPED_ROTATION_UNCERTAIN')
      curvature, error, rate = previous.curvature, max(previous.curvature_error, 2*std/5.), previous.curvature_rate
      moving_ns = previous.moving_ns
    else:
      curvature = yaw/speed
      # Do not count vehicle yaw and steering as two independent sensor votes.
      error = max(.0001, 2*std/speed, abs(yaw-vehicle_yaw)/speed)
      dt = (event_ns-previous.time_ns)/1e9 if previous is not None else 0.
      rate = abs(curvature-previous.curvature)/dt if 0 < dt <= .2 else 0.
      if previous is not None and event_ns == previous.time_ns:
        rate = previous.curvature_rate
      moving_ns = event_ns
    self.latest = Motion(event_ns, car_ns, sensor_ns, calibration_ns, speed, yaw, std, vehicle_yaw,
                         curvature, error, rate, stopped, None, moving_ns)
    if not stopped:
      self._moving = self.latest
    return self.latest


def select_motion_target(targets, motion, now_ns, *, audit=None, decision=None):
  """Choose a *candidate* in an uncertain motion corridor, never an OEM target."""
  rows, candidates = [], []
  motion_reason = motion.reason
  if motion_reason is None and (not all(math.isfinite(v) for v in
      (motion.speed, motion.yaw, motion.curvature, motion.curvature_error, motion.curvature_rate))
      or motion.speed < 0 or motion.curvature_error < 0 or motion.curvature_rate < 0):
    motion_reason = 'INVALID_MOTION_VALUE'
  if motion_reason is None and not (0 <= now_ns-motion.time_ns <= MOTION_AGE_NS
                                    and 0 <= now_ns-motion.car_ns <= MOTION_AGE_NS):
    motion_reason = 'STALE_MOTION'

  def finish(target, reason):
    data = {'selected_slot': target.slot if target is not None else None, 'selection_reason': reason,
            'pairing_reason': 'INDEPENDENT_SELECTION_NO_MODEL_PAIRING', 'paired': False,
            'selection_source': 'vehicle_motion_corridor', 'motion': motion.record(),
            'motion_input_reason': motion_reason,
            'geometry_time_alignment': 'constant ego twist and longitudinal relative speed; raw values unchanged',
            'corridor': {'half_width_m': CORRIDOR_HALF_WIDTH_M, 'max_range_m': MAX_RANGE_M,
                         'max_lookahead_s': MAX_LOOKAHEAD_S, 'radar_origin': 'DBC coordinates; physical origin remains provisional'}}
    if decision is not None:
      decision.update(data)
    if audit is not None:
      audit.update(data, candidates=rows, ranked_slots=[t.slot for t in candidates])
      for rank, t in enumerate(candidates):
        row = next(row for row in rows if row['slot'] == t.slot and row['receipt_ns'] == t.time_ns)
        row.update(rank=rank, selected=t is target)
    return target, False

  for target in targets:
    x, y = target.distance, target.lateral
    deadline = target.valid_until_ns or target.time_ns+SCAN_TIMEOUT_NS
    reason, residual, envelope = motion_reason, None, None
    if not all(math.isfinite(v) for v in (x, y, target.speed)) or x <= 0:
      reason = 'INVALID_RADAR_POSITION'
    elif not 0 <= now_ns-target.time_ns or now_ns > deadline:
      reason = 'EXPIRED_OR_FUTURE'
    elif reason is None:
      age = (now_ns-target.time_ns)/1e9
      # Only the geometry comparison is moved to draw-time; original values stay intact.
      # Rotate/translate the received point under a short, constant ego twist.
      travelled = motion.speed*age
      theta = motion.yaw*age
      dx = travelled if abs(theta) < 1e-8 else travelled*math.sin(theta)/theta
      dy = 0. if abs(theta) < 1e-8 else travelled*(1-math.cos(theta))/theta
      xp, yp = x+target.speed*age, y
      # Relative longitudinal speed already includes ego translation. Do not subtract it twice.
      xp, yp = xp+travelled-dx, yp-dy
      xnow = math.cos(theta)*xp+math.sin(theta)*yp
      ynow = -math.sin(theta)*xp+math.cos(theta)*yp
      limit = min(MAX_RANGE_M, max(12., motion.speed*MAX_LOOKAHEAD_S)) if not motion.standstill else 12.
      if age > .5:
        reason = 'MOTION_ALIGNMENT_TOO_OLD'
      elif xnow <= 0 or xnow > limit or abs(motion.curvature*xnow) > .5:
        reason = 'OUTSIDE_MOTION_HORIZON'
      else:
        k = motion.curvature
        path_y = 0. if abs(k) < 1e-8 else k*xnow*xnow/(1+math.sqrt(1-(k*xnow)**2))
        residual = ynow-path_y
        lookahead = xnow/max(motion.speed, 5.)
        curvature_error = motion.curvature_error+motion.curvature_rate*min(lookahead, MAX_LOOKAHEAD_S)
        envelope = BASE_POSITION_UNCERTAINTY_M+.5*xnow*xnow*curvature_error+.5*age
        reason = ('MOTION_UNCERTAIN' if envelope >= CORRIDOR_HALF_WIDTH_M else
                  'OUTSIDE_MOTION_CORRIDOR' if abs(residual)+envelope > CORRIDOR_HALF_WIDTH_M else 'ELIGIBLE')
    if reason == 'ELIGIBLE':
      candidates.append(target)
    rows.append({'slot': target.slot, 'receipt_ns': target.time_ns, 'distance_m': x if math.isfinite(x) else None, 'stable': target.stable,
                 'reason': reason, 'motion_residual_m': residual, 'uncertainty_envelope_m': envelope,
                 'rank': None, 'selected': False})
  candidates.sort(key=lambda t: t.distance)
  if not candidates:
    return finish(None, motion_reason or 'NO_MOTION_CORRIDOR_CANDIDATE')
  if not candidates[0].stable:
    return finish(None, 'NEAREST_UNSTABLE')
  if len(candidates) > 1 and candidates[1].distance-candidates[0].distance <= 3.:
    return finish(None, 'NEAR_RANGE_AMBIGUITY')
  return finish(candidates[0], 'NEAREST_STABLE_MOTION_CANDIDATE')
