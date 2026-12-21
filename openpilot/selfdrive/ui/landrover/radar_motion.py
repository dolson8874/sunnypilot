"""Read-only radar candidate geometry. No neural lead/path or control outputs.

The corridor is a short constant-curvature hypothesis, not a lane detector.
Its uncertainty envelope is a rejection heuristic, not a confidence interval.
"""
from dataclasses import asdict, dataclass
import math

import numpy as np

from openpilot.common.transformations.orientation import rot_from_euler
from opendbc.car.landrover.radar_interface import SCAN_TIMEOUT_NS
from openpilot.selfdrive.ui.onroad.defender_radar import CONTINUITY_COLUMNS, MAX_RECEIVE_GAP_NS, target_is_current
from openpilot.selfdrive.ui.landrover.stationary_geometry import StationaryApproach, StoppedApproach, usable_approach, seed_diagnostics
from openpilot.selfdrive.ui.landrover.distance_comparison import candidate_distance, distance_basis


MOTION_SELECTION_REVISION = 13
MOTION_AGE_NS = 150_000_000
CALIBRATION_AGE_NS = 30_000_000_000
CORRIDOR_HALF_WIDTH_M = 1.15
BASE_POSITION_UNCERTAINTY_M = .25
STOP_HOLD_NS = 2_000_000_000
STOP_TRACK_NS = 30_000_000_000
STOP_SPEED_EPSILON = .1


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
  checked_ns: int = 0
  input_times: tuple = ()
  standstill_speed_normalized: bool = False
  left_blinker: bool | None = None
  right_blinker: bool | None = None
  stopped_approach: StationaryApproach | None = None
  stationary_reference: dict | None = None

  def record(self):
    values = asdict(self)
    if values['stopped_approach'] is None:
      del values['stopped_approach']
    else:
      values['stopped_approach']['semantics'] = 'fresh observed stationary ego reference; provisional approach corridor, not a future lane or target identity'
    if values['stationary_reference'] is None:
      del values['stationary_reference']
    values['inputs'] = {}
    for service, event_ns, received_ns, valid in values.pop('input_times'):
      age = self.checked_ns-event_ns if event_ns else None
      limit = CALIBRATION_AGE_NS if service == 'extrinsicsCalibration' else MOTION_AGE_NS
      state = ('UNKNOWN' if age is None else 'INVALID' if not valid else 'FUTURE' if age < 0 else
               'OLD' if age > limit else 'FRESH')
      values['inputs'][service] = {'event_ns': event_ns or None, 'received_ns': received_ns,
                                  'valid': valid, 'age_ns': age, 'state': state}
    if self.reason is not None:
      # Missing measurements must not look like observed zero speed/yaw.
      for field in ('speed', 'yaw', 'yaw_std', 'vehicle_yaw', 'curvature', 'curvature_error', 'curvature_rate'):
        values[field] = None
      values['source'] = None
      values['standstill'] = True if self.standstill else None
    for field in ('time_ns', 'car_ns', 'sensor_ns', 'calibration_ns', 'moving_ns', 'checked_ns'):
      if not values[field]:
        values[field] = None
    for field, value in values.items():
      if isinstance(value, float) and not math.isfinite(value):
        values[field] = None
    return {'revision': MOTION_SELECTION_REVISION, **values,
            'indicator_semantics': 'fresh CarState observation; display metadata, not a lane-change or target identity assertion',
            'indicator_display_policy': 'evaluate_current_motion; do not reject solely for turn indicators',
            'yaw_unit': 'rad/s', 'curvature_unit': '1/m', 'positive': 'left',
            'source_semantics': 'IMU/camera fusion; vehicle_yaw is steering-derived, not independent truth',
            'input_time_semantics': 'age at checked_ns; received_ns is SubMaster update time, not physical acquisition',
            'model_lead_or_path_used': False,
            'uncertainty_semantics': 'measurement-latency envelope for a constant-curvature display hypothesis; not future lane certainty'}


class MotionEstimator:
  """Receiver-thread adapter, bounded state; never changes CarState or learners."""
  def __init__(self):
    self.latest = Motion()
    self._moving = None
    self._creeping = None
    self._creep_count = 0
    self._stopped_approach = StoppedApproach()

  def update(self, sm, now_ns):
    services = ('carState', 'deviceMotion', 'extrinsicsCalibration')
    recv = getattr(sm, 'recv_time', {})
    inputs = tuple((s, int(sm.logMonoTime.get(s, 0)),
                    int(recv[s]*1e9) if recv.get(s, 0) > 0 else None, bool(sm.valid.get(s, False))) for s in services)
    metadata = {'checked_ns': now_ns, 'input_times': inputs}

    def invalid(reason):
      self._moving = None
      self._creeping = None
      self._creep_count = 0
      self._stopped_approach.clear()
      self.latest = Motion(time_ns=now_ns, reason=reason, **metadata)
      return self.latest

    if not all(sm.valid.get(s, False) for s in services):
      return invalid('INVALID_MOTION_INPUT')
    car_ns, event_ns, calibration_ns = (int(sm.logMonoTime[s]) for s in services)
    if not (0 <= now_ns-car_ns <= MOTION_AGE_NS and 0 <= now_ns-event_ns <= MOTION_AGE_NS
            and 0 <= now_ns-calibration_ns <= CALIBRATION_AGE_NS):
      return invalid('STALE_MOTION_INPUT')
    car, device, cal = (sm[s] for s in services)
    metadata.update(left_blinker=bool(car.leftBlinker), right_blinker=bool(car.rightBlinker))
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
    if (not all(math.isfinite(x) for x in (speed, yaw, std, vehicle_yaw))
        or not 0 < std <= .05 or abs(yaw) >= 1. or abs(vehicle_yaw) >= 1.):
      return invalid('INVALID_MOTION_VALUE')
    if str(car.gearShifter) not in ('drive', 'sport', 'low', 'eco', 'manumatic'):
      return invalid('NOT_FORWARD_GEAR')
    # Display-only deadband: a filtered negative near zero is not reverse motion
    # when the vehicle explicitly reports standstill in a forward gear.
    if car.standstill and -STOP_SPEED_EPSILON <= speed < 0:
      speed = 0.
      metadata['standstill_speed_normalized'] = True
    if speed < 0:
      return invalid('INVALID_MOTION_VALUE')
    # Indicators are display metadata. Keep computing from observed motion;
    # uncertainty, data quality and stationary continuity still gate selection.

    stopped = bool(car.standstill) or speed < 1.
    previous = self._moving
    if previous is not None and (event_ns < previous.time_ns or sensor_ns < previous.sensor_ns):
      return invalid('MOTION_CLOCK_RESET')
    if stopped:
      if abs(yaw) > .02:
        return invalid('STOPPED_ROTATION_UNCERTAIN')
    # A slow approach can last longer than the two-second moving-heading bound.
    # Seed only from distinct fresh sensor observations of actual forward creep,
    # never repeated polls or an already-stopped startup. Keep the full low-speed
    # curvature uncertainty; do not turn it into a confident future road path.
    if not car.standstill and STOP_SPEED_EPSILON <= speed < 1.:
      old = self._creeping
      if old is None or sensor_ns > old.sensor_ns:
        self._creep_count = (min(2, self._creep_count+1) if old is not None and 0 < sensor_ns-old.sensor_ns <= MOTION_AGE_NS else 1)
        self._creeping = Motion(time_ns=event_ns, car_ns=car_ns, sensor_ns=sensor_ns, moving_ns=event_ns,
          speed=speed, yaw=yaw, yaw_std=std, vehicle_yaw=vehicle_yaw,
          curvature=yaw/speed, curvature_error=max(.0001, 2*std/speed, abs(yaw-vehicle_yaw)/speed),
          source='observed_forward_creep', reason=None)
    elif not stopped:
      self._creeping, self._creep_count = None, 0
    seed = (self._creeping if self._creep_count >= 2 and self._creeping is not None
            and 0 <= event_ns-self._creeping.time_ns <= STOP_HOLD_NS
            and (previous is None or self._creeping.time_ns > previous.time_ns) else previous)
    approach = self._stopped_approach.update(previous=seed, stopped=stopped, speed=speed, yaw_std=std,
      device=device, calibration=cal, event_ns=event_ns, sensor_ns=sensor_ns,
      max_age_ns=MOTION_AGE_NS, heading_hold_ns=STOP_HOLD_NS, position_budget_m=BASE_POSITION_UNCERTAINTY_M,
      quiet_speed=STOP_SPEED_EPSILON, yaw=yaw)
    metadata['stopped_approach'] = approach
    metadata['stationary_reference'] = {**self._stopped_approach.report,
      'seed_source': seed.source if seed is not None else None, 'creep_observations': min(self._creep_count, 2),
      'seed_comparison': seed_diagnostics(previous, self._creeping, self._creep_count, seed, approach, event_ns, STOP_HOLD_NS)} if stopped else None
    if stopped:
      if previous is None or not 0 <= event_ns-previous.moving_ns <= STOP_HOLD_NS:
        self.latest = Motion(time_ns=event_ns, car_ns=car_ns, sensor_ns=sensor_ns,
                             calibration_ns=calibration_ns, standstill=True, reason='STOPPED_WITHOUT_RECENT_HEADING', **metadata)
        return self.latest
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
                         curvature, error, rate, stopped, None, moving_ns, **metadata)
    if not stopped:
      self._moving = self.latest
    return self.latest


class StationaryTrack:
  """Bounded continuity of an already selected observation, not a new path.

  A slot/generation is only an observed lifecycle key, never a vehicle ID.
  Any ambiguity, missed continuity or invalid motion discards the reference.
  """
  def __init__(self):
    self.last_failure = None
    self.clear()

  def clear(self, reason='NO_REFERENCE'):
    self.target = None
    self.key = None
    self.stop_ns = 0
    self.anchor_lateral = None
    self.reason = reason

  @staticmethod
  def lifecycle_key(target, lifecycles):
    if target is not None:
      for item in lifecycles:
        if (item.slot == target.slot and item.index_raw == target.slot+1 and
            not item.reinitialized and item.consecutive_publication):
          return (item.slot, item.generation, item.classification_raw)
    return None

  def prepare(self, targets, motion, now_ns, lifecycles):
    if (motion.reason not in (None, 'STOPPED_WITHOUT_RECENT_HEADING') or
        not 0 <= now_ns-motion.time_ns <= MOTION_AGE_NS or
        not 0 <= now_ns-motion.car_ns <= MOTION_AGE_NS):
      self.clear(motion.reason or 'STALE_MOTION')
      return None
    if not motion.standstill:
      self.stop_ns = 0
      return None
    if self.target is None:
      return None
    if not self.stop_ns:
      self.stop_ns, self.anchor_lateral = now_ns, self.target.lateral
    current = next((t for t in targets if t.slot == self.target.slot), None)
    if current is None:
      self.clear('TRACK_NOT_RECEIVED')
      return None
    if self.lifecycle_key(current, lifecycles) != self.key:
      self.clear('LIFECYCLE_CHANGED_OR_UNKNOWN')
      return None
    if not current.stable:
      self.clear('TRACK_UNSTABLE')
      return None
    if not 0 <= now_ns-self.stop_ns <= STOP_TRACK_NS:
      self.clear('STOP_HOLD_EXPIRED')
      return None
    if (not all(math.isfinite(v) for v in (current.distance, current.lateral, current.speed)) or
        candidate_distance(current.distance) is None or candidate_distance(current.distance) <= 0 or abs(current.speed) > 1.):
      self.clear('INVALID_STOP_TRACK_POSITION_OR_SPEED')
      return None
    # Assembly's 200ms deadline is not the lifetime of an accepted target.
    # Keep the actual display deadline; generations still reject lost scans.
    if (not target_is_current(current, now_ns) or
        not 0 <= current.time_ns-self.target.time_ns <= MAX_RECEIVE_GAP_NS):
      self.last_failure = {'observed_ns': now_ns, 'target_ns': current.time_ns,
                           'valid_until_ns': current.valid_until_ns,
                           'previous_target_ns': self.target.time_ns}
      self.clear('TRACK_EXPIRED_OR_REORDERED')
      return None
    if (abs(current.lateral-self.anchor_lateral) > .75 or
        abs(current.distance-self.target.distance) > 2.+abs(self.target.speed)*(current.time_ns-self.target.time_ns)/1e9):
      self.clear('TRACK_DISCONTINUITY')
      return None
    # Without a new heading, a closer/nearby observation in this narrow region
    # is ambiguous. Do not silently promote it or hide it behind the old track.
    if any(t is not current and target_is_current(t, now_ns) and
           candidate_distance(t.distance) is not None and 0 < candidate_distance(t.distance) <= candidate_distance(current.distance)+3.
           and abs(t.lateral-current.lateral) <= CORRIDOR_HALF_WIDTH_M
           for t in targets):
      self.clear('STOP_TRACK_AMBIGUOUS')
      return None
    self.reason = 'STOP_CONTINUITY_READY'
    return current

  def observe(self, target, motion, now_ns, lifecycles):
    key = self.lifecycle_key(target, lifecycles)
    if target is None or key is None or not target.stable:
      if self.target is not None:
        self.clear('NO_SELECTED_CANDIDATE')
    else:
      if motion.standstill and not self.stop_ns:
        self.stop_ns, self.anchor_lateral = now_ns, target.lateral
      self.target, self.key = target, key


class CorridorHistory:
  """Three actual accepted scans, never repeated evaluations or a noise estimator."""
  required = 3

  def __init__(self):
    self.clear()

  def clear(self):
    self.rows, self.publication = {}, None
    self.observations = {}
    self.innovations = {}

  @staticmethod
  def category(row):
    residual = row['motion_residual_m']
    if residual is None or row['aligned_x_m'] is None or not row['stable'] or row['lifecycle_boundary'] is not None:
      return None
    allowance = BASE_POSITION_UNCERTAINTY_M + .5*max(0., row['m2_age_ns']/1e9)
    if abs(residual)+allowance <= CORRIDOR_HALF_WIDTH_M:
      return 'core'
    if abs(residual)-allowance > CORRIDOR_HALF_WIDTH_M:
      return 'left' if residual > 0 else 'right'
    return None

  def observe(self, rows, publication, *, motion=None, now_ns=None):
    if publication.state != 'complete':
      self.clear()
      return
    token = (publication.start_ns, publication.counter, publication.closed_ns)
    if token == self.publication:
      return
    consecutive = (self.publication is not None and publication.state == 'complete' and
                   0 < token[0]-self.publication[0] <= MAX_RECEIVE_GAP_NS and
                   ((token[1]-self.publication[1]) & 15) == 1)
    current, observations, innovations = {}, {}, {}
    moving = (motion is not None and motion.reason is None and now_ns is not None
              and 0 <= now_ns-(motion.sensor_ns or motion.time_ns) <= MOTION_AGE_NS
              and all(math.isfinite(v) for v in (motion.speed, motion.yaw)) and motion.speed >= 0)
    for row in rows:
      # Keep normal receive geometry separate from the nominal path category:
      # the same measured ego yaw moves every slot's residual together. Three
      # independently accepted pairs must still pass the joint geometry test.
      key = (row['slot'], row['host_generation'])
      if (row['stable'] and row['host_generation'] is not None and row['lifecycle_boundary'] is None
          and not row['reinitialized'] and row['consecutive_publication']
          and moving and row['reason'] in ('ELIGIBLE', 'TRIAL_UNCERTAIN_MOTION', 'TRIAL_BOUNDARY_CONTINUITY', 'OUTSIDE_MOTION_CORRIDOR')
          and all(row.get(k) is not None and math.isfinite(row[k]) for k in
                  ('aligned_x_m', 'aligned_y_m', 'lateral_m', 'relative_speed_mps', 'distance_m'))):
        previous_rows = self.observations.get(key, ()) if consecutive else ()
        witness = (None, None, None, 'NEW_OBSERVATION_HISTORY')
        if previous_rows:
          last = previous_rows[-1]
          receipt_dt = (row['receipt_ns']-last['receipt_ns'])/1e9
          dt = (now_ns-last['geometry_ns'])/1e9
          witness = (row['lateral_m']-last['lateral_m'], None, None, 'INVALID_TRANSPORT_INTERVAL')
          if 0 < receipt_dt <= SCAN_TIMEOUT_NS/1e9 and 0 < dt <= MAX_RECEIVE_GAP_NS/1e9:
            # Both points have already been aligned from their own member2
            # timestamps to their respective decision frames. Move the older
            # decision frame to THIS frame with a short mean-twist hypothesis.
            # Relative longitudinal speed includes ego translation already.
            speed, yaw = .5*(motion.speed+last['ego_speed']), .5*(motion.yaw+last['ego_yaw'])
            theta, travel = yaw*dt, speed*dt
            dx = travel if abs(theta) < 1e-8 else travel*math.sin(theta)/theta
            dy = 0. if abs(theta) < 1e-8 else travel*(1-math.cos(theta))/theta
            xp = last['aligned_x_m']+.5*(row['relative_speed_mps']+last['relative_speed_mps'])*dt+travel-dx
            yp = last['aligned_y_m']-dy
            predicted_x = math.cos(theta)*xp+math.sin(theta)*yp
            predicted_y = -math.sin(theta)*xp+math.cos(theta)*yp
            ix, iy = row['aligned_x_m']-predicted_x, row['aligned_y_m']-predicted_y
            continuous = max(abs(ix), abs(iy)) <= BASE_POSITION_UNCERTAINTY_M
            witness = (witness[0], ix, iy, 'EGO_ALIGNED_CONTINUITY' if continuous else 'EGO_ALIGNED_INNOVATION')
          if witness[3] != 'EGO_ALIGNED_CONTINUITY':
            previous_rows = ()
        fields = ('receipt_ns', 'aligned_x_m', 'aligned_y_m', 'm2_age_ns', 'distance_m',
                  'lateral_m', 'relative_speed_mps')
        observations[key] = (*previous_rows[-(self.required-1):], {**{k: row[k] for k in fields},
          'geometry_ns': now_ns, 'ego_speed': motion.speed, 'ego_yaw': motion.yaw})
        innovations[key] = witness
      category = self.category(row)
      if (category is None or row['reinitialized'] or not row['consecutive_publication'] or
          row['reason'] not in ('ELIGIBLE', 'TRIAL_UNCERTAIN_MOTION', 'OUTSIDE_MOTION_CORRIDOR')):
        continue
      previous = self.rows.get(key) if consecutive else None
      continuous = (previous is not None and previous[0] == category and
                    0 < row['receipt_ns']-previous[1] <= SCAN_TIMEOUT_NS and
                    abs(row['motion_residual_m']-previous[2]) <= BASE_POSITION_UNCERTAINTY_M)
      current[key] = (category, row['receipt_ns'], row['motion_residual_m'],
                      min(self.required, previous[3]+1) if continuous else 1)
    self.rows, self.observations, self.innovations, self.publication = current, observations, innovations, token

  def count(self, row):
    previous = self.rows.get((row['slot'], row['host_generation']))
    if (previous is not None and previous[0] == self.category(row) and previous[1] == row['receipt_ns'] and
        abs(previous[2]-row['motion_residual_m']) <= BASE_POSITION_UNCERTAINTY_M):
      return previous[3]
    return 0

  def separates(self, chosen, other):
    counts = (self.count(chosen), self.count(other))
    result = {'required_scans': self.required, 'counts': counts,
              'semantics': 'conditional shared ego curvature hypothesis; neither covariance reduction nor physical lead truth'}
    if (min(counts) < self.required or self.category(chosen) != 'core' or self.category(other) not in ('left', 'right')):
      return self._joint_observations(chosen, other, result)
    intervals = []
    for row, inner in ((chosen, True), (other, False)):
      x, y = row['aligned_x_m'], row['aligned_y_m']
      allowance = BASE_POSITION_UNCERTAINTY_M+.5*row['m2_age_ns']/1e9
      half = CORRIDOR_HALF_WIDTH_M-allowance if inner else CORRIDOR_HALF_WIDTH_M+allowance
      low, high = y-half, y+half
      if x <= 0 or half <= 0 or max(abs(low), abs(high)) >= x:
        return False, {**result, 'reason': 'CURVATURE_INTERVAL_UNSUPPORTED'}
      intervals.append((2*low/(x*x+low*low), 2*high/(x*x+high*high)))
    # The ego curvature is a common hypothesis, not independent noise attached
    # to each slot. This does NOT prove which hypothesis is the real road.
    separate = intervals[0][1] < intervals[1][0] or intervals[1][1] < intervals[0][0]
    return separate, {**result, 'curvature_intervals': intervals,
                      'reason': 'CONDITIONAL_PATHS_DISJOINT' if separate else 'COMMON_PATH_INTERVAL_OVERLAP'}

  def _joint_observations(self, chosen, other, result):
    if any(not row['stable'] or row['reinitialized'] or not row['consecutive_publication']
           or row['lifecycle_boundary'] is not None or row['host_generation'] is None
           or row['reason'] not in ('ELIGIBLE', 'TRIAL_UNCERTAIN_MOTION', 'TRIAL_BOUNDARY_CONTINUITY', 'OUTSIDE_MOTION_CORRIDOR')
           for row in (chosen, other)):
      return False, {**result, 'reason': 'CURRENT_OBSERVATION_NOT_ELIGIBLE_FOR_JOINT_EVIDENCE'}
    histories = [self.observations.get((row['slot'], row['host_generation']), ()) for row in (chosen, other)]
    counts = tuple(len(values) for values in histories)
    result = {**result, 'joint_observation_counts': counts, 'joint_evidence_revision': 2,
              'innovation_columns': ('raw_lateral_delta_m', 'aligned_x_innovation_m', 'aligned_y_innovation_m', 'reason'),
              'innovation_witnesses': tuple(self.innovations.get((row['slot'], row['host_generation'])) for row in (chosen, other)),
              'transport_semantics': 'short mean ego twist between decision frames; raw values and uncertainty unchanged'}
    if min(counts) < self.required or any(values[-1]['receipt_ns'] != row['receipt_ns']
                                         for values, row in zip(histories, (chosen, other), strict=True)):
      return False, {**result, 'reason': 'INSUFFICIENT_CONTINUOUS_PATH_EVIDENCE'}
    # Recompute CURRENT geometry, including on motion polls. Old disjoint
    # intervals never authorize a currently overlapping or expired candidate.
    pairs = [*zip(*histories, strict=True), (chosen, other)]
    intervals = []
    sides = []
    for pair in pairs:
      current = []
      for row, inner in zip(pair, (True, False), strict=True):
        x, y = row['aligned_x_m'], row['aligned_y_m']
        allowance = BASE_POSITION_UNCERTAINTY_M+.5*row['m2_age_ns']/1e9
        half = CORRIDOR_HALF_WIDTH_M-allowance if inner else CORRIDOR_HALF_WIDTH_M+allowance
        low, high = y-half, y+half
        if x <= 0 or half <= 0 or max(abs(low), abs(high)) >= x:
          return False, {**result, 'reason': 'CURVATURE_INTERVAL_UNSUPPORTED'}
        current.append((2*low/(x*x+low*low), 2*high/(x*x+high*high)))
      side = -1 if current[0][1] < current[1][0] else 1 if current[1][1] < current[0][0] else 0
      if not side or (sides and side != sides[-1]):
        return False, {**result, 'reason': 'JOINT_OBSERVATION_INTERVAL_OVERLAP'}
      sides.append(side)
      intervals.append(current)
    return True, {**result, 'reason': 'CONTINUOUS_JOINT_CURVATURE_SEPARATION',
                  'curvature_intervals': intervals[-1], 'accepted_pair_count': self.required,
                  'current_geometry_rechecked': True,
                  'semantics': 'three fresh accepted geometric pairs under a shared curvature hypothesis; trial only, not road truth'}


class SelectionInputs:
  """One immutable decoder view; never cache ages, geometry or eligibility."""
  def __init__(self):
    self.lifecycles = self.continuity = object()
    self.maps = ({}, {})
    self.hits = self.misses = 0

  def get(self, lifecycles, continuity):
    if lifecycles is self.lifecycles and continuity is self.continuity:
      self.hits += 1
    else:
      maps = ({item.slot: item for item in lifecycles},
              {row[0]: dict(zip(CONTINUITY_COLUMNS, row)) for row in continuity if len(row) == len(CONTINUITY_COLUMNS)})
      self.maps = maps
      self.lifecycles, self.continuity = lifecycles, continuity
      self.misses += 1
    return self.maps


def select_motion_target(targets, motion, now_ns, *, audit=None, decision=None, stationary=None, lifecycles=(), receipts=None,
                         continuity=(), history=None, publication=None, accept_history=False, ranker=None, input_cache=None):
  """Choose a *candidate* in an uncertain motion corridor, never an OEM target."""
  rows, candidates, ambiguity_checks = [], [], []
  separated_assignments, separated_assignment_count = [], 0
  evaluations = {}
  common_path_trials, common_path_checks = [], []
  if input_cache is None:
    lifecycle_by_slot = {item.slot: item for item in lifecycles}
    continuity_by_slot = {row[0]: dict(zip(CONTINUITY_COLUMNS, row)) for row in continuity if len(row) == len(CONTINUITY_COLUMNS)}
  else:
    lifecycle_by_slot, continuity_by_slot = input_cache.get(lifecycles, continuity)
  motion_reason = motion.reason
  approach = motion.stopped_approach
  stationary_geometry = (motion_reason == 'STOPPED_WITHOUT_RECENT_HEADING' and motion.standstill
    and 0 <= now_ns-motion.time_ns <= MOTION_AGE_NS and 0 <= now_ns-motion.car_ns <= MOTION_AGE_NS
    and usable_approach(approach, now_ns, max_age_ns=MOTION_AGE_NS, position_budget_m=BASE_POSITION_UNCERTAINTY_M))
  if motion_reason is None and (not all(math.isfinite(v) for v in
      (motion.speed, motion.yaw, motion.curvature, motion.curvature_error, motion.curvature_rate))
      or motion.speed < 0 or motion.curvature_error < 0 or motion.curvature_rate < 0):
    motion_reason = 'INVALID_MOTION_VALUE'
  if motion_reason is None and not (0 <= now_ns-motion.time_ns <= MOTION_AGE_NS
                                    and 0 <= now_ns-motion.car_ns <= MOTION_AGE_NS):
    motion_reason = 'STALE_MOTION'
  held = stationary.prepare(targets, motion, now_ns, lifecycles) if stationary is not None else None
  motion_age = curvature_error = uncertainty_components = None
  if motion_reason is None:
    motion_age = max(0., (now_ns-(motion.sensor_ns or motion.time_ns))/1e9)
    curvature_error = motion.curvature_error+motion.curvature_rate*motion_age
    if motion.speed > 0:
      uncertainty_components = {'curvature_floor': .0001, 'fused_yaw_std_over_speed': 2*motion.yaw_std/motion.speed,
        'yaw_disagreement_over_speed': abs(motion.yaw-motion.vehicle_yaw)/motion.speed,
        'latency_addition': motion.curvature_rate*motion_age,
        'future_road': 'NOT_OBSERVED; current twist is a display hypothesis, not future-road covariance'}

  def finish(target, reason):
    legacy_slot, legacy_reason = (target.slot if target else None), reason
    ranking = None
    if ranker is not None:
      blocking = next((r['slot'] for r in ambiguity_checks if r['reason'] not in
                      ('OBSERVED_ORDER_SEPARATED', 'TRIAL_COMMON_CURVATURE_SEPARATED')), None)
      target, ranking = ranker.evaluate(targets, rows, publication, now_ns, accept=accept_history,
        half_width=CORRIDOR_HALF_WIDTH_M, allowance=BASE_POSITION_UNCERTAINTY_M,
        legacy_target=target, legacy_reason=reason, blocking_slot=blocking)
      if target is not None and ranking['slots']:
        reason = 'TRIAL_AMBIGUOUS_RANKED_CANDIDATES' if ranking['state'] == 'ambiguous_pair' else 'TRIAL_RANKED_MOTION_CANDIDATE'
    if stationary is not None:
      stationary.observe(target, motion, now_ns, lifecycles)
    data = {'selected_slot': target.slot if target is not None else None, 'selection_reason': reason,
            'radar_distance_basis': distance_basis(),
            'pairing_reason': 'INDEPENDENT_SELECTION_NO_MODEL_PAIRING', 'paired': False,
            'selection_source': 'vehicle_motion_corridor', 'motion': motion.record(),
            'motion_input_reason': motion_reason,
            'motion_age_at_decision_ns': now_ns-motion.time_ns if motion.time_ns else None,
            'car_age_at_decision_ns': now_ns-motion.car_ns if motion.car_ns else None,
            'motion_check_to_decision_ns': now_ns-motion.checked_ns if motion.checked_ns else None,
            'geometry_time_alignment': 'constant ego twist and longitudinal relative speed; raw values unchanged',
            'selection_status': ('trial' if reason in ('TRIAL_UNCERTAIN_MOTION_CANDIDATE', 'TRIAL_BOUNDARY_CONTINUITY_CANDIDATE',
                                                      'TRIAL_STATIONARY_APPROACH_CANDIDATE', 'TRIAL_SHARED_CURVATURE_PATH_CANDIDATE',
                                                      'TRIAL_AMBIGUOUS_RANKED_CANDIDATES', 'TRIAL_RANKED_MOTION_CANDIDATE') else
                                 'candidate' if target is not None else 'unconfirmed'),
            'corridor': {'half_width_m': CORRIDOR_HALF_WIDTH_M, 'distance_limit_m': None,
                         'host_distance_cut_applied': False,
                         'uncertainty_motion_age_s': motion_age, 'effective_curvature_error': curvature_error,
                         'uncertainty_components': uncertainty_components,
                         'radar_origin': 'fixed offset on DBC distance; physical origin remains provisional'}}
    data['eligible_observation_slots'] = tuple(r['slot'] for r in rows if r['stable'] and r['reason'] in (
      'ELIGIBLE', 'TRIAL_UNCERTAIN_MOTION', 'TRIAL_BOUNDARY_CONTINUITY', 'TRIAL_STATIONARY_APPROACH', 'STATIONARY_CONTINUITY'))
    if ranking is not None:
      data.update(candidate_ranking=ranking, legacy_selected_slot=legacy_slot, legacy_selection_reason=legacy_reason)
    data['boundary_policy'] = {'revision': 1, 'maximum_extra_residual_m': BASE_POSITION_UNCERTAINTY_M,
      'requires': 'fresh stable same-generation consecutive accepted observations and small observed lateral change',
      'semantics': 'provisional overlap of the existing position allowance; not a wider measured lane or origin correction'}
    data['stationary_tracking'] = {'used': reason == 'STATIONARY_TRACK_CONTINUITY',
      'reason': stationary.reason if stationary is not None else 'UNAVAILABLE',
      'key': stationary.key if stationary is not None else None,
      'stop_ns': (stationary.stop_ns or None) if stationary is not None else None, 'max_hold_ns': STOP_TRACK_NS,
      'semantics': 'fresh observed lifecycle continuity only; not a physical target identity or new path'}
    data['stationary_tracking']['approach_requalification'] = bool(stationary_geometry)
    if stationary is not None and getattr(stationary, 'last_failure', None):
      data['stationary_tracking']['last_failure'] = stationary.last_failure
    blocking = next((row for row in ambiguity_checks if row['reason'] not in
                     ('OBSERVED_ORDER_SEPARATED', 'TRIAL_COMMON_CURVATURE_SEPARATED')), None)
    data['shared_path_evidence'] = {'revision': 3, 'trial': bool(common_path_trials), 'alternatives': [row['slot'] for row in common_path_trials],
      'checks': common_path_checks[:4], 'checks_omitted': max(0, len(common_path_checks)-4),
      'required_accepted_scans': CorridorHistory.required, 'uncertainty_values_changed': False,
      'semantics': 'conditional nominal path after continuous core/outside observations; real future road remains unknown'}
    data['ambiguity_summary'] = {'comparisons': len(ambiguity_checks), 'blocking_slot': blocking['slot'] if blocking else None,
                                 'reason': blocking['reason'] if blocking else None}
    data['assignment_geometry'] = {'revision': 2, 'method': 'axis_interval_intersection',
      'separated_farther_count': separated_assignment_count, 'separated_farther': separated_assignments,
      'columns': ('slot', 'longitudinal_gap_m', 'longitudinal_margin_m', 'lateral_gap_m', 'lateral_margin_m'),
      'omitted': max(0, separated_assignment_count-len(separated_assignments)),
      'semantics': 'lateral uncertainty cannot enlarge longitudinal overlap; not an OEM lead or physical identity assertion'}
    data['path_assumption'] = 'short constant ego curvature hypothesis; not a measured future road path'
    if decision is not None:
      decision.update(data)
    if audit is not None:
      audit.update(data, candidates=rows, ranked_slots=[t.slot for t in candidates], ambiguity_checks=ambiguity_checks)
      evaluated = sorted((r for r in rows if r['motion_residual_m'] is not None),
                         key=lambda r: (abs(r['motion_residual_m']), r['distance_m']))
      audit['evaluated_slots'] = [r['slot'] for r in evaluated]
      for rank, row in enumerate(evaluated):
        row['evaluation_rank'] = rank
      for rank, t in enumerate(candidates):
        row = next(row for row in rows if row['slot'] == t.slot and row['receipt_ns'] == t.time_ns)
        row.update(rank=rank, selected=t is target)
    return target, False

  for target in targets:
    corrected = candidate_distance(target.distance)
    x, y = corrected if corrected is not None else float('nan'), target.lateral
    lifecycle = lifecycle_by_slot.get(target.slot)
    receipt = (receipts or {}).get(target.slot)
    if receipt is not None and receipt.member2_ns != target.time_ns:
      receipt = None  # Never replace cached target provenance with a newer member.
    deadline = target.valid_until_ns or target.time_ns+SCAN_TIMEOUT_NS
    reason, residual, envelope = motion_reason, None, None
    xnow = ynow = path_y = order_error = None
    uncertainty = 'NOT_EVALUATED'
    boundary_evidence = continuity_by_slot.get(target.slot)
    boundary_continuous = bool(
      boundary_evidence is not None and lifecycle is not None and target.stable and
      lifecycle.consecutive_publication and lifecycle.boundary_reason is None and not lifecycle.reinitialized and
      boundary_evidence['member2_ns'] == target.time_ns and boundary_evidence['generation'] == lifecycle.generation and
      boundary_evidence['stable'] and boundary_evidence['boundary_reason'] is None and
      boundary_evidence['stability_reason'] == 'CONTINUOUS_OBSERVATIONS' and
      boundary_evidence['delta_ns'] is not None and 0 < boundary_evidence['delta_ns'] <= SCAN_TIMEOUT_NS and
      boundary_evidence['lateral_delta_m'] is not None and math.isfinite(boundary_evidence['lateral_delta_m']) and
      abs(boundary_evidence['lateral_delta_m']) <= BASE_POSITION_UNCERTAINTY_M)
    if not all(math.isfinite(v) for v in (x, y, target.speed)) or x <= 0:
      reason = 'INVALID_RADAR_POSITION'
    elif not 0 <= now_ns-target.time_ns or now_ns > deadline:
      reason = 'EXPIRED_OR_FUTURE'
    elif stationary_geometry:
      age = (now_ns-target.time_ns)/1e9
      xnow, ynow = x+target.speed*age, y
      c, s = math.cos(approach.heading_change), math.sin(approach.heading_change)
      ax, ay = c*xnow-s*ynow, s*xnow+c*ynow
      k = approach.curvature
      if xnow <= 0 or ax <= 0 or abs(k*ax) >= 1.:
        reason = 'CURVATURE_GEOMETRY_UNSUPPORTED'
      else:
        path_y = 0. if abs(k) < 1e-8 else k*ax*ax/(1+math.sqrt(1-(k*ax)**2))
        residual = ay-path_y
        envelope = (BASE_POSITION_UNCERTAINTY_M+approach.travelled_m+abs(ax)*approach.heading_error
                    +.5*ax*ax*approach.curvature_error+.5*age)
        order_error = BASE_POSITION_UNCERTAINTY_M+approach.travelled_m+.5*age
        uncertainty = 'OVERLAPPING'
        if not all(math.isfinite(v) for v in (xnow, ynow, residual, envelope, order_error)):
          reason = 'INVALID_STATIONARY_GEOMETRY'
        elif abs(residual) > CORRIDOR_HALF_WIDTH_M:
          reason = 'OUTSIDE_MOTION_CORRIDOR'
        elif (target.stable and StationaryTrack.lifecycle_key(target, lifecycles) is not None
              and abs(target.speed) <= 1.):
          reason = 'TRIAL_STATIONARY_APPROACH'
        else:
          reason = 'MOTION_UNCERTAIN'
    elif motion_reason == 'STOPPED_WITHOUT_RECENT_HEADING' and target is held:
      reason = 'STATIONARY_CONTINUITY'
      xnow, ynow, path_y = x, y, y
      order_error = BASE_POSITION_UNCERTAINTY_M + .5*(now_ns-target.time_ns)/1e9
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
      # Existing position/age allowance plus the magnitude of ego-turn alignment.
      # This is a conservative ordering heuristic, not a measured SI confidence bound.
      order_error = BASE_POSITION_UNCERTAINTY_M+.5*age+abs(xnow-(x+target.speed*age))
      if age > .5:
        reason = 'MOTION_ALIGNMENT_TOO_OLD'
      elif xnow <= 0 or abs(motion.curvature*xnow) >= 1.:
        # This is the domain of the constant-curvature geometry, not a distance
        # horizon or an assumption that a farther object cannot be displayed.
        reason = 'CURVATURE_GEOMETRY_UNSUPPORTED'
      else:
        k = motion.curvature
        path_y = 0. if abs(k) < 1e-8 else k*xnow*xnow/(1+math.sqrt(1-(k*xnow)**2))
        residual = ynow-path_y
        # A noisy frame-to-frame derivative is not a sustained future turn rate.
        # Account for change since the measured motion, rather than multiplying
        # that derivative by the target's entire future travel horizon.
        envelope = BASE_POSITION_UNCERTAINTY_M+.5*xnow*xnow*curvature_error+.5*age
        uncertainty = 'CONTAINED' if abs(residual)+envelope <= CORRIDOR_HALF_WIDTH_M else 'OVERLAPPING'
        if abs(residual) > CORRIDOR_HALF_WIDTH_M:
          reason = ('TRIAL_BOUNDARY_CONTINUITY' if boundary_continuous and
                    abs(residual) <= CORRIDOR_HALF_WIDTH_M+BASE_POSITION_UNCERTAINTY_M else 'OUTSIDE_MOTION_CORRIDOR')
        elif uncertainty == 'CONTAINED':
          reason = 'ELIGIBLE'
        elif (target.stable and StationaryTrack.lifecycle_key(target, lifecycles) is not None):
          # Only a consecutive, non-reinitialized observed trajectory can be a
          # provisional candidate when the nominal corridor fits but its error
          # envelope overlaps adjacent space. Never label this a certain lead.
          reason = 'TRIAL_UNCERTAIN_MOTION'
        else:
          reason = 'MOTION_UNCERTAIN'
    if reason in ('ELIGIBLE', 'STATIONARY_CONTINUITY', 'TRIAL_UNCERTAIN_MOTION', 'TRIAL_BOUNDARY_CONTINUITY', 'TRIAL_STATIONARY_APPROACH'):
      candidates.append(target)
    rows.append({'slot': target.slot, 'receipt_ns': target.time_ns,
                 'distance_m': target.distance if math.isfinite(target.distance) else None,
                 'corrected_distance_m': corrected, 'stable': target.stable,
                 'lateral_m': y if math.isfinite(y) else None,
                 'relative_speed_mps': target.speed if math.isfinite(target.speed) else None,
                 'host_generation': lifecycle.generation if lifecycle is not None else None,
                 'lifecycle_boundary': lifecycle.boundary_reason if lifecycle is not None else None,
                 'reinitialized': lifecycle.reinitialized if lifecycle is not None else None,
                 'consecutive_publication': lifecycle.consecutive_publication if lifecycle is not None else None,
                 'm2_age_ns': now_ns-target.time_ns,
                 'm3_ns': receipt.member3_ns if receipt is not None else None,
                 'm3_age_ns': now_ns-receipt.member3_ns if receipt is not None else None,
                 'aligned_x_m': xnow, 'aligned_y_m': ynow, 'path_y_m': path_y, 'order_error_m': order_error,
                 'reason': reason, 'motion_residual_m': residual, 'uncertainty_envelope_m': envelope,
                 'uncertainty': uncertainty, 'evaluation_rank': None, 'rank': None, 'selected': False})
    if residual is not None and CORRIDOR_HALF_WIDTH_M < abs(residual) <= CORRIDOR_HALF_WIDTH_M+BASE_POSITION_UNCERTAINTY_M:
      rows[-1].update(boundary_continuity_eligible=boundary_continuous,
                     boundary_continuity=boundary_evidence if reason == 'TRIAL_BOUNDARY_CONTINUITY' else None)
    evaluations[id(target)] = rows[-1]
  if history is not None and publication is not None and accept_history:
    history.observe(rows, publication, motion=motion, now_ns=now_ns)
  candidates.sort(key=lambda t: evaluations[id(t)]['aligned_x_m'])
  if not candidates:
    return finish(None, motion_reason or 'NO_MOTION_CORRIDOR_CANDIDATE')
  if not candidates[0].stable:
    return finish(None, 'NEAREST_UNSTABLE')
  selected = candidates[0]
  chosen_row = evaluations[id(selected)]
  for other in candidates[1:]:
    row = evaluations[id(other)]
    gap = row['aligned_x_m']-chosen_row['aligned_x_m']
    margin = row['order_error_m']+chosen_row['order_error_m']
    separated = gap > margin
    ambiguity_checks.append({'slot': other.slot, 'aligned_gap_m': gap, 'required_order_margin_m': margin,
                             'reason': 'OBSERVED_ORDER_SEPARATED' if separated else 'ORDER_INTERVAL_OVERLAP',
                             'stable_history': other.stable})
    if not separated:
      return finish(None, 'ORDER_INTERVAL_AMBIGUITY')
  # A potentially in-path, closer observation may not be silently skipped just
  # because its nominal lateral position misses the corridor. Compare current
  # aligned position/error, not a fixed 3m longitudinal window.
  for row in rows:
    if (row['slot'] == selected.slot or row['reason'] not in ('OUTSIDE_MOTION_CORRIDOR', 'MOTION_UNCERTAIN') or
        row['aligned_x_m'] is None or row['order_error_m'] is None or row['uncertainty_envelope_m'] is None):
      continue
    possible_corridor = abs(row['motion_residual_m']) <= CORRIDOR_HALF_WIDTH_M+row['uncertainty_envelope_m']
    gap = row['aligned_x_m']-chosen_row['aligned_x_m']
    order_margin = row['order_error_m']+chosen_row['order_error_m']
    possibly_closer = gap <= order_margin
    # A farther alternative is ambiguous only when its longitudinal interval
    # can reach the chosen interval and its lateral interval can reach the
    # corridor. These are heuristic bounds, not measured covariances.
    lateral_margin = (row['uncertainty_envelope_m'] or 0.)+(chosen_row['uncertainty_envelope_m'] or 0.)
    # These are axis bounds, not an isotropic radius. A large lateral bound
    # cannot make longitudinally disjoint observations overlap.
    if possible_corridor and possibly_closer:
      separate, proof = history.separates(chosen_row, row) if history is not None else (False, None)
      if proof is not None:
        common_path_checks.append({'slot': row['slot'], **proof})
      if separate:
        common_path_trials.append({'slot': row['slot'], **proof})
        ambiguity_checks.append({'slot': row['slot'], 'reason': 'TRIAL_COMMON_CURVATURE_SEPARATED',
                                 'aligned_gap_m': gap, 'required_order_margin_m': order_margin})
        continue
      ambiguity_checks.append({'slot': row['slot'],
                               'reason': 'POSSIBLY_CLOSER_CORRIDOR_OVERLAP',
                               'aligned_gap_m': gap, 'required_order_margin_m': order_margin,
                               'assignment_margin_m': order_margin})
      return finish(None, 'UNCERTAINTY_OVERLAP_AMBIGUITY')
    if possible_corridor and chosen_row['uncertainty'] == 'OVERLAPPING' and gap > order_margin:
      separated_assignment_count += 1
      if len(separated_assignments) < 4:
        separated_assignments.append((row['slot'], gap, order_margin,
                                      abs(row['motion_residual_m']-chosen_row['motion_residual_m']), lateral_margin))
  selected_reason = next(r['reason'] for r in rows if r['slot'] == selected.slot and r['receipt_ns'] == selected.time_ns)
  return finish(selected, 'TRIAL_SHARED_CURVATURE_PATH_CANDIDATE' if common_path_trials else
                'TRIAL_STATIONARY_APPROACH_CANDIDATE' if selected_reason == 'TRIAL_STATIONARY_APPROACH' else
                'STATIONARY_TRACK_CONTINUITY' if selected is held and motion_reason is not None else
                'TRIAL_BOUNDARY_CONTINUITY_CANDIDATE' if selected_reason == 'TRIAL_BOUNDARY_CONTINUITY' else
                'TRIAL_UNCERTAIN_MOTION_CANDIDATE' if selected_reason == 'TRIAL_UNCERTAIN_MOTION' else
                'NEAREST_STABLE_MOTION_CANDIDATE')
