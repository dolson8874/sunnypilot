"""Observed stationary ego reference, independent of radar slot lifetimes.

This is a provisional continuation of the approach corridor, not a measured
future lane. It cannot start without observed motion and never owns a target.
"""
from dataclasses import dataclass
import math

from openpilot.common.transformations.orientation import rot_from_euler


def seed_diagnostics(moving, creeping, creep_count, selected, reference, now_ns, hold_ns):
  """Compare two observed seeds without choosing a path or shrinking uncertainty."""
  candidates = []
  for kind, seed in (('moving', moving), ('creep', creeping)):
    if seed is None:
      continue
    age = now_ns-seed.time_ns
    candidates.append((kind, seed.time_ns, age, seed.speed, seed.curvature, seed.curvature_error,
                       'EXPIRED_OR_FUTURE' if not 0 <= age <= hold_ns else
                       'NEEDS_DISTINCT_OBSERVATIONS' if kind == 'creep' and creep_count < 2 else 'FRESH'))
  a, b = moving, creeping
  comparable = (a is not None and b is not None and
                all(0 <= now_ns-s.time_ns <= hold_ns for s in (a, b)))
  overlap = (abs(a.curvature-b.curvature) <= a.curvature_error+b.curvature_error) if comparable else None
  fresh_selected = (selected is not None and 0 <= now_ns-selected.time_ns <= hold_ns
                    and (selected is not creeping or creep_count >= 2))
  return {'revision': 1, 'candidates': tuple(candidates),
          'selected_seed_ns': selected.time_ns if fresh_selected else None,
          'active_reference_seed_ns': reference.moving_ns if reference is not None else None,
          'curvature_intervals_overlap': overlap}


@dataclass(frozen=True)
class StationaryApproach:
  anchor_ns: int
  moving_ns: int
  sensor_ns: int
  curvature: float
  curvature_error: float
  heading_change: float
  heading_error: float
  travelled_m: float


class StoppedApproach:
  def __init__(self):
    self.clear()

  def clear(self):
    self.reference = None
    self.anchor_heading = self.anchor_std = None
    self.blocked_moving_ns = None
    self.report = {'reason': 'NO_REFERENCE'}

  def _discard(self, previous, reason):
    self.report = {'reason': reason, 'anchor_ns': self.reference.anchor_ns if self.reference else None,
                   'travelled_m': self.reference.travelled_m if self.reference else None}
    self.reference = None
    self.anchor_heading = self.anchor_std = None
    # An optional pose failure or excessive travel must not reset the budget
    # and re-anchor from the same old moving observation on the next poll.
    self.blocked_moving_ns = previous.moving_ns if previous is not None else None

  def update(self, *, previous, stopped, speed, yaw_std, device, calibration,
             event_ns, sensor_ns, max_age_ns, heading_hold_ns, position_budget_m, quiet_speed, yaw):
    if not stopped:
      self.clear()
      return None
    pose = getattr(device, 'orientationNED', None)
    values = tuple(getattr(pose, k, float('nan')) for k in ('x', 'y', 'z', 'xStd', 'yStd', 'zStd'))
    if (pose is None or not pose.valid or not all(math.isfinite(v) for v in values)
        or not all(0 < v <= math.pi for v in values[3:])):
      self._discard(previous, 'INVALID_STATIONARY_POSE')
      return None
    # Same NED/device/calibrated-frame convention as locationd's pose adapter.
    ned_from_calib = rot_from_euler(values[:3]) @ rot_from_euler(calibration.rpyCalib)
    if math.hypot(ned_from_calib[1, 0], ned_from_calib[0, 0]) < 1e-3:
      self._discard(previous, 'INVALID_STATIONARY_HEADING')
      return None
    heading = math.atan2(ned_from_calib[1, 0], ned_from_calib[0, 0])
    pose_std = math.sqrt(sum(v*v for v in values[3:]))
    reference = self.reference
    if reference is None:
      if (previous is None or previous.moving_ns == self.blocked_moving_ns or speed > quiet_speed
          or not 0 <= event_ns-previous.moving_ns <= heading_hold_ns):
        self.report = {'reason': ('NO_FRESH_APPROACH_SEED' if previous is None else 'CONSUMED_APPROACH_SEED'
                       if previous.moving_ns == self.blocked_moving_ns else 'STILL_CREEPING'
                       if speed > quiet_speed else 'APPROACH_SEED_EXPIRED')}
        return None
      self.anchor_heading, self.anchor_std = heading, pose_std
      reference = StationaryApproach(event_ns, previous.moving_ns, sensor_ns,
                                    previous.curvature, max(previous.curvature_error, 2*yaw_std/5.), 0., 0., 0.)
    dt_ns = sensor_ns-reference.sensor_ns
    if not 0 <= dt_ns <= max_age_ns:
      self._discard(previous, 'STATIONARY_POSE_GAP')
      return None
    travel = reference.travelled_m+speed*dt_ns/1e9
    if not math.isfinite(travel) or not 0 <= travel <= position_budget_m:
      self._discard(previous, 'STATIONARY_TRAVEL_BUDGET')
      return None
    delta = -math.remainder(heading-self.anchor_heading, 2*math.pi)  # left positive
    heading_error = 2*(self.anchor_std+pose_std)
    if (heading_error >= math.pi/2 or
        abs(math.remainder(delta-reference.heading_change, 2*math.pi)) > heading_error+abs(yaw)*dt_ns/1e9):
      self._discard(previous, 'STATIONARY_HEADING_CONFLICT')
      return None
    # Keep both pose uncertainty contributions; do not assume independent
    # samples or turn gyro white noise into an unjustified drift estimate.
    self.reference = StationaryApproach(reference.anchor_ns, reference.moving_ns, sensor_ns,
                                       reference.curvature, reference.curvature_error,
                                       delta, heading_error, travel)
    self.report = {'reason': 'CURRENT_OBSERVED_APPROACH', 'anchor_ns': reference.anchor_ns,
                   'moving_ns': reference.moving_ns, 'travelled_m': travel, 'position_budget_m': position_budget_m}
    return self.reference


def usable_approach(reference, now_ns, *, max_age_ns, position_budget_m):
  if not isinstance(reference, StationaryApproach):
    return False
  return (0 < reference.moving_ns <= reference.anchor_ns <= reference.sensor_ns <= now_ns
          and now_ns-reference.sensor_ns <= max_age_ns
          and all(math.isfinite(v) for v in (reference.curvature, reference.curvature_error,
                                            reference.heading_change, reference.heading_error, reference.travelled_m))
          and reference.curvature_error >= 0 and 0 <= reference.heading_error < math.pi/2
          and 0 <= reference.travelled_m <= position_budget_m)
