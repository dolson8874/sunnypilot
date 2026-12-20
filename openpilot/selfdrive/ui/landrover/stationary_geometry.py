"""Observed stationary ego reference, independent of radar slot lifetimes.

This is a provisional continuation of the approach corridor, not a measured
future lane. It cannot start without observed motion and never owns a target.
"""
from dataclasses import dataclass
import math

from openpilot.common.transformations.orientation import rot_from_euler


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

  def _discard(self, previous):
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
      self._discard(previous)
      return None
    # Same NED/device/calibrated-frame convention as locationd's pose adapter.
    ned_from_calib = rot_from_euler(values[:3]) @ rot_from_euler(calibration.rpyCalib)
    if math.hypot(ned_from_calib[1, 0], ned_from_calib[0, 0]) < 1e-3:
      self._discard(previous)
      return None
    heading = math.atan2(ned_from_calib[1, 0], ned_from_calib[0, 0])
    pose_std = math.sqrt(sum(v*v for v in values[3:]))
    reference = self.reference
    if reference is None:
      if (previous is None or previous.moving_ns == self.blocked_moving_ns or speed > quiet_speed
          or not 0 <= event_ns-previous.moving_ns <= heading_hold_ns):
        return None
      self.anchor_heading, self.anchor_std = heading, pose_std
      reference = StationaryApproach(event_ns, previous.moving_ns, sensor_ns,
                                    previous.curvature, max(previous.curvature_error, 2*yaw_std/5.), 0., 0., 0.)
    dt_ns = sensor_ns-reference.sensor_ns
    if not 0 <= dt_ns <= max_age_ns:
      self._discard(previous)
      return None
    travel = reference.travelled_m+speed*dt_ns/1e9
    if not math.isfinite(travel) or not 0 <= travel <= position_budget_m:
      self._discard(previous)
      return None
    delta = -math.remainder(heading-self.anchor_heading, 2*math.pi)  # left positive
    heading_error = 2*(self.anchor_std+pose_std)
    if (heading_error >= math.pi/2 or
        abs(math.remainder(delta-reference.heading_change, 2*math.pi)) > heading_error+abs(yaw)*dt_ns/1e9):
      self._discard(previous)
      return None
    # Keep both pose uncertainty contributions; do not assume independent
    # samples or turn gyro white noise into an unjustified drift estimate.
    self.reference = StationaryApproach(reference.anchor_ns, reference.moving_ns, sensor_ns,
                                       reference.curvature, reference.curvature_error,
                                       delta, heading_error, travel)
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
