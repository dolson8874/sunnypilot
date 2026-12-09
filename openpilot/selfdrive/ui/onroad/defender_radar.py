import math
from collections import deque
from typing import NamedTuple

import numpy as np

from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from opendbc.car import Bus
from opendbc.car.landrover.radar_interface import RadarScanDecoder, SCAN_TIMEOUT_NS
from opendbc.car.landrover.values import CAR, DBC


MAX_DISTANCE = 100.0
# Display-only receive watchdog: allow three observed scan periods, bounded even
# if headers or unrelated CAN traffic continue without a complete radar scan.
MAX_RECEIVE_GAP_NS = 500_000_000
MISSED_SCAN_PERIODS = 3
SCAN_PERIOD_WINDOW = 16


class Target(NamedTuple):
  time_ns: int
  distance: float
  lateral: float  # Left positive
  speed: float
  stable: bool = True
  slot: int | None = None
  valid_until_ns: int = 0  # Radar snapshot deadline; time_ns remains the original member2 receipt time.


def target_is_current(target, now_ns):
  if target is None or now_ns < target.time_ns:
    return False
  deadline = target.valid_until_ns or target.time_ns + SCAN_TIMEOUT_NS
  return now_ns <= deadline


def model_target(model, time_ns):
  if not len(model.leadsV3) or not len(model.velocity.x):
    return None
  lead = model.leadsV3[0]
  if not lead.prob >= 0.60 or not (len(lead.x) and len(lead.y) and len(lead.v)):
    return None
  distance = lead.x[0] - RADAR_TO_CAMERA
  lateral = -lead.y[0]
  speed = lead.v[0] - model.velocity.x[0]
  if 0 < distance <= MAX_DISTANCE and math.isfinite(lateral) and math.isfinite(speed):
    return Target(time_ns, distance, lateral, speed)
  return None


def select_radar_target(targets, vision, path_x, path_y, now_ns):
  if len(path_x) < 2 or len(path_x) != len(path_y):
    return None, False
  path_x, path_y = np.asarray(path_x), np.asarray(path_y)
  fresh_targets = [target for target in targets if target_is_current(target, now_ns)]
  candidates = []
  for target in fresh_targets:
    x = target.distance + RADAR_TO_CAMERA
    if path_x[0] <= x <= path_x[-1] and abs(target.lateral + np.interp(x, path_x, path_y)) <= 1.15:
      candidates.append(target)
  candidates.sort(key=lambda target: target.distance)
  if (not candidates or not candidates[0].stable
      or (len(candidates) > 1 and candidates[1].distance - candidates[0].distance <= 3.)):
    return None, False

  # Select the radar lead from its own position and history before comparing the camera lead.
  radar = candidates[0]
  if len(candidates) != 1 or vision is None:
    return radar, False
  occluded = any(other.distance < radar.distance and abs(other.lateral - radar.lateral * other.distance / radar.distance) <= 1.
                 for other in fresh_targets)
  if occluded:
    return radar, False

  dt = (vision.time_ns - radar.time_ns) / 1e9
  paired = (abs(dt) <= SCAN_TIMEOUT_NS / 1e9
            and abs(radar.distance + radar.speed * dt - vision.distance) <= max(5., vision.distance * .20)
            and abs(radar.speed - vision.speed) <= 2.
            and abs(radar.lateral - vision.lateral) <= 1.25)
  return radar, paired


def slot_class(scan, members, slot):
  # The occupied index and observed reinitialization patterns are diagnostic evidence.
  m0, m1, m3, m4 = (int.from_bytes(scan.slot_metadata[members[i]], 'little') for i in (0, 1, 3, 4))
  if (m4 >> 20) & 63 != slot + 1:
    return None
  m2 = int.from_bytes(scan.member2[members[2]][1], 'little')
  restarted = (m0 >> 36 == 0x1fdfc50 or
               ((m1 >> 33) & 255 == 127 and (m1 >> 15) & 1023 in (100, 800)
                and (m2 >> 8) & 511 in (36, 367) and (m3 >> 15) & 255 == 0))
  return (m4 >> 16) & 15, restarted


class RadarMarkerScans:
  def __init__(self):
    self.decoder = RadarScanDecoder(DBC[CAR.LANDROVER_DEFENDER_2023][Bus.radar], capture_slot_metadata=True)
    self.previous_scan = None
    self.previous_targets = {}
    self.targets = ()
    self.received_ns = 0
    self.deadline_ns = 0
    self._periods = deque(maxlen=SCAN_PERIOD_WINDOW)

  def expire(self, time_ns):
    self.decoder.expire(time_ns)
    if self.deadline_ns and time_ns > self.deadline_ns:
      self.previous_scan = None
      self.previous_targets = {}
      self.targets = ()
      self.deadline_ns = 0
      self._periods.clear()

  def update(self, time_ns, frames):
    if time_ns < self.decoder.last_ns:
      return
    self.expire(time_ns)
    self.decoder.update([(time_ns, frames)])
    scan = self.decoder.latest
    if scan is None:
      # A partial/corrupt scan is unknown, not an observed vacant slot. Keep
      # the last complete snapshot only until its independent receive deadline.
      return
    if scan is self.previous_scan:
      return

    previous = self.previous_scan
    consecutive = previous is not None and ((scan.counter - previous.counter) & 0xf) == 1
    if consecutive:
      period = scan.start_ns - previous.start_ns
      consecutive = 0 < period <= MAX_RECEIVE_GAP_NS
      if consecutive:
        self._periods.append(period)
    if not consecutive:
      self._periods.clear()
    receive_gap = min(MAX_RECEIVE_GAP_NS, MISSED_SCAN_PERIODS * max(self._periods)) if self._periods else MAX_RECEIVE_GAP_NS
    self.received_ns = time_ns
    self.deadline_ns = time_ns + receive_gap
    targets = {}
    for slot, address in enumerate(self.decoder.slot_member2):
      estimate = self.decoder.slot_estimate(slot)
      if not 1.5 <= estimate.range_est_m <= MAX_DISTANCE:
        continue
      slot_state = slot_class(scan, self.decoder.layout.slots[slot], slot)
      if slot_state is None:
        continue
      classification, restarted = slot_state
      signal = self.decoder.layout.messages[address].sigs['LATERAL_EST_M']
      lateral = estimate.lateral_raw * signal.factor + signal.offset
      target = Target(estimate.mono_time_ns, estimate.range_est_m, lateral, estimate.relative_speed_est_mps,
                      slot=slot, valid_until_ns=min(self.deadline_ns, estimate.mono_time_ns + MAX_RECEIVE_GAP_NS))
      targets[slot] = (target, None if restarted else classification)

    observations = []
    for slot, (target, classification) in targets.items():
      stable = False
      previous_slot = self.previous_targets.get(slot)
      if consecutive and classification is not None and previous_slot is not None and previous_slot[1] == classification:
        old = previous_slot[0]
        dt = (target.time_ns - old.time_ns) / 1e9
        stable = (0 < dt <= MAX_RECEIVE_GAP_NS / 1e9 and abs(target.distance - old.distance) <= 2. + dt * abs(old.speed)
                  and abs(target.lateral - old.lateral) <= 1.25)
      # Unstable occupied slots may block a pairing while they gather a new history.
      observations.append(target._replace(stable=stable))
    self.previous_scan = scan
    self.previous_targets = targets
    self.targets = tuple(observations)
