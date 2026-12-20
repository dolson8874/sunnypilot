from dataclasses import replace
import math
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.ui.landrover.radar_motion import (
  BASE_POSITION_UNCERTAINTY_M, MOTION_AGE_NS, Motion, MotionEstimator, StationaryTrack, select_motion_target,
)
from openpilot.selfdrive.ui.landrover.stationary_geometry import usable_approach
from openpilot.selfdrive.ui.landrover.marker_stability import EmphasisTracker
from openpilot.selfdrive.ui.landrover.tests.test_radar_motion import inputs, motion, NOW
from openpilot.selfdrive.ui.landrover.tests.test_radar_motion_stationary import lifecycle
from openpilot.selfdrive.ui.onroad.defender_radar import Target
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import snapshot


def state():
  sm = inputs(vEgo=10., yawRate=0.)
  sm['deviceMotion'].angularVelocityDevice.z = 0.
  sm['deviceMotion'].orientationNED = NS(x=0., y=0., z=.2, xStd=.01, yStd=.01, zStd=.15, valid=True)
  est = MotionEstimator()
  assert est.update(sm, NOW).reason is None
  return sm, est


def advance(sm, est, t, *, speed=0.):
  sm['carState'].vEgo = speed
  sm['carState'].standstill = speed == 0.
  for service in sm.logMonoTime:
    sm.logMonoTime[service] = t
  sm['deviceMotion'].timestamp = t
  return est.update(sm, t)


def stopped_state(seconds=3):
  sm, est = state()
  m = None
  for i in range(1, seconds*10+1):
    m = advance(sm, est, NOW+i*100_000_000)
  return sm, est, m


def test_long_stop_has_current_pose_reference_without_claiming_new_moving_heading():
  _, _, m = stopped_state(45)
  t = NOW+45_000_000_000
  assert m.reason == 'STOPPED_WITHOUT_RECENT_HEADING' and m.moving_ns == 0
  assert m.record()['yaw'] is None
  assert m.stopped_approach.moving_ns == NOW
  assert m.stopped_approach.sensor_ns == t
  target = Target(t, 7.2, .375, 0., slot=4, valid_until_ns=t+400_000_000)
  decision = {}
  result, _ = select_motion_target((target,), m, t, decision=decision, lifecycles=(lifecycle(),))
  assert result is target and decision['selection_status'] == 'trial'
  assert decision['selection_reason'] == 'TRIAL_STATIONARY_APPROACH_CANDIDATE'
  assert decision['motion']['model_lead_or_path_used'] is False
  assert decision['stationary_tracking']['approach_requalification'] is True


@pytest.mark.parametrize('failure', ['pose_missing', 'pose_invalid', 'pose_nan', 'pose_std', 'sensor_reset',
                                    'inputs', 'calibration', 'rotation', 'reverse', 'stale'])
def test_stationary_reference_requires_continuous_valid_pose_and_motion(failure):
  sm, est, _ = stopped_state()
  t = NOW+3_100_000_000
  if failure == 'pose_missing': del sm['deviceMotion'].orientationNED
  if failure == 'pose_invalid': sm['deviceMotion'].orientationNED.valid = False
  if failure == 'pose_nan': sm['deviceMotion'].orientationNED.z = math.nan
  if failure == 'pose_std': sm['deviceMotion'].orientationNED.zStd = 0.
  if failure == 'sensor_reset': sm['deviceMotion'].timestamp = 1
  if failure == 'inputs': sm['deviceMotion'].sensorsOK = False
  if failure == 'calibration': sm['extrinsicsCalibration'].calStatus = 'uncalibrated'
  if failure == 'rotation': sm['deviceMotion'].angularVelocityDevice.z = .021
  if failure == 'reverse': sm['carState'].gearShifter = 'reverse'
  for service in sm.logMonoTime: sm.logMonoTime[service] = t
  if failure != 'sensor_reset': sm['deviceMotion'].timestamp = t
  if failure == 'stale': sm.logMonoTime['carState'] -= MOTION_AGE_NS+1
  assert est.update(sm, t).stopped_approach is None


def test_startup_stopped_does_not_invent_an_approach_reference():
  sm, _ = state()
  est = MotionEstimator()
  for i in range(40):
    m = advance(sm, est, NOW+i*100_000_000)
    assert m.stopped_approach is None
  t = sm.logMonoTime['carState']
  assert select_motion_target((Target(t, 7., 0., 0., slot=4),), m, t, lifecycles=(lifecycle(),))[0] is None


def test_pose_failure_cannot_reanchor_from_the_same_old_motion():
  sm, est = state()
  advance(sm, est, NOW+100_000_000)
  sm['deviceMotion'].orientationNED.valid = False
  assert advance(sm, est, NOW+200_000_000).stopped_approach is None
  sm['deviceMotion'].orientationNED.valid = True
  assert advance(sm, est, NOW+300_000_000).stopped_approach is None
  advance(sm, est, NOW+400_000_000, speed=10.)
  assert advance(sm, est, NOW+500_000_000).stopped_approach is not None


def test_real_travel_discards_ego_reference_and_repeated_pose_does_not_accumulate_it():
  sm, est = state()
  m = advance(sm, est, NOW+100_000_000, speed=.05)
  sm['carState'].vEgo = .9
  for _ in range(50):
    m = est.update(sm, NOW+100_000_000)
  assert m.stopped_approach.travelled_m == 0.
  for i in range(2, 8):
    m = advance(sm, est, NOW+i*100_000_000, speed=.9)
  assert m.stopped_approach is None
  # A quiet stop after distinct NEW creep measurements may establish another
  # reference. It must not resurrect the original NOW moving observation.
  reference = advance(sm, est, NOW+800_000_000).stopped_approach
  assert reference is not None and reference.moving_ns == NOW+700_000_000
  assert reference.travelled_m == 0.


def test_fused_pose_heading_wrap_is_left_positive_with_pose_uncertainty_preserved():
  sm, est = state()
  sm['deviceMotion'].orientationNED.z = math.pi-.001
  advance(sm, est, NOW+100_000_000)
  sm['deviceMotion'].orientationNED.z = -math.pi+.001
  m = advance(sm, est, NOW+200_000_000)
  assert m.stopped_approach.heading_change == pytest.approx(-.002)
  assert m.stopped_approach.heading_error > 4*.15  # roll/pitch contributions are included too.


@pytest.mark.parametrize('failure', ['jump', 'uncertain'])
def test_pose_reset_or_unknown_forward_direction_discards_reacquisition_reference(failure):
  sm, est, _ = stopped_state()
  if failure == 'jump': sm['deviceMotion'].orientationNED.z += math.pi
  if failure == 'uncertain': sm['deviceMotion'].orientationNED.zStd = 1.
  assert advance(sm, est, NOW+3_100_000_000).stopped_approach is None


def test_accepted_target_uses_its_display_deadline_not_the_assembly_deadline():
  track = StationaryTrack()
  target = Target(NOW, 7.4, .25, 0., slot=4, valid_until_ns=NOW+430_000_000)
  select_motion_target((target,), motion(), NOW, stationary=track, lifecycles=(lifecycle(),))
  t = NOW+243_590_011
  stop = Motion(time_ns=t, car_ns=t, standstill=True, reason='STOPPED_WITHOUT_RECENT_HEADING')
  assert select_motion_target((target,), stop, t, stationary=track, lifecycles=(lifecycle(),))[0] is target
  t = NOW+430_000_001
  stop = replace(stop, time_ns=t, car_ns=t)
  assert select_motion_target((target,), stop, t, stationary=track, lifecycles=(lifecycle(),))[0] is None
  assert track.last_failure['valid_until_ns'] == target.valid_until_ns


@pytest.mark.parametrize('failure', ['expired', 'future', 'unstable', 'reinitialized', 'nonconsecutive', 'motion_old', 'reference_old', 'nan'])
def test_reacquisition_never_uses_expired_partial_or_invalid_observations(failure):
  _, _, m = stopped_state()
  t = m.time_ns
  target = Target(t, 7.2, .375, 0., slot=4, valid_until_ns=t+400_000_000)
  life = lifecycle()
  if failure == 'expired': target = target._replace(valid_until_ns=t-1)
  if failure == 'future': target = target._replace(time_ns=t+1)
  if failure == 'unstable': target = target._replace(stable=False)
  if failure == 'reinitialized': life = lifecycle(reinitialized=True)
  if failure == 'nonconsecutive': life = lifecycle(consecutive_publication=False)
  if failure == 'motion_old': m = replace(m, car_ns=t-MOTION_AGE_NS-1)
  if failure == 'reference_old': m = replace(m, stopped_approach=replace(m.stopped_approach, sensor_ns=t-MOTION_AGE_NS-1))
  if failure == 'nan': m = replace(m, stopped_approach=replace(m.stopped_approach, curvature=math.nan))
  assert select_motion_target((target,), m, t, lifecycles=(life,))[0] is None


def test_new_generation_requires_new_normal_scan_emphasis_and_checks_ambiguity():
  _, _, m = stopped_state()
  t = m.time_ns
  target = Target(t, 7.2, .375, 0., slot=4, valid_until_ns=t+400_000_000)
  selected, _ = select_motion_target((target,), m, t, lifecycles=(lifecycle(generation=2),))
  snap = snapshot((target,), stamp=t, counter=7)
  snap = (*snap[:7], (lifecycle(generation=2),), *snap[8:])
  emphasis = EmphasisTracker()
  assert emphasis.update(selected, snap, t) is None
  later = target._replace(time_ns=t+100_000_000)
  next_snap = snapshot((later,), stamp=t+100_000_000, counter=8)
  next_snap = (*next_snap[:7], (lifecycle(generation=2, publication_counter_u8=2),), *next_snap[8:])
  assert emphasis.update(later, next_snap, t+100_000_000) is later
  other = target._replace(slot=5, distance=7.3)
  decision = {}
  assert select_motion_target((target, other), m, t, lifecycles=(lifecycle(), lifecycle(slot=5)), decision=decision)[0] is None
  assert decision['selection_reason'] == 'ORDER_INTERVAL_AMBIGUITY'


def test_stationary_reference_is_not_an_unconditional_straight_corridor():
  _, _, m = stopped_state()
  ref = replace(m.stopped_approach, curvature=.02, curvature_error=.0001, heading_error=.001)
  m = replace(m, stopped_approach=ref)
  t = m.time_ns
  x = 10.; y = .02*x*x/(1+math.sqrt(1-(.02*x)**2))
  turning = Target(t, x, y, 0., slot=4)
  outside = turning._replace(slot=5, lateral=y-3.)
  assert select_motion_target((outside, turning), m, t, lifecycles=(lifecycle(), lifecycle(slot=5)))[0] is turning
  assert usable_approach(ref, t, max_age_ns=MOTION_AGE_NS, position_budget_m=BASE_POSITION_UNCERTAINTY_M)


def test_stationary_reference_crosses_the_real_private_process_boundary():
  import threading
  import time
  from openpilot.cereal import messaging
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.selfdrive.ui.landrover.marker_process import MarkerProcess
  from openpilot.selfdrive.ui.landrover.marker_receiver import IPC_VERSION
  with OpenpilotPrefix():
    services = ['carState', 'deviceMotion', 'extrinsicsCalibration']
    pm, observer, stop = messaging.PubMaster(services), MarkerProcess(), threading.Event()
    moving_seen = False
    start_stopped = None
    try:
      deadline = time.monotonic()+8.
      while time.monotonic() < deadline:
        now = time.monotonic_ns()
        for service in services:
          msg = messaging.new_message(service, valid=True)
          msg.logMonoTime = now
          if service == 'carState':
            car = msg.carState
            car.vEgo, car.gearShifter, car.standstill = (0. if moving_seen else 10.), 'drive', moving_seen
          elif service == 'deviceMotion':
            device = msg.deviceMotion
            device.timestamp = now
            device.inputsOK = device.sensorsOK = device.posenetOK = True
            angular = device.angularVelocityDevice
            angular.valid = True
            angular.xStd = angular.yStd = angular.zStd = .001
            pose = device.orientationNED
            pose.valid = True
            pose.xStd = pose.yStd = .01
            pose.zStd = .15
          else:
            msg.extrinsicsCalibration.calStatus = 'calibrated'
            msg.extrinsicsCalibration.rpyCalib = [0., 0., 0.]
          pm.send(service, msg)
        packet = observer.poll(stop)
        if packet is not None:
          assert packet[0] == IPC_VERSION
          motion0 = packet[3]
          if not moving_seen and motion0.reason is None:
            moving_seen = True
            start_stopped = time.monotonic()
          if (moving_seen and time.monotonic()-start_stopped > 2.1
              and motion0.reason == 'STOPPED_WITHOUT_RECENT_HEADING'):
            assert motion0.stopped_approach is not None
            assert motion0.record()['stopped_approach']['travelled_m'] == 0.
            return
        time.sleep(.02)
      pytest.fail('No current stationary approach received from the actual child')
    finally:
      observer.close()
      del pm
