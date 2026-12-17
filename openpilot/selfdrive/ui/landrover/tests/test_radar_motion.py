from types import SimpleNamespace as NS

import math
import pytest

from openpilot.selfdrive.ui.landrover.radar_motion import Motion, MotionEstimator, select_motion_target, MOTION_AGE_NS
from openpilot.selfdrive.ui.onroad.defender_radar import Target

NOW = 10_000_000_000


def motion(**kw):
  return Motion(time_ns=NOW, car_ns=NOW, sensor_ns=NOW-10_000_000, speed=20.,
                yaw=0., curvature=0., curvature_error=.0001, reason=None, **kw)


def inputs(**kw):
  car = NS(vEgo=20., yawRate=.04, standstill=False, gearShifter='drive', leftBlinker=False, rightBlinker=False)
  angular = NS(x=0., y=0., z=-.04, xStd=.001, yStd=.001, zStd=.001, valid=True)
  device = NS(timestamp=NOW-1_000_000, inputsOK=True, sensorsOK=True, posenetOK=True, angularVelocityDevice=angular)
  cal = NS(calStatus='calibrated', rpyCalib=[0., 0., 0.])
  class SM(dict):
    valid = dict.fromkeys(('carState', 'deviceMotion', 'extrinsicsCalibration'), True)
    logMonoTime = dict.fromkeys(valid, NOW)
  sm = SM(carState=car, deviceMotion=device, extrinsicsCalibration=cal)
  for key, value in kw.items():
    setattr(car, key, value)
  return sm


@pytest.mark.parametrize('sign', [-1, 1])
def test_curved_motion_corridor_uses_position_and_not_model_numbers(sign):
  m = Motion(time_ns=NOW, car_ns=NOW, speed=20., yaw=sign*.1, curvature=sign*.005,
             curvature_error=.0001, reason=None)
  center = sign*.005*20**2/(1+math.sqrt(1-(.005*20)**2))
  ahead = Target(NOW, 20., center, 0., slot=1)
  adjoining = Target(NOW, 17., center+sign*3.5, 0., slot=2)
  audit = {}
  assert select_motion_target((adjoining, ahead), m, NOW, audit=audit) == (ahead, False)
  assert audit['selection_source'] == 'vehicle_motion_corridor'
  assert audit['motion']['model_lead_or_path_used'] is False
  assert audit['pairing_reason'] == 'INDEPENDENT_SELECTION_NO_MODEL_PAIRING'


def test_uncertainty_ambiguity_and_unsupported_distance_do_not_promote():
  t = Target(NOW, 30., 0., 0., slot=1)
  near = t._replace(distance=28., slot=2)
  assert select_motion_target((t, near), motion(), NOW)[0] is None
  assert select_motion_target((t._replace(stable=False),), motion(), NOW)[0] is None
  uncertain = Motion(time_ns=NOW, car_ns=NOW, speed=20., curvature_error=.01, reason=None)
  audit = {}
  assert select_motion_target((t,), uncertain, NOW, audit=audit)[0] is None
  assert audit['candidates'][0]['reason'] == 'MOTION_UNCERTAIN'
  far = t._replace(distance=65.)
  assert select_motion_target((far,), motion(), NOW)[0] is far


def test_lifetime_and_stale_motion_are_never_extended_by_candidate_selection():
  t = Target(NOW, 20., 0., 0., slot=1, valid_until_ns=NOW+1)
  assert select_motion_target((t,), motion(), NOW+2)[0] is None
  assert select_motion_target((t._replace(time_ns=NOW+1),), motion(), NOW)[0] is None
  assert select_motion_target((t,), motion(), NOW+MOTION_AGE_NS+1)[0] is None
  assert select_motion_target((t,), Motion(), NOW)[0] is None


def test_estimator_reuses_vehicle_frame_transform_and_does_not_double_count_yaw():
  sm = inputs()
  original = sm['carState'].yawRate
  estimate = MotionEstimator().update(sm, NOW)
  assert estimate.reason is None
  assert estimate.yaw == pytest.approx(.04)
  assert estimate.curvature == pytest.approx(.002)
  assert estimate.curvature_error == pytest.approx(.0001)
  assert sm['carState'].yawRate == original
  sm['carState'].yawRate = .1
  assert MotionEstimator().update(sm, NOW).curvature_error == pytest.approx(.003)


@pytest.mark.parametrize('case', ['stale', 'future', 'sensor_future', 'uncalibrated', 'invalid', 'std', 'nan', 'reverse', 'blinker'])
def test_bad_context_rejects_without_stale_fallback(case):
  sm = inputs()
  if case == 'stale': sm.logMonoTime['carState'] -= MOTION_AGE_NS+1
  if case == 'future': sm.logMonoTime['carState'] += 1
  if case == 'sensor_future': sm['deviceMotion'].timestamp = NOW+1
  if case == 'uncalibrated': sm['extrinsicsCalibration'].calStatus = 'uncalibrated'
  if case == 'invalid': sm['deviceMotion'].sensorsOK = False
  if case == 'std': sm['deviceMotion'].angularVelocityDevice.zStd = -1.
  if case == 'nan': sm['carState'].yawRate = float('nan')
  if case == 'reverse': sm['carState'].gearShifter = 'reverse'
  if case == 'blinker': sm['carState'].leftBlinker = True
  assert MotionEstimator().update(sm, NOW).reason is not None


def test_standstill_uses_only_recent_heading_and_invalid_recovery_never_reuses_it():
  sm = inputs(vEgo=10.)
  est = MotionEstimator()
  assert est.update(sm, NOW).reason is None
  sm['carState'].vEgo = 0.; sm['carState'].standstill = True
  sm['deviceMotion'].angularVelocityDevice.z = 0.
  for key in sm.logMonoTime: sm.logMonoTime[key] = NOW+1_000_000_000
  sm['deviceMotion'].timestamp = NOW+999_000_000
  stop = est.update(sm, NOW+1_000_000_000)
  assert stop.reason is None and stop.standstill and stop.curvature == pytest.approx(.004)
  for key in sm.logMonoTime: sm.logMonoTime[key] = NOW+3_000_000_000
  sm['deviceMotion'].timestamp = NOW+2_999_000_000
  assert est.update(sm, NOW+3_000_000_000).reason == 'STOPPED_WITHOUT_RECENT_HEADING'
  sm.valid['carState'] = False
  assert est.update(sm, NOW+3_000_000_000).reason
  sm.valid['carState'] = True
  assert est.update(sm, NOW+3_000_000_000).reason == 'STOPPED_WITHOUT_RECENT_HEADING'


def test_original_radar_values_and_timestamp_are_preserved_under_motion_alignment():
  t = Target(NOW-100_000_000, 20., .1, -1., slot=3)
  original = tuple(t)
  assert select_motion_target((t,), motion(), NOW)[0] is t
  assert tuple(t) == original


def test_real_private_ipc_named_measurements_reach_receiver_adapter():
  import time
  from openpilot.cereal import messaging
  from openpilot.common.prefix import OpenpilotPrefix
  services = ['carState', 'deviceMotion', 'extrinsicsCalibration']
  with OpenpilotPrefix():
    pm, sm = messaging.PubMaster(services), messaging.SubMaster(services)
    for service in services:
      now = time.monotonic_ns()
      msg = messaging.new_message(service, valid=True)
      msg.logMonoTime = now
      if service == 'carState':
        msg.carState.vEgo = 20.; msg.carState.yawRate = .04; msg.carState.gearShifter = 'drive'
      elif service == 'deviceMotion':
        m = msg.deviceMotion
        m.timestamp = now-1_000_000
        m.inputsOK = m.sensorsOK = m.posenetOK = True
        a = m.angularVelocityDevice
        a.valid = True; a.z = -.04; a.xStd = a.yStd = a.zStd = .001
      else:
        msg.extrinsicsCalibration.calStatus = 'calibrated'
        msg.extrinsicsCalibration.rpyCalib = [0., 0., 0.]
      pm.send(service, msg)
    for _ in range(10):
      sm.update(10)
      if all(sm.valid.values()):
        break
    estimate = MotionEstimator().update(sm, time.monotonic_ns())
    assert estimate.reason is None
    assert estimate.curvature == pytest.approx(.002)
    assert estimate.sensor_ns <= estimate.time_ns
    del sm, pm
