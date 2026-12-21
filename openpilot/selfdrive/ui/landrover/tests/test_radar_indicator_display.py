"""Read-only indicator policy; input quality and publication boundaries remain."""

from dataclasses import replace
import copy
import json
import pickle
import socket
import time
import threading

import pytest

from openpilot.common.prefix import OpenpilotPrefix
from openpilot.cereal import messaging
from openpilot.selfdrive.ui.landrover import marker_receiver
from openpilot.selfdrive.ui.landrover.marker_process import MarkerProcess
from openpilot.selfdrive.ui.landrover.radar_motion import (
  Motion,
  MotionEstimator,
  select_motion_target,
  MOTION_SELECTION_REVISION,
  MOTION_AGE_NS,
)
from openpilot.selfdrive.ui.landrover.tests.test_radar_motion import inputs, NOW
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene
from openpilot.selfdrive.ui.tests.test_defender_radar_lifecycle import scan_frames, tracked_scan, START, PERIOD, SLOT
from openpilot.selfdrive.ui.onroad.defender_radar import Target

scene = marker_scene


@pytest.mark.parametrize('left,right', [(True, False), (False, True), (True, True), (False, False)])
def test_indicator_metadata_does_not_invalidate_measured_motion_or_change_input(left, right):
  sm = inputs(leftBlinker=left, rightBlinker=right)
  original = copy.deepcopy(vars(sm['carState']))
  value = MotionEstimator().update(sm, NOW)
  assert value.reason is None and value.yaw == pytest.approx(0.04)
  assert value.curvature == pytest.approx(0.002)
  assert value.left_blinker is left and value.right_blinker is right
  assert vars(sm['carState']) == original
  target = Target(NOW, 20.0, 0.4, 0.0, slot=4)
  decision = {}
  assert select_motion_target((target,), value, NOW, decision=decision)[0] is target
  assert decision['motion']['left_blinker'] is left
  assert decision['motion']['right_blinker'] is right
  assert decision['motion']['revision'] == MOTION_SELECTION_REVISION == 13
  json.dumps(decision, allow_nan=False)


@pytest.mark.parametrize('bad', ['stale', 'future', 'invalid', 'nan', 'calibration', 'reverse', 'expiry', 'ambiguous'])
def test_indicators_do_not_bypass_existing_guards(bad):
  sm = inputs(leftBlinker=True, rightBlinker=True)
  if bad == 'stale':
    sm.logMonoTime['carState'] -= MOTION_AGE_NS + 1
  if bad == 'future':
    sm.logMonoTime['carState'] += 1
  if bad == 'invalid':
    sm['deviceMotion'].sensorsOK = False
  if bad == 'nan':
    sm['deviceMotion'].angularVelocityDevice.z = float('nan')
  if bad == 'calibration':
    sm['extrinsicsCalibration'].calStatus = 'uncalibrated'
  if bad == 'reverse':
    sm['carState'].gearShifter = 'reverse'
  motion = MotionEstimator().update(sm, NOW)
  target = Target(NOW, 20.0, 0.4, 0.0, slot=4)
  targets = (target,)
  if bad == 'expiry':
    targets = (target._replace(valid_until_ns=NOW - 1),)
  if bad == 'ambiguous':
    targets += (target._replace(slot=5, distance=20.1),)
  assert select_motion_target(targets, motion, NOW)[0] is None
  if bad in ('stale', 'future'):
    assert motion.left_blinker is motion.right_blinker is None


def test_unknown_and_legacy_invalid_motion_are_not_reinterpreted_as_fresh():
  assert Motion().record()['left_blinker'] is None
  assert Motion().record()['right_blinker'] is None
  value = Motion(time_ns=NOW, car_ns=NOW, left_blinker=True, reason='TURN_OR_LANE_CHANGE')
  target = Target(NOW, 20.0, 0.0, 0.0, slot=4)
  assert select_motion_target((target,), value, NOW)[0] is None
  assert value.record()['speed'] is None and value.record()['yaw'] is None


def test_previous_private_ipc_policy_version_is_rejected():
  left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
  try:
    left.send(pickle.dumps((1, NOW, None, Motion(), {}, {})))
    with pytest.raises(ValueError, match='Unsupported marker IPC'):
      marker_receiver.receive_latest(right)
  finally:
    left.close()
    right.close()


def test_indicator_on_off_does_not_discard_heading_but_stop_limits_remain():
  sm = inputs(vEgo=10.0)
  estimator = MotionEstimator()
  for offset, left, right in ((0, False, False), (100_000_000, True, False), (200_000_000, False, True), (300_000_000, False, False)):
    for service in sm.logMonoTime:
      sm.logMonoTime[service] = NOW + offset
    sm['deviceMotion'].timestamp = NOW + offset - 1_000_000
    sm['carState'].leftBlinker, sm['carState'].rightBlinker = left, right
    assert estimator.update(sm, NOW + offset).reason is None
  sm['carState'].vEgo, sm['carState'].standstill = 0.0, True
  sm['carState'].leftBlinker = True
  sm['deviceMotion'].angularVelocityDevice.z = 0.0
  for offset, reason in ((1_000_000_000, None), (3_000_000_000, 'STOPPED_WITHOUT_RECENT_HEADING')):
    for service in sm.logMonoTime:
      sm.logMonoTime[service] = NOW + offset
    sm['deviceMotion'].timestamp = NOW + offset - 1_000_000
    assert estimator.update(sm, NOW + offset).reason == reason


def test_genuine_motion_errors_still_discard_heading_after_indicator():
  sm = inputs(leftBlinker=True)
  estimator = MotionEstimator()
  assert estimator.update(sm, NOW).reason is None
  sm.valid['deviceMotion'] = False
  assert estimator.update(sm, NOW).reason == 'INVALID_MOTION_INPUT'
  sm.valid['deviceMotion'] = True
  sm['carState'].vEgo, sm['carState'].standstill = 0.0, True
  sm['deviceMotion'].angularVelocityDevice.z = 0.0
  assert estimator.update(sm, NOW).reason == 'STOPPED_WITHOUT_RECENT_HEADING'


def test_indicator_candidate_draw_retains_projection_warning_and_source_guards(scene):
  motion = replace(scene.widget._motion, left_blinker=True, right_blinker=False)
  scene.widget._motion = motion
  scene.widget.draw(scene.rect, scene.renderer, scene.sm)
  assert scene.widget._markers[1] is scene.target
  record = scene.widget._journal_pending
  assert record[3]['decision']['motion']['left_blinker'] is True
  radar = next(i for i in record[1][0][8] if i.role == 'radar')
  assert radar.triangle.drawn
  assert radar.target is scene.target and radar.source.receipt.member2_ns == scene.target.time_ns
  scene.widget.projection_gate_reason = 'CALIBRATION_UNAVAILABLE'
  scene.widget.draw(scene.rect, scene.renderer, scene.sm)
  radar = next(i for i in scene.widget._render_pending[1][0][8] if i.role == 'radar')
  assert not radar.triangle.drawn and radar.triangle.reason == 'CALIBRATION_UNAVAILABLE'
  scene.widget.suppress('ALERT_PRIORITY')
  assert not scene.widget._render_pending[1][0][8]


def test_missing_unrelated_member5_cannot_publish_a_partial_scan_with_indicators():
  # 003f/32: another slot's missing M5 is not permission to promote partial data.
  scans = tracked_scan()
  missing = scans.decoder.layout.slots[13][5]
  partial = [f for f in scan_frames(scans, 3) if f.address != missing]
  scans.update(START + 3 * PERIOD, partial)
  previous = scans.snapshot()
  scans.update(START + 4 * PERIOD, scan_frames(scans, 4))
  assert scans.decoder.last_result.reason == 'MISSING_MEMBERS'
  assert scans.decoder.last_result.slot is None  # Missing-member diagnostic is scan-wide.
  assert scans.publication == previous[3] and scans.targets == previous[0]
  assert scans.receipts[SLOT] == previous[1][SLOT]
  sm = inputs(leftBlinker=True)
  motion = MotionEstimator().update(sm, NOW)
  deadline = scans.targets[0].valid_until_ns
  scans.expire_display(deadline + 1)
  assert select_motion_target(scans.targets, motion, NOW)[0] is None


def test_scan_rejection_is_journaled_separately_from_last_complete_publication(scene):
  from opendbc.car.landrover.radar_interface import ScanResult
  from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record

  rejected = ScanResult('incomplete', 'MISSING_MEMBERS', 8, NOW - 10, 0, NOW, NOW, 'next_header')
  snapshot = scene.widget._snapshot
  scene.widget._snapshot = (*snapshot[:4], rejected, *snapshot[5:])
  scene.widget.draw(scene.rect, scene.renderer, scene.sm)
  observed = bounded_record(scene.widget._journal_pending)['context']['receiver_observation']
  assert observed['last_scan_result']['reason'] == 'MISSING_MEMBERS'
  assert observed['last_scan_result']['slot'] is None
  assert observed['publication']['state'] == 'complete'
  assert scene.widget._markers[1] is scene.target


def test_native_child_observes_real_indicator_fields_and_motion_policy():
  services = ['carState', 'deviceMotion', 'extrinsicsCalibration']
  with OpenpilotPrefix():
    publisher, observer, stop = messaging.PubMaster(services), MarkerProcess(), threading.Event()
    try:
      end = time.monotonic() + 8.0
      first = None
      while time.monotonic() < end and first is None:
        first = observer.poll(stop)
      assert first is not None and first[0] == marker_receiver.IPC_VERSION == 17
      value = None
      for _ in range(20):
        now = time.monotonic_ns()
        for service in services:
          msg = messaging.new_message(service, valid=True)
          msg.logMonoTime = now
          if service == 'carState':
            car = msg.carState
            car.vEgo, car.yawRate, car.gearShifter = 20.0, 0.04, 'drive'
            car.leftBlinker = car.rightBlinker = True
          elif service == 'deviceMotion':
            device = msg.deviceMotion
            device.timestamp = now - 1_000_000
            device.inputsOK = device.sensorsOK = device.posenetOK = True
            angular = device.angularVelocityDevice
            angular.valid, angular.z = True, -0.04
            angular.xStd = angular.yStd = angular.zStd = 0.001
          else:
            msg.extrinsicsCalibration.calStatus = 'calibrated'
            msg.extrinsicsCalibration.rpyCalib = [0.0, 0.0, 0.0]
          publisher.send(service, msg)
        for _ in range(4):
          value = observer.poll(stop)
          if value is not None and value[3].reason is None:
            break
        if value is not None and value[3].reason is None:
          break
      assert value is not None and value[3].reason is None
      assert value[3].left_blinker is value[3].right_blinker is True
      assert value[3].record()['revision'] == MOTION_SELECTION_REVISION == 13
      assert value[3].yaw == pytest.approx(0.04)
      assert value[5]['ipc_version'] == marker_receiver.IPC_VERSION == 17
    finally:
      stop.set()
      observer.close()
