"""Latest draw handoff, receiver-owned scan evidence and provisional boundary tracks."""
from dataclasses import replace
import socket
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from openpilot.selfdrive.ui.landrover import marker_receiver as receiver
from openpilot.selfdrive.ui.landrover.marker_process import MarkerProcess
from openpilot.selfdrive.ui.landrover.marker_stability import EmphasisTracker
from openpilot.selfdrive.ui.landrover.radar_motion import Motion, select_motion_target, MOTION_AGE_NS
from openpilot.selfdrive.ui.landrover.tests.test_marker_stability import observation, NOW, PERIOD
from openpilot.selfdrive.ui.tests.test_defender_radar_lifecycle import scan_frames, START
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene

scene = marker_scene


def evidence(tracker):
  keys = ('key', 'publication', 'count', 'first_eligible_ns', 'first_eligible_closed_ns',
          'first_emphasized_ns', 'confirmation_delay_ns', 'candidate_slot', 'reason')
  return {'revision': 2, 'source': 'normal_accepted_receiver_scans', **{k: tracker.report.get(k) for k in keys}}


def test_draw_can_receive_latest_while_reporting_worker_has_not_polled():
  left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
  observer = MarkerProcess()
  observer.channel = right
  try:
    packet = (receiver.IPC_VERSION, NOW, (), Motion(), {}, {})
    assert receiver.send_snapshot(left, packet, receiver.Counter())
    observer._receive_lock.acquire()
    start = time.monotonic()
    assert observer.receive_nowait() is None
    assert time.monotonic()-start < .1
    observer._receive_lock.release()
    assert observer.receive_nowait() == packet
    saved, stamp = observer.observation
    assert saved == packet and stamp > 0
    assert observer.receive_nowait() is None and observer.observation == (saved, stamp)
  finally:
    left.close()
    observer.close()


def test_draw_receive_error_does_not_wait_for_child_cleanup_or_keep_old_packet():
  left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
  observer = MarkerProcess()
  observer.channel = right
  observer.observation = ((receiver.IPC_VERSION, NOW, (), Motion(), {}, {}), NOW)
  left.close()
  assert observer.receive_nowait() is None
  assert observer.observation == (None, 0)
  assert observer.receive_error is not None
  observer.close()


def test_invalid_ipc_pickle_does_not_escape_into_draw():
  left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
  observer = MarkerProcess()
  observer.channel = right
  try:
    left.send(b'invalid pickle')
    assert observer.receive_nowait() is None
    assert isinstance(observer.receive_error, ValueError)
    assert observer.observation == (None, 0)
  finally:
    left.close()
    observer.close()


def test_draw_uses_atomic_latest_snapshot_not_old_diagnostic_thread_cache(scene):
  w = scene.widget
  snap, motion = w._snapshot, w._motion
  assert w._emphasis.update(scene.target, snap, NOW) is scene.target
  qualified = evidence(w._emphasis)
  packet = (receiver.IPC_VERSION, scene.sm.logMonoTime['radarState'], (*snap, qualified), motion, {}, {})
  observer = NS(receive_nowait=Mock(return_value=None), observation=(packet, scene.sm.logMonoTime['radarState']), restarts=0)
  w._snapshot = None
  w._targets = ()
  w._motion = replace(motion, time_ns=1, car_ns=1)
  w._observer = observer
  w.draw(scene.rect, scene.renderer, scene.sm)
  assert w._calculated_candidate == scene.target
  assert w._highlighted == scene.target
  context = w._journal_pending[2]
  assert context['receiver_observation']['observation_matches_draw']
  assert context['receiver_process']['handoff'] == 'latest_at_draw'
  w.projection_gate_reason = 'CALIBRATION_UNAVAILABLE'
  w.draw(scene.rect, scene.renderer, scene.sm)
  assert w._highlighted is None
  w.projection_gate_reason = None
  w.draw(scene.rect, scene.renderer, scene.sm)
  assert w._highlighted == scene.target
  observer.observation = (None, 0)
  w.draw(scene.rect, scene.renderer, scene.sm)
  assert w._calculated_candidate is None and w._highlighted is None


def test_real_acceptance_survives_ui_snapshot_coalescing_but_not_reinitialization(monkeypatch):
  core = receiver.OrderedReceiver(epoch=(17, START))
  stamp = [START]
  monkeypatch.setattr(receiver.time, 'monotonic_ns', lambda: stamp[0])
  snapshots = []
  for i in range(6):
    stamp[0] = START+i*PERIOD
    core.set_motion(Motion(time_ns=stamp[0], car_ns=stamp[0], speed=20., curvature_error=.00001, reason=None))
    frames = scan_frames(core.decoder, i)
    msg = NS(logMonoTime=stamp[0], valid=True, can=[NS(address=a, dat=d, src=b) for a, d, b in frames])
    core.consume(msg, stamp[0])
    snapshots.append((*core.snapshot(stamp[0]), (*core.epoch, 0), core.qualification()))
  # Scans 2 and 3 qualified even though the UI only sees 1 and 4.
  first, last = snapshots[2], snapshots[5]
  ui = EmphasisTracker()
  assert ui.update(first[0][0], first, START+2*PERIOD, evidence=first[10]) is None
  target = last[0][0]
  old_ui = EmphasisTracker()
  old_ui.update(first[0][0], first, START+2*PERIOD)
  assert old_ui.update(target, last, stamp[0]) is None
  assert ui.update(target, last, stamp[0], evidence=last[10]) is target
  assert ui.count == 2 and core.counts['qualified_scans'] == 5
  for _ in range(10):
    assert ui.update(target, last, stamp[0], evidence=last[10]) is target
    assert ui.count == 2
  reused = (*last[:7], tuple(l._replace(generation=l.generation+1) for l in last[7]), *last[8:])
  assert ui.update(target, reused, stamp[0], evidence=last[10]) is None
  assert ui.report['reason'] == 'ACCEPTED_CANDIDATE_MISMATCH'
  core.set_motion(Motion(time_ns=stamp[0], reason='INVALID_MOTION_INPUT'))
  assert core.qualification()['count'] == 0


@pytest.mark.parametrize('bad', ['revision', 'source', 'count', 'key', 'publication', 'first_eligible_ns'])
def test_wrong_accepted_evidence_never_restores_emphasis(bad):
  receiver_tracker, ui = EmphasisTracker(), EmphasisTracker()
  t, snap = observation()
  receiver_tracker.update(t, snap, NOW)
  t, snap = observation(NOW+PERIOD, 7)
  receiver_tracker.update(t, snap, NOW+PERIOD)
  proof = evidence(receiver_tracker)
  proof[bad] = {'revision': 1, 'source': 'draw_count', 'count': 99, 'key': (), 'publication': (),
                'first_eligible_ns': NOW+PERIOD+1}[bad]
  assert ui.update(t, snap, NOW+PERIOD, evidence=proof) is None


def test_malformed_accepted_evidence_is_hidden_without_raising():
  t, snap = observation()
  assert EmphasisTracker().update(t, snap, NOW, evidence=()) is None


def test_live_receiver_counts_accepted_scans_while_ui_delivery_is_coalesced():
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.cereal import messaging
  from openpilot.selfdrive.ui.onroad.defender_radar import RadarMarkerScans
  import threading

  with OpenpilotPrefix():
    services = ['can', 'carState', 'deviceMotion', 'extrinsicsCalibration']
    publisher, observer, stop = messaging.PubMaster(services), MarkerProcess(), threading.Event()
    layout = RadarMarkerScans()
    result = None
    try:
      end = time.monotonic()+8.
      while time.monotonic()<end and observer.latest is None:
        observer.poll(stop)
      assert observer.latest is not None
      for i in range(40):
        now = time.monotonic_ns()
        for service in services[1:]:
          msg = messaging.new_message(service, valid=True)
          msg.logMonoTime = now
          if service == 'carState':
            msg.carState.vEgo, msg.carState.yawRate, msg.carState.gearShifter = 20., 0., 'drive'
          elif service == 'deviceMotion':
            device = msg.deviceMotion
            device.timestamp = now
            device.inputsOK = device.sensorsOK = device.posenetOK = True
            device.angularVelocityDevice.valid = True
            device.angularVelocityDevice.xStd = device.angularVelocityDevice.yStd = device.angularVelocityDevice.zStd = .001
          else:
            msg.extrinsicsCalibration.calStatus = 'calibrated'
            msg.extrinsicsCalibration.rpyCalib = [0., 0., 0.]
          publisher.send(service, msg)
        frames = scan_frames(layout, i)
        msg = messaging.new_message('can', len(frames), valid=True)
        msg.logMonoTime = now
        for f, (address, data, bus) in zip(msg.can, frames):
          f.address, f.dat, f.src = address, data, bus
        publisher.send('can', msg)
        # Deliberately omit most UI handoffs; raw CAN still reaches the child.
        if i % 6 == 0:
          observer.receive_nowait()
          if observer.latest[2][10]['count'] == 2:
            result = observer.latest
        time.sleep(.03)
      assert result is not None
      snap, motion, report = result[2], result[3], result[5]
      assert snap[10]['source'] == 'normal_accepted_observations_current_path' and report['qualified_scans'] >= 3
      assert snap[10]['key'][0] == snap[9] and snap[9][0] == report['pid']
      assert motion.reason is None
    finally:
      stop.set()
      observer.close()


def boundary_case(lateral=1.18):
  t, snap = observation(slot=4, distance=22.6, lateral=lateral)
  far, other = observation(slot=9, distance=47.6)
  life = (*snap[7], *other[7])
  continuity = ((4, t.time_ns, 1, None, 'CONTINUOUS_OBSERVATIONS', t.time_ns-PERIOD, PERIOD, 0., 0., .125, True),)
  m = Motion(time_ns=NOW, car_ns=NOW, speed=20., curvature_error=.0001, reason=None)
  return t, far, life, continuity, m


@pytest.mark.parametrize('sign', [-1, 1])
def test_boundary_track_is_a_nearer_trial_without_changing_raw_values(sign):
  near, far, life, continuity, motion = boundary_case(sign*1.18)
  raw = tuple(near)
  assert select_motion_target((far, near), motion, NOW, lifecycles=life)[0] is None
  audit = {}
  assert select_motion_target((far, near), motion, NOW, audit=audit, lifecycles=life, continuity=continuity)[0] is near
  assert audit['selection_status'] == 'trial'
  assert audit['selection_reason'] == 'TRIAL_BOUNDARY_CONTINUITY_CANDIDATE'
  assert tuple(near) == raw


@pytest.mark.parametrize('invalid', ['unstable', 'generation', 'restart', 'gap', 'lateral_jump', 'nan', 'expired', 'stale', 'too_far_out'])
def test_boundary_allowance_requires_fresh_same_generation_continuity(invalid):
  near, far, life, continuity, motion = boundary_case()
  row = list(continuity[0])
  if invalid == 'unstable':
    near = near._replace(stable=False)
  elif invalid == 'generation':
    life = (life[0]._replace(generation=2), life[1])
  elif invalid == 'restart':
    life = (life[0]._replace(reinitialized=True), life[1])
  elif invalid == 'gap':
    life = (life[0]._replace(consecutive_publication=False), life[1])
  elif invalid == 'lateral_jump':
    row[9] = .5
  elif invalid == 'nan':
    row[9] = float('nan')
  elif invalid == 'expired':
    near = near._replace(valid_until_ns=NOW-1)
  elif invalid == 'stale':
    motion = replace(motion, time_ns=NOW-MOTION_AGE_NS-1)
  else:
    near = near._replace(lateral=1.5)
  decision = {}
  selected, _ = select_motion_target((near, far), motion, NOW, decision=decision, lifecycles=life, continuity=(tuple(row),))
  assert selected is not near
  assert decision['selection_reason'] != 'TRIAL_BOUNDARY_CONTINUITY_CANDIDATE'


def test_near_overlapping_boundary_tracks_remain_ambiguous():
  near, _, life, continuity, motion = boundary_case()
  other = near._replace(distance=22.7, lateral=-1.18, slot=9)
  second = (9, other.time_ns, 1, None, 'CONTINUOUS_OBSERVATIONS', other.time_ns-PERIOD, PERIOD, 0., 0., .125, True)
  assert select_motion_target((near, other), motion, NOW, lifecycles=life, continuity=(*continuity, second))[0] is None
