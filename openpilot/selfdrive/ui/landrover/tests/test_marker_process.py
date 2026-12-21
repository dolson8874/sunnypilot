"""Read-only observer isolation, bounded IPC, recovery and geometry caching."""

from collections import Counter
import os
import socket
import threading
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.ui.landrover import marker_receiver as receiver
from openpilot.selfdrive.ui.landrover.marker_cache import ProjectionCache
from openpilot.selfdrive.ui.landrover.marker_process import MarkerProcess, BACKGROUND_AFFINITY
from openpilot.selfdrive.ui.onroad.defender_radar import RadarMarkerScans
from openpilot.selfdrive.ui.tests.test_defender_radar_lifecycle import scan_frames, START, PERIOD
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, NOW, snapshot

scene = marker_scene


def event(stamp, frames=()):
  return NS(valid=True, logMonoTime=stamp, can=[NS(address=a, dat=data, src=bus) for a, data, bus in frames])


def packet(stamp=1, snapshot=None):
  return receiver.IPC_VERSION, stamp, snapshot, None, {}, {}


def test_private_ipc_coalesces_only_snapshots_and_retains_original_receipts():
  scans = RadarMarkerScans()
  for counter in range(3):
    scans.update(START + counter * PERIOD, scan_frames(scans, counter))
  original = (*scans.snapshot(), scans.lifecycles, scans.timing())
  left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
  try:
    counts = Counter()
    for i in range(3):
      assert receiver.send_snapshot(left, packet(i, original), counts)
    latest = receiver.receive_latest(right)
    assert latest[1] == 2 and latest[2] == original
    assert [left.recv(16) for _ in range(3)] == [b'1'] * 3
    assert receiver.receive_latest(right) is None
  finally:
    left.close()
    right.close()


def test_ipc_slow_consumer_never_blocks_receiver_and_counts_drops():
  left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
  try:
    left.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8192)
    counts = Counter()
    for i in range(100):
      receiver.send_snapshot(left, packet(i, b'x' * 4000), counts)
    assert counts['snapshot_drops'] > 0 and counts['sent'] > 0
    receiver.send_snapshot(left, packet(0, b'x' * receiver.MAX_PACKET), counts)
    assert counts['oversize'] == 1
  finally:
    left.close()
    right.close()


def test_ipc_eof_and_wrong_version_fail_closed():
  import pickle

  left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
  try:
    left.send(pickle.dumps((99, 0, None, None, {}, {})))
    with pytest.raises(ValueError):
      receiver.receive_latest(right)
    left.close()
    with pytest.raises(EOFError):
      receiver.receive_latest(right)
  finally:
    left.close()
    right.close()


def test_backlog_skips_expired_observer_events_once_then_rebuilds_fresh_scan():
  core = receiver.OrderedReceiver()
  for counter in range(3):
    t = START + counter * PERIOD
    core.consume(event(t, scan_frames(core.decoder, counter)), t)
  assert core.decoder.targets
  before = dict(core.decoder.decoder.result_counts)
  for i in range(100):
    core.consume(event(START + i), START + 2_000_000_000)
  assert not core.decoder.targets and core.counts['backlog_resets'] == 1
  assert core.counts['expired_input_events'] == 100
  assert dict(core.decoder.decoder.result_counts) == before
  t = START + 3_000_000_000
  for counter in range(3):
    stamp = t + counter * PERIOD
    core.consume(event(stamp, scan_frames(core.decoder, counter)), stamp)
  assert core.decoder.targets and core.counts['stream_epoch'] == 1
  assert core.decoder.decoder.result_counts['complete'] > before['complete']


def test_ordered_event_chunks_preserve_fragmented_scan_and_idle_expiry():
  core = receiver.OrderedReceiver()
  for counter in range(3):
    stamp = START + counter * PERIOD
    frames = scan_frames(core.decoder, counter)
    for begin in range(0, len(frames), 13):
      core.consume(event(stamp, frames[begin : begin + 13]), stamp)
  assert core.decoder.decoder.result_counts['complete'] == 2
  assert core.snapshot(stamp)[0]
  assert not core.snapshot(stamp + 1_000_000_000)[0]
  assert core.counts['expired_input_events'] == 0


def test_background_mask_and_normal_scheduler_are_explicit(monkeypatch):
  setter = Mock()
  monkeypatch.setattr(os, 'sched_setscheduler', setter)
  monkeypatch.setattr(os, 'sched_setaffinity', setter)
  monkeypatch.setattr(os, 'sched_getaffinity', lambda _: {1, 3})
  monkeypatch.setattr(os, 'sched_getscheduler', lambda _: os.SCHED_OTHER)
  result = receiver.configure_background({1, 3})
  assert result['affinity'] == [1, 3] and result['scheduler'] == os.SCHED_OTHER
  assert setter.call_args_list[0].args[1] == os.SCHED_OTHER
  assert setter.call_args_list[1].args == (0, {1, 3})


def test_real_child_private_ipc_background_affinity_restart_and_stop():
  # Native local IPC only, no car/device connection or CAN transmission.
  with OpenpilotPrefix():
    observer, stop = MarkerProcess(), threading.Event()
    original_affinity = os.sched_getaffinity(0)
    os.sched_setaffinity(0, {min(original_affinity)})  # Emulate renderer inheritance.

    def wait_packet():
      end = time.monotonic() + 8.0
      while time.monotonic() < end:
        value = observer.poll(stop)
        if value is not None:
          return value
      pytest.fail('Local child IPC startup timed out')

    try:
      first = wait_packet()
      report = first[5]
      assert report['pid'] != os.getpid() and report['scheduler'] == os.SCHED_OTHER
      assert set(report['affinity']) == set(BACKGROUND_AFFINITY)
      assert os.sched_getaffinity(report['pid']) == set(BACKGROUND_AFFINITY)
      from pathlib import Path

      for task in Path(f"/proc/{report['pid']}/task").iterdir():
        assert os.sched_getaffinity(int(task.name)) == set(BACKGROUND_AFFINITY)
      time.sleep(0.2)  # UI doesn't consume; worker must keep making progress.
      wait_packet()  # acknowledge at most one old snapshot
      next_packet = wait_packet()
      assert next_packet[5].get('snapshot_coalesced', 0) > 0
      observer.process.kill()
      observer.process.wait(timeout=2.0)
      with pytest.raises(RuntimeError):
        observer.poll(stop)
      observer.retry_at = 0
      assert wait_packet()[5]['pid'] != report['pid']
      pid = observer.process.pid
      observer.close()
      with pytest.raises(ProcessLookupError):
        os.kill(pid, 0)
    finally:
      stop.set()
      observer.close()
      os.sched_setaffinity(0, original_affinity)


def test_motion_subscriber_startup_failure_keeps_can_assembly(monkeypatch):
  left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
  scans = RadarMarkerScans()
  monkeypatch.setattr(receiver, 'configure_background', lambda _: {'pid': os.getpid()})
  monkeypatch.setattr(
    receiver,
    'OrderedReceiver',
    lambda epoch=None: NS(
      counts=Counter(),
      selection_inputs=receiver.SelectionInputs(),
      consume=lambda msg, now, **kwargs: scans.update(msg.logMonoTime, msg.frames),
      snapshot=lambda now: (*scans.snapshot(), scans.lifecycles, scans.timing()),
      qualification=lambda: {},
    ),
  )
  monkeypatch.setattr(receiver.messaging, 'SubMaster', Mock(side_effect=RuntimeError('unavailable')))
  monkeypatch.setattr(receiver.messaging, 'sub_sock', lambda *a, **kw: object())
  messages = iter(NS(logMonoTime=START + i * PERIOD, frames=scan_frames(scans, i)) for i in range(4))

  def receive(_):
    msg = next(messages, None)
    if msg is None:
      right.close()
    return msg

  monkeypatch.setattr(receiver.messaging, 'recv_one', receive)
  try:
    receiver.run(left, {0})
    assert scans.decoder.result_counts['complete'] == 3
  finally:
    left.close()
    right.close()


def test_real_child_can_assembly_continues_while_parent_stops_reading():
  from openpilot.cereal import messaging

  with OpenpilotPrefix():
    observer, stop = MarkerProcess(), threading.Event()
    pm = messaging.PubMaster(['can'])  # Isolated local test namespace only.
    try:
      end = time.monotonic() + 8.0
      first = None
      while time.monotonic() < end and first is None:
        first = observer.poll(stop)
      assert first is not None
      decoder = RadarMarkerScans()
      # Don't read observer IPC during these scans; the one-credit slot fills.
      for counter in range(12):
        frames = scan_frames(decoder, counter)
        for begin in range(0, len(frames), 30):
          batch = frames[begin : begin + 30]
          msg = messaging.new_message('can', len(batch))
          msg.valid = True
          for dest, (address, data, bus) in zip(msg.can, batch, strict=True):
            dest.address, dest.dat, dest.src = address, data, bus
          pm.send('can', msg)
        time.sleep(0.03)
      observer.poll(stop)  # consume/acknowledge the old one-credit snapshot
      end = time.monotonic() + 1.0
      latest = None
      while time.monotonic() < end:
        value = observer.poll(stop)
        if value is not None:
          latest = value
          if dict(value[2][5]).get('complete', 0) >= 8:
            break
      assert latest is not None and dict(latest[2][5]).get('complete', 0) >= 8
      assert latest[2][0] and latest[5].get('snapshot_coalesced', 0) > 0
      assert latest[5].get('expired_input_events', 0) == 0
    finally:
      stop.set()
      observer.close()


def test_parent_death_eof_stops_child_without_manager_or_vehicle_state():
  with OpenpilotPrefix():
    observer, stop = MarkerProcess(), threading.Event()
    try:
      end = time.monotonic() + 8.0
      while time.monotonic() < end and observer.poll(stop) is None:
        pass
      assert observer.process is not None
      observer.channel.close()
      observer.channel = None
      observer.process.wait(timeout=2.0)
      assert observer.process.returncode == 0
    finally:
      observer.close()


def test_projection_cache_bound_no_unknown_contract_and_audit_copy():
  cache, key = ProjectionCache(), [1]

  def project(x, y, *, audit):
    audit.update(reason=None, source='observed_ground')
    return x, y

  renderer = NS(defender_projection_cache_key=lambda: tuple(key), project_defender_lead=Mock(side_effect=project))
  for i in range(200):
    cache.bind(renderer).project_defender_lead(i, 0.0)
  assert len(cache.values) == 82
  audit = {}
  cache.bind(renderer).project_defender_lead(0.0, 0.0, audit=audit)
  audit['reason'] = 'outside'
  again = {}
  cache.bind(renderer).project_defender_lead(0.0, 0.0, audit=again)
  assert again['reason'] is None
  key[0] = 2
  cache.bind(renderer).project_defender_lead(0.0, 0.0)
  assert len(cache.values) == 1
  del renderer.defender_projection_cache_key
  cache.bind(renderer).project_defender_lead(0.0, 0.0)
  assert not cache.values


def test_repeated_draw_caches_projection_but_expiry_and_warning_hide(scene, monkeypatch):
  from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers

  scene.renderer.defender_projection_cache_key = lambda: ('geometry',)
  project = scene.renderer.project_defender_lead
  scene.renderer.project_defender_lead = Mock(side_effect=project)
  for _ in range(3):
    scene.widget.draw(scene.rect, scene.renderer, scene.sm, all_slots=True)
  assert scene.widget._projection_cache.hits > 0
  previous = scene.renderer.project_defender_lead.call_count
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: NOW + 600_000_000)
  scene.widget.draw(scene.rect, scene.renderer, scene.sm, all_slots=True)
  assert scene.widget._markers[1] is None
  assert scene.renderer.project_defender_lead.call_count == previous
  scene.widget.suppress('ALERT_PRIORITY')
  assert scene.widget._render_pending[1][0][8] == ()


def test_cached_projection_rechecks_viewport_and_slot_vacancy(scene):
  import raylib_nb as rl

  scene.renderer.defender_projection_cache_key = lambda: ('geometry',)
  scene.widget.draw(scene.rect, scene.renderer, scene.sm)
  scene.widget.draw(rl.Rectangle(0, 0, 20, 20), scene.renderer, scene.sm)
  radar = scene.widget._render_pending[1][0][8][1]
  assert not radar.triangle.drawn and radar.triangle.reason == 'OUTSIDE_VIEW'
  scene.widget._snapshot = snapshot(())
  scene.widget.draw(scene.rect, scene.renderer, scene.sm)
  assert scene.widget._markers[1] is None


def test_whole_layout_cache_keeps_actual_draw_calls_and_drops_expired_slot(scene, monkeypatch):
  from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
  from openpilot.selfdrive.ui.onroad.defender_radar import SlotObservation

  extra = scene.target._replace(slot=7, lateral=3.0, valid_until_ns=NOW + 20)
  observations = (SlotObservation(7, 'occupied', None, extra, None),)
  scene.widget._snapshot = snapshot((scene.target,), observations=observations)
  scene.renderer.defender_projection_cache_key = lambda: ('geometry',)
  scene.widget.draw(scene.rect, scene.renderer, scene.sm, all_slots=True)
  calls = scene.calls['draw_text_ex'].call_count
  scene.widget.draw(scene.rect, scene.renderer, scene.sm, all_slots=True)
  assert scene.widget._layout_hits == 1 and scene.calls['draw_text_ex'].call_count > calls
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: NOW + 21)
  scene.widget.draw(scene.rect, scene.renderer, scene.sm, all_slots=True)
  item = next(i for i in scene.widget._render_pending[1][0][8] if i.role == 'surrounding')
  assert not item.label.drawn and item.label.reason == 'EXPIRED_OR_FUTURE'


def test_json_keeps_source_epoch_separate_from_latest_receiver_epoch(scene):
  epoch = (1, NOW - 1000, 0)
  scene.widget._snapshot = (*scene.widget._snapshot[:9], epoch)
  from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import prime_emphasis
  prime_emphasis(scene.widget, scene.widget._snapshot)
  scene.widget.draw(scene.rect, scene.renderer, scene.sm)
  context = scene.widget._journal_pending[2]
  assert ('radar', 4, epoch) in context['source_stream_epochs']
  assert context['receiver_observation']['source_stream_epoch'] == epoch
  assert context['receiver_process_revision'] == 12


@pytest.mark.parametrize('part', ['transform', 'height', 'lanes', 'path', 'probability', 'std', 'offset', 'clip'])
def test_renderer_cache_key_observes_calibration_and_in_place_geometry(part):
  import numpy as np
  import raylib_nb as rl
  from openpilot.selfdrive.ui.onroad.model_renderer import ModelRenderer

  renderer = NS(
    _path=NS(raw_points=np.zeros((33, 3))),
    _lane_lines=[NS(raw_points=np.zeros((33, 3))) for _ in range(4)],
    _lane_line_probs=np.ones(4),
    _defender_lane_stds=(0.1,) * 4,
    _camera_offset=0.0,
    _path_offset_z=1.4,
    _car_space_transform=np.eye(3),
    _clip_region=rl.Rectangle(0, 0, 100, 100),
  )
  original = ModelRenderer.defender_projection_cache_key(renderer)
  if part == 'transform':
    renderer._car_space_transform[0, 0] += 1
  if part == 'height':
    renderer._path_offset_z += 0.1
  if part == 'lanes':
    renderer._lane_lines[1].raw_points[10, 2] += 1
  if part == 'path':
    renderer._path.raw_points[5, 1] += 1
  if part == 'probability':
    renderer._lane_line_probs[1] = 0.3
  if part == 'std':
    renderer._defender_lane_stds = (0.3,) * 4
  if part == 'offset':
    renderer._camera_offset += 0.1
  if part == 'clip':
    renderer._clip_region.width += 1
  assert ModelRenderer.defender_projection_cache_key(renderer) != original
