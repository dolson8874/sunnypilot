"""Exercise actual CameraView callbacks and journal handoff with graphics stubbed."""
from types import SimpleNamespace
from unittest.mock import Mock
import json

import numpy as np
import raylib_nb as rl
import pytest

from openpilot.selfdrive.ui.onroad import cameraview as camera, augmented_road_view as road
from openpilot.selfdrive.ui.landrover.camera_metadata import CameraFrameMetadata
from openpilot.selfdrive.ui.landrover.tests.test_marker_journal import pending, writer, ROUTE, STAMP


class Probe(camera.CameraView):
  _observe_camera_frame = road.AugmentedRoadView._observe_camera_frame

  def __init__(self):
    # Skip window and real IPC setup; exercise the production draw methods.
    pass

  def close(self):
    pass


def make_view(monkeypatch, enabled=True):
  monkeypatch.setattr(rl.cpu, 'target_raylib', Mock())
  calls = []
  def record(data, uv_offset, stride, width, height, dest, mirror, curve, saturation, new_frame):
    calls.append((uv_offset, stride, width, height, (dest.x, dest.y, dest.width, dest.height), mirror, saturation))
  monkeypatch.setattr(rl.cpu, 'nv12', record)
  frame = SimpleNamespace(frame_id=7, idx=2, width=4, height=4, stride=4, uv_offset=16, data=memoryview(bytearray(24)))
  buffers = [frame]
  client = SimpleNamespace(frame_id=7, timestamp_sof=STAMP-40, timestamp_eof=STAMP-20, valid=False,
                           is_connected=lambda: True, recv=lambda timeout_ms: buffers.pop(0) if buffers else None)
  view = Probe()
  view._camera_metadata = CameraFrameMetadata(clock=lambda: STAMP) if enabled else None
  view._camera_metadata_enabled = enabled
  view._stream_type, view._switching, view._new_frame = 0, False, True
  view.frame, view.client = None, client
  view._ensure_connection = lambda: view.client.is_connected()
  view._calc_frame_matrix = lambda rect: np.eye(3)
  view._placeholder_color = None
  return view, frame, calls


def test_actual_draws_are_unchanged_and_reused_frames_keep_received_metadata(monkeypatch):
  base, _, baseline = make_view(monkeypatch, enabled=False)
  base._render(rl.Rectangle(10,20,100,100))
  expected = baseline.copy()
  view, frame, calls = make_view(monkeypatch)
  view._render(rl.Rectangle(10,20,100,100))
  meta = view._camera_metadata.context(frame, view.client, view.stream_type)
  assert calls == expected and meta['frame_id'] == 7 and meta['draw_called']
  assert meta['client_extra_valid'] is False and not meta['reused_buffer']
  view.client.timestamp_sof = 999
  view._render(rl.Rectangle(10,20,100,100))
  meta = view._camera_metadata.context(frame, view.client, view.stream_type)
  assert meta['reused_buffer'] and meta['timestamp_sof_ns'] == STAMP-40
  assert calls == expected*2


def test_actual_stream_switch_captures_target_receipt_before_client_swap(monkeypatch):
  view, frame, _ = make_view(monkeypatch)
  view._render(rl.Rectangle(0,0,100,100))
  first = view._camera_metadata.context(frame, view.client, 0)
  target_frame = SimpleNamespace(**vars(frame))
  buffers = [target_frame]
  view._target_client = SimpleNamespace(frame_id=7, timestamp_sof=STAMP-10, timestamp_eof=STAMP-5, valid=False,
                                        is_connected=lambda: True, recv=lambda timeout_ms: buffers.pop(0) if buffers else None)
  view._switching, view._target_stream_type = True, 2
  view._initialize_textures = lambda: None
  view._render(rl.Rectangle(0,0,100,100))
  meta = view._camera_metadata.context(view.frame, view.client, view.stream_type)
  assert meta['stream'] == 'wideRoad' and meta['timestamp_sof_ns'] == STAMP-10
  assert meta['host_generation'] == first['host_generation']+1
  assert not meta['reused_buffer'] and meta['unknown_reason'] is None


def test_failed_cpu_projection_does_not_claim_a_camera_draw(monkeypatch):
  view, frame, calls = make_view(monkeypatch)
  monkeypatch.setattr(rl.cpu, 'nv12', Mock(side_effect=RuntimeError('injected projection failure')))
  with pytest.raises(RuntimeError, match='injected projection failure'):
    view._render(rl.Rectangle(0,0,100,100))
  meta = view._camera_metadata.context(frame, view.client, 0)
  assert not calls and not meta['draw_called'] and meta['frame_id'] is None
  assert meta['unknown_reason'] == 'NO_CAMERA_DRAW'


def test_bad_optional_metadata_keeps_camera_rendering(monkeypatch):
  view, frame, calls = make_view(monkeypatch)
  view.client.timestamp_sof = -1
  view._render(rl.Rectangle(0,0,100,100))
  meta = view._camera_metadata.context(frame, view.client, 0)
  assert len(calls) == 1 and view.frame is frame
  assert meta['frame_id'] is None and meta['unknown_reason'] == 'METADATA_ERROR'
  assert meta['metadata_errors'] == 1


def test_disconnection_clears_previous_receipt_before_reconnect_attempt(monkeypatch):
  view, frame, _ = make_view(monkeypatch)
  view._render(rl.Rectangle(0,0,100,100))
  view.client.is_connected = lambda: False
  view.available_streams, view.last_connection_attempt = [], 0
  monkeypatch.setattr(rl, 'get_time', lambda: 0.)
  assert not camera.CameraView._ensure_connection(view)
  meta = view._camera_metadata.context(view.frame, view.client, 0)
  assert view.frame is None and view._camera_metadata.receipt is None
  assert meta['unknown_reason'] == 'DISCONNECTED'


def test_journal_writes_additive_v1_fields_without_changing_sampling(tmp_path, monkeypatch):
  import gzip
  view, frame, _ = make_view(monkeypatch)
  view._render(rl.Rectangle(0,0,100,100))
  data = view._camera_metadata.context(frame, view.client, 0)
  journal = writer(tmp_path)
  for i in range(21):
    base = pending(STAMP+i*50_000_000)
    context = dict(base[2], camera=data)
    journal._accept((base[0],base[1],context,base[3],base[4]))
  journal._finish_file(True)
  rows = [json.loads(line) for line in gzip.open(next((tmp_path/ROUTE).glob('*.jsonl.gz')),'rt')]
  assert rows[0]['schema_version'] == 1 and rows[0]['camera_metadata_revision'] == 2
  samples = [r for r in rows if r['kind']=='sample']
  assert len(samples) == 6 and samples[0]['context']['camera'] == data
  assert samples[0]['context']['camera']['frame_id'] == 7
  assert samples[0]['context']['camera']['client_extra_valid'] is False
  assert journal.profile.queue_size == 8 and rows[-1]['complete']


def test_runtime_provenance_includes_camera_observer_sources():
  import hashlib
  from pathlib import Path
  from openpilot.selfdrive.ui.landrover.marker_journal import source_metadata
  from openpilot.selfdrive.ui.landrover import camera_metadata
  sources = source_metadata()['runtime_file_sha256']
  for module in (camera, camera_metadata):
    path = Path(module.__file__)
    name = 'openpilot/' + str(path).split('/openpilot/', 1)[1]
    assert sources[name] == hashlib.sha256(path.read_bytes()).hexdigest()


def test_real_private_visionipc_reports_false_flag_and_detects_shared_slot_reuse():
  import time
  import uuid
  from msgq.visionipc import VisionIpcServer, VisionIpcClient
  name = 'marker_camera_test_'+uuid.uuid4().hex
  server = VisionIpcServer(name)
  server.create_buffers(0,1,100,100)
  server.start_listener()
  # Independent endpoint; never connect to an actual camera service.
  client = VisionIpcClient(name,0,True)
  assert client.connect(True)
  stamp = time.monotonic_ns()
  pixels = bytearray(client.buffer_len)
  server.send(0,pixels,frame_id=7,timestamp_sof=stamp-40,timestamp_eof=stamp-20)
  frame = client.recv(timeout_ms=1000)
  assert frame is not None
  metadata = CameraFrameMetadata()
  metadata.observe('received',frame,client,0)
  metadata.observe('draw_begin',frame,client,0)
  metadata.observe('draw_end',frame,client,0)
  first = metadata.context(frame,client,0)
  assert first['frame_id'] == 7 and first['timestamp_sof_ns'] == stamp-40
  assert first['client_extra_valid'] is False
  server.send(0,pixels,frame_id=8,timestamp_sof=stamp,timestamp_eof=stamp+1)
  assert frame.frame_id == 8 and client.frame_id == 7
  stale = metadata.context(frame,client,0)
  assert stale['frame_id'] is None and stale['unknown_reason'] == 'BUFFER_ID_CHANGED'
  frame = client.recv(timeout_ms=1000)
  metadata.observe('received',frame,client,0)
  metadata.observe('draw_begin',frame,client,0)
  metadata.observe('draw_end',frame,client,0)
  second = metadata.context(frame,client,0)
  assert second['frame_id'] == 8 and second['timestamp_sof_ns'] == stamp
  assert first['frame_id'] == 7 and not second['reused_buffer']


def test_camera_costs_distinguish_thread_cpu_from_wall_without_extra_draws(monkeypatch):
  from openpilot.selfdrive.ui.landrover import camera_metadata as metadata
  view, frame, calls = make_view(monkeypatch)
  cpu, wall = iter((100,130,200,240)), iter((1000,1600,2000,2900))
  monkeypatch.setattr(metadata.time, 'thread_time_ns', lambda: next(cpu))
  monkeypatch.setattr(metadata.time, 'perf_counter_ns', lambda: next(wall))
  view._render(rl.Rectangle(0,0,100,100))
  view._render(rl.Rectangle(0,0,100,100))
  assert len(calls)==2
  assert view._camera_metadata.costs.snapshot()==(('native_camera_call',2,70,1500),)
  view._camera_metadata.reset()
  assert view._camera_metadata._cost_start is None
  assert view._camera_metadata.costs.snapshot()==(('native_camera_call',2,70,1500),)


def test_incomplete_native_call_is_not_counted_as_completed(monkeypatch):
  view, frame, calls = make_view(monkeypatch)
  monkeypatch.setattr(rl.cpu, 'nv12', Mock(side_effect=RuntimeError('injected projection failure')))
  with pytest.raises(RuntimeError):
    view._render(rl.Rectangle(0,0,100,100))
  assert view._camera_metadata.costs.snapshot()==(('native_camera_call',0,0,0),)
  view._camera_metadata.observe('render')
  assert view._camera_metadata._cost_start is None
