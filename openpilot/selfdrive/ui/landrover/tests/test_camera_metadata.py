"""Camera provenance tests without real cameras, GPU rendering or controls."""
import gc
import json
from types import SimpleNamespace
import weakref

import pytest

from openpilot.selfdrive.ui.landrover.camera_metadata import CameraFrameMetadata

STAMP = 10_000_000_000


def pair(**changes):
  frame = SimpleNamespace(frame_id=7, idx=2)
  client = SimpleNamespace(frame_id=7, timestamp_sof=STAMP - 40_000_000, timestamp_eof=STAMP - 20_000_000,
                           valid=False, is_connected=lambda: True)
  for k, v in changes.items():
    setattr(client, k, v)
  return frame, client


def draw(meta, frame, client, stream=0):
  meta.observe('render')
  meta.observe('draw_begin', frame, client, stream)
  meta.observe('draw_end', frame, client, stream)
  return meta.context(frame, client, stream)


def received(meta=None, **changes):
  meta = meta or CameraFrameMetadata(clock=lambda: STAMP)
  frame, client = pair(**changes)
  meta.observe('received', frame, client, 0)
  return meta, frame, client


@pytest.mark.parametrize('valid', (False, True))
def test_reported_flag_is_not_buffer_identity_and_all_times_are_latched(valid):
  meta, frame, client = received(valid=valid)
  data = draw(meta, frame, client)
  assert data['frame_id'] == 7 and data['same_buffer_at_draw']
  assert data['timestamp_sof_ns'] == STAMP - 40_000_000
  assert data['timestamp_eof_ns'] == STAMP - 20_000_000
  assert data['client_extra_valid'] is valid and data['unknown_reason'] is None
  assert data['draw_called'] and not data['reused_buffer']
  assert data['metadata_revision'] == 2 and data['metadata_source'] == 'visionipc_receive'
  assert 'presentation acknowledgement' in data['semantics']
  # A later client metadata value must not be attached to the previously received buffer.
  client.frame_id, client.timestamp_sof, client.timestamp_eof = 99, 99, 100
  data = draw(meta, frame, client)
  assert data['frame_id'] == 7 and data['client_frame_id'] == 7
  assert data['timestamp_sof_ns'] == STAMP - 40_000_000 and data['reused_buffer']
  assert data['receive_sequence'] == 1


@pytest.mark.parametrize('phase', ('before', 'during', 'after'))
def test_shared_buffer_overwrite_is_unknown_instead_of_a_new_camera_frame(phase):
  meta, frame, client = received()
  meta.observe('render')
  if phase == 'before':
    frame.frame_id = 8
  meta.observe('draw_begin', frame, client, 0)
  if phase == 'during':
    frame.frame_id = 8
  meta.observe('draw_end', frame, client, 0)
  if phase == 'after':
    frame.frame_id = 8
  data = meta.context(frame, client, 0)
  assert data['unknown_reason'] == 'BUFFER_ID_CHANGED'
  assert data['frame_id'] is None and data['timestamp_sof_ns'] is None
  assert data['draw_called'] and not data['same_buffer_at_draw']
  assert data['received_frame_id'] == data['client_frame_id'] == 7


def test_receive_id_mismatch_retains_observations_but_not_identity():
  meta, frame, client = received(frame_id=8)
  data = draw(meta, frame, client)
  assert data['received_frame_id'] == 7 and data['client_frame_id'] == 8
  assert data['unknown_reason'] == 'RECEIVE_ID_MISMATCH' and data['frame_id'] is None


def test_buffer_changes_while_receiving_metadata():
  meta = CameraFrameMetadata(clock=lambda: STAMP)
  class Frame:
    idx = 2
    reads = 0
    @property
    def frame_id(self):
      self.reads += 1
      return 7 if self.reads == 1 else 8
  _, client = pair()
  frame = Frame()
  meta.observe('received', frame, client, 0)
  data = draw(meta, frame, client)
  assert data['received_frame_id'] == 7 and data['received_frame_id_after'] == 8
  assert data['unknown_reason'] == 'RECEIVE_ID_CHANGED'


def test_new_receive_and_stream_switch_have_distinct_host_generations():
  meta, frame, client = received()
  first = draw(meta, frame, client)
  frame.frame_id = client.frame_id = 8
  meta.observe('received', frame, client, 0)
  second = draw(meta, frame, client)
  assert second['receive_sequence'] == 2 and not second['reused_buffer']
  assert first['frame_id'] == 7 and first['receive_sequence'] == 1  # Previously queued dict is immutable by ownership.
  other_frame, other_client = pair()
  meta.observe('received', other_frame, other_client, 2)
  third = draw(meta, other_frame, other_client, 2)
  assert third['stream'] == 'wideRoad'
  assert third['host_generation'] == first['host_generation'] + 1
  assert third['unknown_reason'] is None
  assert meta.context(other_frame, other_client, 0)['unknown_reason'] == 'STREAM_OR_CLIENT_CHANGED'


@pytest.mark.parametrize('reason', ('STOPPED', 'OPTION_OFF', 'ONROAD_RECONNECT', 'CLOSED'))
def test_reset_never_restores_old_metadata_without_a_receive(reason):
  meta, frame, client = received()
  first = draw(meta, frame, client)
  meta.reset(reason)
  data = draw(meta, frame, client)
  assert data['unknown_reason'] == reason and data['frame_id'] is None
  meta.observe('received', frame, client, 0)
  data = draw(meta, frame, client)
  assert data['frame_id'] == 7 and data['host_generation'] == first['host_generation'] + 1


def test_missing_sources_draw_and_connection_have_distinct_reasons():
  meta = CameraFrameMetadata(clock=lambda: STAMP)
  frame, client = pair()
  assert meta.context(None, None, 0)['unknown_reason'] == 'NO_CLIENT'
  assert meta.context(None, client, 0)['unknown_reason'] == 'NO_FRAME'
  assert meta.context(frame, client, 0)['unknown_reason'] == 'NO_RECEIVE_METADATA'
  meta.observe('draw_begin', frame, client, 0)
  meta.observe('draw_end', frame, client, 0)
  assert meta.context(frame, client, 0)['unknown_reason'] == 'NO_RECEIVE_METADATA'
  meta.observe('received', frame, client, 0)
  meta.observe('render')
  assert meta.context(frame, client, 0)['unknown_reason'] == 'NO_CAMERA_DRAW'
  client.is_connected = lambda: False
  assert meta.context(frame, client, 0)['unknown_reason'] == 'DISCONNECTED'
  assert meta.receipt is None


@pytest.mark.parametrize(('sof', 'eof', 'reason'), [(0, 0, 'TIMESTAMP_UNAVAILABLE'),
                                                (STAMP, STAMP - 1, 'TIMESTAMP_INVALID')])
def test_missing_or_invalid_camera_times_are_not_inferred(sof, eof, reason):
  meta, frame, client = received(timestamp_sof=sof, timestamp_eof=eof)
  data = draw(meta, frame, client)
  assert data['frame_id'] == 7 and data['unknown_reason'] == reason
  assert data['timestamp_sof_ns'] is None and data['timestamp_eof_ns'] is None
  assert data['received_timestamp_sof_ns'] == sof and data['received_timestamp_eof_ns'] == eof


def test_producer_clock_is_not_assumed_to_equal_the_ui_observation_clock():
  meta, frame, client = received(timestamp_sof=STAMP + 1, timestamp_eof=STAMP + 2)
  data = draw(meta, frame, client)
  assert data['timestamp_sof_ns'] == STAMP + 1 and data['timestamp_eof_ns'] == STAMP + 2
  assert data['timestamp_clock'] == 'producer_reported_ns' and data['receipt_clock'] == 'CLOCK_MONOTONIC'


@pytest.mark.parametrize('invalid', (-1, float('nan'), '7', True))
def test_metadata_errors_are_bounded_and_do_not_escape_into_rendering(invalid):
  meta = CameraFrameMetadata(clock=lambda: STAMP)
  frame, client = pair(frame_id=invalid)
  meta.observe('received', frame, client, 0)
  data = draw(meta, frame, client)
  assert data['unknown_reason'] == 'METADATA_ERROR' and data['metadata_errors'] == 1
  assert len(json.dumps(data)) < 1536


def test_no_camera_objects_are_retained_by_the_journal_context():
  class Object:
    pass
  frame, client = Object(), Object()
  frame.frame_id, frame.idx = 7, 2
  client.frame_id, client.timestamp_sof, client.timestamp_eof = 7, STAMP - 2, STAMP - 1
  client.valid, client.is_connected = False, lambda: True
  refs = weakref.ref(frame), weakref.ref(client)
  meta = CameraFrameMetadata(clock=lambda: STAMP)
  meta.observe('received', frame, client, 0)
  data = draw(meta, frame, client)
  del frame, client
  gc.collect()
  assert all(r() is None for r in refs)
  assert data['frame_id'] == 7 and len(json.dumps(data, separators=(',', ':'))) < 1536
