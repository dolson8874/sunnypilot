"""Observer work stays bounded without extending any measurement deadline."""
from collections import Counter
from dataclasses import replace
import pickle
from types import SimpleNamespace as NS

from openpilot.selfdrive.ui.landrover import marker_receiver as receiver
from openpilot.selfdrive.ui.landrover.tests.test_ranked_radar_candidates import receiver_scene
from openpilot.selfdrive.ui.landrover.tests.test_marker_stability import NOW


def test_same_inputs_only_reuse_metadata_and_current_geometry_is_revalidated(monkeypatch):
  core = receiver_scene(monkeypatch)
  core.validate_selection(NOW)
  count = core.counts['selection_validation_calls']
  hits = core.selection_inputs.hits
  core.set_motion(replace(core.motion, checked_ns=NOW+1_000_000))
  assert core.counts['selection_validation_calls'] == count+1
  assert core.selection_validation['validated_ns'] == NOW+1_000_000
  assert core.selection_inputs.hits > hits
  # Even identical measurements advance ages/error envelopes; no timed veto
  # or ambiguity calculation is reused from a previous poll.
  core.set_motion(replace(core.motion, yaw=.001, checked_ns=NOW+2_000_000))
  assert core.counts['selection_validation_calls'] == count+2
  assert core.selection_validation['validated_ns'] == NOW+2_000_000


def test_metadata_view_change_and_pending_completion_cannot_reuse_a_decision(monkeypatch):
  core = receiver_scene(monkeypatch)
  core.validate_selection(NOW)
  misses = core.selection_inputs.misses
  core.decoder.lifecycles = tuple(r._replace(generation=r.generation+1) for r in core.decoder.lifecycles)
  core.validate_selection(NOW+1)
  assert core.selection_inputs.misses == misses+1
  before = core.counts['selection_validation_calls']
  core.decoder.decoder.current.corrupt = True
  core.validate_selection(NOW+2)
  assert core.counts['selection_validation_calls'] == before+1
  core.decoder.targets = tuple(t._replace(valid_until_ns=NOW+3) for t in core.decoder.targets)
  core.validate_selection(NOW+3)
  core.validate_selection(NOW+4)
  assert core.counts['selection_validation_calls'] == before+3


def test_cached_and_uncached_age_sensitive_geometry_match_through_expiry():
  from openpilot.selfdrive.ui.landrover.radar_motion import SelectionInputs, Motion, select_motion_target
  from openpilot.selfdrive.ui.landrover.tests.test_marker_stability import observation
  target,snap = observation()
  target=target._replace(speed=-15.,lateral=.9)
  motion=Motion(time_ns=NOW,car_ns=NOW,sensor_ns=NOW,speed=20.,yaw=.02,curvature=.001,
                curvature_error=.002,curvature_rate=.002,reason=None)
  cache=SelectionInputs()
  for dt in (0,1_000_000,19_000_000,149_000_000,151_000_000,600_000_000):
    a,b={},{}
    old=select_motion_target((target,),motion,NOW+dt,lifecycles=snap[7],decision=a)
    new=select_motion_target((target,),motion,NOW+dt,lifecycles=snap[7],decision=b,input_cache=cache)
    assert old==new and a==b
  assert cache.hits==5 and cache.misses==1


def test_motion_refresh_runs_between_bounded_can_chunks_and_preserves_order():
  frames = [NS(address=1, dat=bytes([i % 256]), src=1) for i in range(150)]
  steps, decoded = [], []
  decoder = NS(receive_counts=Counter(), decoder=NS(layout=NS(messages={1})),
               update=lambda stamp, chunk, **kwargs: decoded.extend(chunk))
  receiver.consume_can(decoder, NS(valid=True,logMonoTime=NOW,can=frames),
                       before_step=lambda: steps.append(len(decoded)))
  assert steps == [0,64,128]
  assert [f.dat for f in decoded] == [f.dat for f in frames]
  assert decoder.receive_counts['max_can_frames_per_step'] == 64


def test_no_credit_skips_snapshot_work_and_returned_credit_gets_current_view(monkeypatch):
  clock = [NOW]
  calls = []
  core = NS(counts=Counter(), selection_inputs=receiver.SelectionInputs(), motion=None, snapshot=lambda t: calls.append(t) or (), qualification=lambda: {})
  monkeypatch.setattr(receiver, 'BOOT_STATUS', {'pid': 17})
  monkeypatch.setattr(receiver, 'OrderedReceiver', lambda epoch: core)
  monkeypatch.setattr(receiver.time, 'monotonic_ns', lambda: clock[0])
  monkeypatch.setattr(receiver.messaging, 'SubMaster', lambda _: (_ for _ in ()).throw(RuntimeError('no test IPC')))
  monkeypatch.setattr(receiver.messaging, 'sub_sock', lambda *a, **k: None)
  def receive(_):
    clock[0] += receiver.PUBLISH_NS
    return None
  monkeypatch.setattr(receiver.messaging, 'recv_one', receive)
  channel = NS(sent=[], replies=iter((b'1',b'')))
  channel.recv = lambda n: next(channel.replies)
  channel.setblocking = lambda b: None
  channel.send = lambda data,flags: channel.sent.append(pickle.loads(data)) or len(data)
  loops = iter(range(5))
  monkeypatch.setattr(receiver.select, 'select', lambda *a: ([channel] if next(loops) >= 3 else [],[],[]))
  receiver.run(channel, [])
  assert calls == [NOW+receiver.PUBLISH_NS,NOW+4*receiver.PUBLISH_NS]
  assert core.counts['snapshot_coalesced'] == 2
  assert [p[1] for p in channel.sent] == calls


def test_bad_metadata_never_becomes_a_hit_or_returns_previous_maps():
  import pytest
  cache=receiver.SelectionInputs()
  with pytest.raises(TypeError):
    cache.get(None,None)
  good=(NS(slot=4),)
  original=cache.get(good,())
  broken=(NS(slot=5),object())
  for _ in range(2):
    with pytest.raises(AttributeError):
      cache.get(broken,())
  assert cache.get(good,()) is original
  assert cache.misses==1 and cache.hits==1
