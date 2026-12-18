"""Pending members can hide an old observation, never accept a new target."""
import json
import pickle

import pytest

from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.tests.radar_test_messages import seal_frames
from openpilot.selfdrive.ui.landrover.marker_pending import PendingDisplay, REASON, reject_pending_selection
from openpilot.selfdrive.ui.landrover import marker_receiver
from openpilot.selfdrive.ui.onroad.defender_radar import RadarMarkerScans
from openpilot.selfdrive.ui.landrover.tests.test_radar_continuity import frames
from openpilot.selfdrive.ui.tests.test_defender_radar_lifecycle import tracked_scan, START, PERIOD, SLOT
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene
from openpilot.selfdrive.ui.landrover.radar_motion import Motion, StationaryTrack, select_motion_target
from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record

scene = marker_scene


def pending(scans, **changes):
  now = START + 3 * PERIOD
  # Start with the header alone: it legitimately closes the preceding scan.
  batch = frames(scans, 3, **changes)
  scans.update(now, batch[:1])
  before = scans.snapshot()
  scans.update(now + 10_000_000, batch[1:])
  assert scans.snapshot() == before
  return now + 20_000_000, before


@pytest.mark.parametrize('changes,reason', [
  ({'restart': True}, 'PENDING_REINITIALIZATION'),
  ({'occupied': False}, 'PENDING_SLOT_INDEX_CHANGED'),
  ({'distance': 103.6}, 'PENDING_RANGE_DISCONTINUITY'),
  ({'lateral': 4.}, 'PENDING_LATERAL_DISCONTINUITY'),
  ({'distance': 0.}, 'PENDING_POSITION_INVALID'),
])
def test_full_verified_changed_members_hide_old_target_without_accepting_pending(changes, reason):
  scans, display = tracked_scan(), PendingDisplay()
  now, accepted = pending(scans, **changes)
  native = dict(scans.decoder.result_counts)
  new = display.snapshot(scans, now)
  assert new[0] == accepted[0] and new[2][SLOT] == ('incomplete', REASON)
  assert new[6][SLOT].target is None and new[6][SLOT].state != 'observed-empty'
  assert new[3] == accepted[3] and new[4] == accepted[4]
  assert scans.snapshot() == accepted and dict(scans.decoder.result_counts) == native
  audit = new[8]['pending_display']
  assert audit['retirements'][0][1] == reason and audit['active_slots'] == (SLOT,)
  assert audit['pending']['closed_ns'] is None
  assert all(target.distance != 103.6 for target in new[0])
  json.dumps(audit, allow_nan=False)


@pytest.mark.parametrize('failure', ['incomplete', 'crc', 'counter', 'duplicate', 'sequence', 'future', 'expired'])
def test_unverified_missing_or_bad_pending_cannot_suppress_accepted_target(failure):
  scans, display = tracked_scan(), PendingDisplay()
  now = START + 3 * PERIOD
  batch = frames(scans, 3, distance=103.6)
  if failure == 'incomplete':
    batch.pop()
  elif failure == 'duplicate':
    batch.append(batch[-1])
  elif failure in ('crc', 'counter'):
    index = next(i for i, (a, _, _) in enumerate(batch) if a == scans.decoder.slot_member2[SLOT])
    a, data, bus = batch[index]
    damaged = bytearray(data)
    damaged[2 if failure == 'crc' else 0] ^= 1
    batch[index] = CanData(a, bytes(damaged), bus)
  elif failure == 'sequence':
    # Same low4, nonconsecutive full8; all internal CRCs remain valid.
    batch = [CanData(*row) for row in seal_frames(batch, 19)]
  scans.update(now, batch)
  old = scans.snapshot()
  check = now - 1 if failure == 'future' else now + 500_000_001 if failure == 'expired' else now
  new = display.snapshot(scans, check)
  assert new[:7] == old and display.retired == {}


def test_unchanged_observation_is_not_hidden_and_integrity_check_is_cached():
  scans, display = tracked_scan(), PendingDisplay()
  now, accepted = pending(scans)
  first = display.snapshot(scans, now)
  assert first[:7] == accepted and display.retired == {}
  second = display.snapshot(scans, now+1)
  assert second[0] is first[0]
  assert second[8]['pending_display']['pending']['publication_counter_u8'] == 3
  assert display.counts['complete_checks'] == 1


def test_bad_closing_header_does_not_accept_new_scan_or_revive_retired_old_reference():
  scans, display = tracked_scan(), PendingDisplay()
  now, accepted = pending(scans, distance=103.6)
  assert display.snapshot(scans, now)[2][SLOT] == ('incomplete', REASON)
  scans.update(START+4*PERIOD, frames(scans, 5)[:1])
  assert scans.decoder.last_result.reason == 'NEXT_COUNTER'
  after = display.snapshot(scans, START+4*PERIOD)
  assert after[3] == accepted[3] and after[4].reason == 'NEXT_COUNTER'
  assert after[0] == accepted[0] and after[2][SLOT] == ('incomplete', REASON)


def test_next_header_acceptance_replaces_view_without_changing_measurement_times():
  scans, display = tracked_scan(), PendingDisplay()
  now, _ = pending(scans, distance=103.6)
  frozen = display.snapshot(scans, now)
  scans.update(START+4*PERIOD, frames(scans, 4, distance=103.6)[:1])
  accepted = display.snapshot(scans, START+4*PERIOD)
  assert accepted[:7] == scans.snapshot()
  assert accepted[0][0].distance == pytest.approx(103.6)
  assert not accepted[0][0].stable
  assert accepted[0][0].time_ns == START+3*PERIOD+10_000_000
  assert accepted[8]['pending_display']['retirements'] == ()
  assert frozen[8]['pending_display']['active_slots'] == (SLOT,)
  assert frozen[8]['pending_display']['pending']['closed_ns'] is None


def test_expiry_and_epoch_never_extend_old_or_pending_lifetimes():
  scans, display = tracked_scan(), PendingDisplay()
  now, _ = pending(scans, restart=True)
  assert display.snapshot(scans, now)[2][SLOT] == ('incomplete', REASON)
  scans.expire_display(scans.deadline_ns+1)
  assert display.snapshot(scans, scans.decoder.last_ns+1)[0] == ()
  other = tracked_scan()
  assert display.snapshot(other, START+2*PERIOD)[0] == other.targets
  assert display.retired == {}


def test_ordered_receiver_uses_the_view_and_keeps_native_acceptance_unchanged():
  receiver = marker_receiver.OrderedReceiver()
  receiver.decoder = tracked_scan()
  now, old = pending(receiver.decoder, restart=True)
  view = receiver.snapshot(now)
  assert view[0] == old[0] and view[2][SLOT] == ('incomplete', REASON) and receiver.decoder.snapshot() == old
  assert view[8]['pending_display']['revision'] == 1
  assert len(pickle.dumps((marker_receiver.IPC_VERSION, now, view, Motion(), {}, {}))) < marker_receiver.MAX_PACKET


def test_view_removes_both_candidate_and_general_slot_and_records_json_reason(scene, monkeypatch):
  scans, display = tracked_scan(), PendingDisplay()
  now, _ = pending(scans, distance=103.6)
  # Move the scene clock/model only; neither radar value nor receipt is edited.
  from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: now)
  scene.sm.logMonoTime = {'modelV2': now, 'radarState': now}
  scene.sm['modelV2'].timestampEof = now
  scene.widget._motion = Motion(time_ns=now, car_ns=now, speed=20., curvature_error=.0001, reason=None)
  scene.widget._snapshot = display.snapshot(scans, now)
  scene.widget.draw(scene.rect, scene.renderer, scene.sm, show_surrounding=True, all_slots=True)
  record = bounded_record(scene.widget._journal_pending)
  assert scene.widget._markers[1] is None
  assert not any(t.slot == SLOT for t in scene.widget._surrounding)
  rx = record['context']['receiver_observation']
  assert rx['slot_states'][SLOT] == ['incomplete', REASON] or rx['slot_states'][SLOT] == ('incomplete', REASON)
  assert rx['timing']['pending_display']['active_slots'] == (SLOT,)
  assert record['render']['latest']['gate'] is None


def test_pending_winner_is_not_replaced_by_a_farther_accepted_candidate():
  scans, display = tracked_scan(), PendingDisplay()
  now, _ = pending(scans, distance=103.6)
  view = display.snapshot(scans, now)
  old = view[0][0]
  motion = Motion(time_ns=now, car_ns=now, speed=20., curvature_error=0., reason=None)
  candidates = (old._replace(lateral=0.), old._replace(slot=SLOT+1, distance=old.distance+20., lateral=0.))
  decision, audit, stationary = {}, {}, StationaryTrack()
  winner, _ = select_motion_target(candidates, motion, now, decision=decision, audit=audit, stationary=stationary,
                                   lifecycles=view[7], receipts=view[1])
  assert winner.slot == SLOT
  assert reject_pending_selection(winner, view, decision, audit, stationary) is None
  assert decision['selection_reason'] == REASON and stationary.target is None
  assert audit['selected_slot'] is None and not any(row['selected'] for row in audit['candidates'])
  untouched = candidates[1]
  assert reject_pending_selection(untouched, view, {}, {}, stationary) is untouched


def test_retired_view_is_cached_and_original_rank_inputs_are_immutable():
  scans, display = tracked_scan(), PendingDisplay()
  now, original = pending(scans, distance=103.6)
  first = display.snapshot(scans, now)
  second = display.snapshot(scans, now+1)
  assert first[0] == original[0] and first[0] is not original[0]
  assert second[0] is first[0] and second[6] is first[6]
  assert first[8]['pending_display']['counts']['complete_checks'] == 1
  scans.update(START+4*PERIOD, frames(scans, 4)[:1])
  assert display.snapshot(scans, START+4*PERIOD)[0] is scans.targets


def test_partial_members_never_hide_until_full_integrity_is_available():
  scans, display = tracked_scan(), PendingDisplay()
  stamp = START+3*PERIOD
  batch = frames(scans, 3, distance=103.6)
  for i, frame in enumerate(batch):
    scans.update(stamp, [frame])
    view = display.snapshot(scans, stamp)
    assert (view[2][SLOT] == ('incomplete', REASON)) == (i == len(batch)-1)
  assert view[8]['pending_display']['counts']['complete_checks'] == 1


def test_all_40_retirements_fit_ipc_and_worker_json(scene, tmp_path):
  import gzip
  import socket
  from collections import Counter
  from openpilot.selfdrive.ui.landrover.tests.test_marker_journal import writer, ROUTE
  from openpilot.selfdrive.ui.landrover.marker_journal import JournalProfile
  from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import NOW
  scans, display = RadarMarkerScans(), PendingDisplay()
  for counter in range(4):
    payloads = {}
    for slot, (_, _, m2, _, m4, _) in enumerate(scans.decoder.layout.slots):
      payloads[m2] = ((300 if counter < 3 else 1036) << 28) | (2048 << 39) | (1024 << 51)
      payloads[m4] = ((slot+1) << 20) | (7 << 16)
    batch = [CanData(a, ((counter & 15) | payloads.get(a, 0)).to_bytes(message.size, 'little'), 1)
             for a, message in sorted(scans.decoder.layout.messages.items())]
    scans.update(NOW-(3-counter)*PERIOD, [CanData(*f) for f in seal_frames(batch, counter)])
  snap = display.snapshot(scans, NOW)
  assert len(snap[0]) == 40 and snap[0] == scans.targets
  assert len(snap[8]['pending_display']['active_slots']) == 40
  packet = (marker_receiver.IPC_VERSION, NOW, snap, Motion(), {}, {})
  assert len(pickle.dumps(packet)) < marker_receiver.MAX_PACKET
  left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
  try:
    assert marker_receiver.send_snapshot(left, packet, Counter())
    assert marker_receiver.receive_latest(right)[2] == snap
  finally:
    left.close()
    right.close()
  scene.widget._snapshot = snap
  scene.widget.draw(scene.rect, scene.renderer, scene.sm, show_surrounding=True, all_slots=True)
  assert not scene.widget._surrounding
  record = bounded_record(scene.widget._journal_pending)
  assert len(json.dumps(record, separators=(',', ':'), allow_nan=False).encode()) < JournalProfile().max_record_bytes
  journal = writer(tmp_path)
  journal._accept(scene.widget._journal_pending)
  journal._finish_file(True)
  saved = [json.loads(line) for line in gzip.open(next((tmp_path/ROUTE).glob('*.jsonl.gz')), 'rt')]
  sample = next(row for row in saved if row['kind'] == 'sample')
  assert len(sample['context']['receiver_observation']['timing']['pending_display']['active_slots']) == 40


def test_new_retirement_invalidates_cached_selection_even_without_model_or_motion_change(scene, monkeypatch):
  from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
  scans, display = tracked_scan(), PendingDisplay()
  now = START+3*PERIOD+20_000_000
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: now)
  scene.sm.logMonoTime = {'modelV2': now, 'radarState': now}
  scene.sm['modelV2'].timestampEof = now
  scene.widget._motion = Motion(time_ns=now, car_ns=now, speed=20., curvature_error=.0001, reason=None)
  scene.widget._snapshot = display.snapshot(scans, now)
  scene.widget.draw(scene.rect, scene.renderer, scene.sm, show_surrounding=True, all_slots=True)
  assert scene.widget._markers[1].slot == SLOT
  pending(scans, distance=103.6)
  scene.widget._snapshot = display.snapshot(scans, now)
  scene.widget.draw(scene.rect, scene.renderer, scene.sm, show_surrounding=True, all_slots=True)
  assert scene.widget._markers[1] is None
  assert scene.widget._diagnostics.decision['selection_reason'] == REASON
  assert scene.widget._diagnostics.decision['stationary_tracking']['used'] is False
  assert not any(t.slot == SLOT for t in scene.widget._surrounding)


def test_previous_ipc_policy_is_rejected_and_helper_source_is_fingerprinted():
  import hashlib
  import socket
  from pathlib import Path
  from openpilot.selfdrive.ui.landrover.marker_journal import source_metadata
  left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
  try:
    left.send(pickle.dumps((2, 0, None, None, {}, {})))
    with pytest.raises(ValueError):
      marker_receiver.receive_latest(right)
  finally:
    left.close()
    right.close()
  name = 'openpilot/selfdrive/ui/landrover/marker_pending.py'
  assert source_metadata()['runtime_file_sha256'][name] == hashlib.sha256(Path(name).read_bytes()).hexdigest()


def test_late_duplicate_after_full_body_keeps_native_rejection_and_never_revives_old_marker():
  scans, display = tracked_scan(), PendingDisplay()
  now, accepted = pending(scans, distance=103.6)
  assert display.snapshot(scans, now)[2][SLOT] == ('incomplete', REASON)
  scans.update(now+1, [frames(scans, 3, distance=103.6)[-1]])
  corrupt = display.snapshot(scans, now+1)
  assert corrupt[8]['pending_display']['state'] == 'CORRUPT_PENDING_SCAN'
  assert corrupt[2][SLOT] == ('incomplete', REASON)
  assert scans.snapshot()[:4] == accepted[:4]
  scans.update(START+4*PERIOD, frames(scans, 4)[:1])
  assert scans.decoder.last_result.reason == 'DUPLICATE_MEMBER'
  final = display.snapshot(scans, START+4*PERIOD)
  assert final[3] == accepted[3] and final[2][SLOT] == ('incomplete', REASON)
