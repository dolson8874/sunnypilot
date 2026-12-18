"""Display history boundaries use existing stability limits, never target truth."""

from collections import Counter
import json
import pickle
import socket
import gzip

import pytest

from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.tests.radar_test_messages import seal_frames
from openpilot.selfdrive.ui.landrover import marker_receiver
from openpilot.selfdrive.ui.landrover.radar_motion import Motion, StationaryTrack, select_motion_target
from openpilot.selfdrive.ui.onroad.defender_radar import CONTINUITY_COLUMNS, RadarMarkerScans
from openpilot.selfdrive.ui.tests.test_defender_radar_lifecycle import scan_frames, tracked_scan, START, PERIOD, SLOT
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import NOW
from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record, JournalProfile
from openpilot.selfdrive.ui.landrover.tests.test_marker_journal import writer, ROUTE

scene = marker_scene


def frames(scans, counter, distance=30., lateral=1., *, restart=False, occupied=True, speed_raw=2048):
  address = scans.decoder.layout.slots[SLOT][2]
  result = []
  for a, data, bus in scan_frames(scans, counter, restart=restart, occupied=occupied, speed_raw=speed_raw):
    if a == address:
      word = int.from_bytes(data, 'little')
      word = (word & ~(2047 << 28)) | (round(distance * 10) << 28)
      word = (word & ~(2047 << 51)) | (round((lateral + 128.) / .125) << 51)
      data = word.to_bytes(len(data), 'little')
    result.append(CanData(a, data, bus))
  return [CanData(*f) for f in seal_frames(result, counter)]


def publish(scans, counter, **values):
  scans.update(START + counter * PERIOD, frames(scans, counter, **values))
  scans.update(START + (counter + 1) * PERIOD, frames(scans, counter + 1, **values))


def history(scans):
  return next(dict(zip(CONTINUITY_COLUMNS, row, strict=True)) for row in scans.continuity if row[0] == SLOT)


@pytest.mark.parametrize('values,reason', [({'distance': 60.}, 'RANGE_DISCONTINUITY'),
                                           ({'lateral': 3.}, 'LATERAL_DISCONTINUITY')])
def test_existing_unstable_jump_breaks_generation_before_new_stable_observation(values, reason):
  scans = tracked_scan()
  original = scans.lifecycles[SLOT].generation
  publish(scans, 3, **values)
  assert not scans.targets[0].stable
  assert history(scans)['stability_reason'] == reason
  assert scans.lifecycles[SLOT].generation == original + 1
  assert scans.lifecycles[SLOT].boundary_reason == 'KINEMATIC_DISCONTINUITY'
  assert scans.receive_counts['kinematic_boundaries'] == 1
  scans.update(START + 5 * PERIOD, frames(scans, 5, **values))
  assert scans.targets[0].stable
  assert history(scans)['stability_reason'] == 'CONTINUOUS_OBSERVATIONS'
  assert scans.lifecycles[SLOT].generation == original + 1
  assert scans.targets[0].distance == values.get('distance', 30.)


def test_signed_prediction_is_diagnostic_and_does_not_add_acceleration_or_distance_gates():
  scans = RadarMarkerScans()
  for i in range(3):
    scans.update(START + i * PERIOD, frames(scans, i, speed_raw=2248))
  # The old filter accepts this delta by magnitude. A signed prediction mismatch
  # is retained as evidence; it must not silently become a new validity rule.
  publish(scans, 3, distance=28., speed_raw=2248)
  h = history(scans)
  assert h['stable'] and h['range_delta_m'] == -2.
  assert h['predicted_range_delta_m'] == pytest.approx(10. * PERIOD / 1e9)
  assert h['delta_ns'] == PERIOD and h['previous_member2_ns'] == START + 2 * PERIOD
  assert scans.lifecycles[SLOT].boundary_reason is None


def test_explicit_restart_does_not_double_increment_and_cannot_reuse_previous_stability():
  scans = tracked_scan()
  original = scans.lifecycles[SLOT].generation
  publish(scans, 3, distance=103.6, restart=True)
  assert scans.lifecycles[SLOT].generation == original + 1
  assert scans.lifecycles[SLOT].boundary_reason == 'REINITIALIZATION_OBSERVED'
  assert history(scans)['stability_reason'] == 'REINITIALIZED'
  assert history(scans)['range_delta_m'] == pytest.approx(73.6)
  assert history(scans)['previous_member2_ns'] == START + 2 * PERIOD
  assert not scans.targets[0].stable
  scans.update(START + 5 * PERIOD, frames(scans, 5, distance=101.6))
  scans.update(START + 6 * PERIOD, frames(scans, 6, distance=99.8))
  assert history(scans)['stability_reason'] == 'PREVIOUS_REINITIALIZATION'
  assert not scans.targets[0].stable
  assert not scans.receive_counts['kinematic_boundaries']


def test_03d_shaped_followup_is_not_retroactively_rejected_by_the_future_jump():
  scans = RadarMarkerScans()
  for i, (distance, restart) in enumerate(((10.6, True), (8.9, False), (6.9, False), (103.6, True), (101.6, False))):
    scans.update(START + i * PERIOD, frames(scans, i, distance=distance, lateral=.125,
                                         speed_raw=1794, restart=restart))
    if i == 3:
      target = scans.targets[0]
      assert target.distance == 6.9 and target.stable
      decision = {}
      m = Motion(time_ns=START + i * PERIOD, car_ns=START + i * PERIOD, speed=12., curvature_error=.0001, reason=None)
      assert select_motion_target(scans.targets, m, m.time_ns, lifecycles=scans.lifecycles, decision=decision)[0] is target
      assert decision['selected_slot'] == SLOT
      frozen = scans.continuity
    if i == 4:
      assert scans.targets[0].distance == pytest.approx(103.6) and not scans.targets[0].stable
      assert frozen[0][-1] is True and frozen[0][1] == target.time_ns


@pytest.mark.parametrize('change', ['empty', 'expiry', 'incomplete'])
def test_old_history_is_bounded_and_keeps_its_actual_publication(change):
  scans = tracked_scan()
  old = scans.continuity
  stamp = scans.timing()['continuity_publication_start_ns']
  if change == 'expiry':
    scans.expire_display(scans.deadline_ns + 1)
    assert scans.continuity == () and scans.timing()['continuity_publication_start_ns'] is None
  elif change == 'empty':
    publish(scans, 3, occupied=False)
    assert scans.continuity == ()
  else:
    incomplete = frames(scans, 3)[1:]
    scans.update(START + 3 * PERIOD, incomplete)
    assert scans.continuity == old
    assert scans.timing()['continuity_publication_start_ns'] == stamp
  assert old and old[0][1] == START + PERIOD


def test_candidate_audit_joins_only_supplied_lifecycle_and_keeps_unknown_unknown():
  scans = tracked_scan()
  now = START + 2 * PERIOD
  m = Motion(time_ns=now, car_ns=now, speed=20., curvature_error=.0001, reason=None)
  audit = {}
  select_motion_target(scans.targets, m, now, audit=audit, lifecycles=scans.lifecycles)
  row = audit['candidates'][0]
  assert row['host_generation'] == scans.lifecycles[SLOT].generation
  assert row['reinitialized'] is False and row['consecutive_publication'] is True
  select_motion_target(scans.targets, m, now, audit=audit)
  assert audit['candidates'][0]['host_generation'] is None
  assert audit['candidates'][0]['reinitialized'] is None
  json.dumps(audit, allow_nan=False)


def test_stationary_reference_is_not_restored_if_ui_missed_the_unstable_snapshot():
  scans = RadarMarkerScans()
  # Keep the missed snapshots within the existing 200ms stop-history window.
  # A long gap already clears the baseline independently of generation.
  period = 20_000_000
  for i in range(3):
    scans.update(START + i * period, frames(scans, i))
  now = START + 2 * period
  track = StationaryTrack()
  moving = Motion(time_ns=now, car_ns=now, speed=20., curvature_error=.0001, reason=None)
  select_motion_target(scans.targets, moving, now, stationary=track, lifecycles=scans.lifecycles)
  assert track.target is not None
  # UI/IPC may coalesce the intermediate unstable publication. The generation
  # boundary must still be present on the next stable observation.
  for i in (3, 4):
    scans.update(START + i * period, frames(scans, i, lateral=3.))
  for i in (5, 6, 7):
    scans.update(START + i * period, frames(scans, i))
  assert scans.targets[0].stable
  now = START + 7 * period
  stopped = Motion(time_ns=now, car_ns=now, standstill=True, reason='STOPPED_WITHOUT_RECENT_HEADING')
  assert select_motion_target(scans.targets, stopped, now, stationary=track, lifecycles=scans.lifecycles)[0] is None
  assert track.target is None


def test_timing_history_reaches_worker_json_without_claiming_cached_draw_provenance(scene):
  scans = tracked_scan()
  widget = scene.widget
  widget._snapshot = (*scans.snapshot(), scans.lifecycles, scans.timing())
  widget.draw(scene.rect, scene.renderer, scene.sm)
  context = widget._journal_pending[2]
  timing = context['receiver_observation']['timing']
  assert timing['continuity'] == scans.continuity
  assert timing['continuity_publication_start_ns'] == scans.publication.start_ns
  assert 'not physical target identity or cached draw provenance' in timing['continuity_semantics']
  json.dumps(timing, allow_nan=False)


def test_all_40_histories_and_ipc_stay_bounded(scene, tmp_path):
  scans = RadarMarkerScans()
  for counter in range(3):
    payloads = {}
    for slot, (m0, m1, m2, m3, m4, m5) in enumerate(scans.decoder.layout.slots):
      payloads[m2] = (300 << 28) | (2048 << 39) | (1024 << 51)
      payloads[m4] = ((slot + 1) << 20) | (7 << 16)
    batch = [CanData(a, ((counter & 15) | payloads.get(a, 0)).to_bytes(message.size, 'little'), 1)
             for a, message in sorted(scans.decoder.layout.messages.items())]
    scans.update(NOW - (2 - counter) * PERIOD, [CanData(*f) for f in seal_frames(batch, counter)])
  assert len(scans.continuity) == 40 and all(row[-1] for row in scans.continuity)
  snap = (*scans.snapshot(), scans.lifecycles, scans.timing())
  packet = (marker_receiver.IPC_VERSION, 0, snap, Motion(), {}, {})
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
  pending = scene.widget._journal_pending
  record = bounded_record(pending)
  assert len(json.dumps(record, separators=(',', ':'), allow_nan=False).encode()) < JournalProfile().max_record_bytes
  journal = writer(tmp_path)
  journal._accept(pending)
  journal._finish_file(True)
  saved = [json.loads(line) for line in gzip.open(next((tmp_path / ROUTE).glob('*.jsonl.gz')), 'rt')]
  samples = [row for row in saved if row['kind'] == 'sample']
  assert len(samples) == 1
  timing = samples[0]['context']['receiver_observation']['timing']
  assert timing['continuity_revision'] == 1 and len(timing['continuity']) == 40
