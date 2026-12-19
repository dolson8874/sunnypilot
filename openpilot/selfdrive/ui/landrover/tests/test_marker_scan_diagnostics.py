"""Missing-member provenance and recovery measurement cannot authorize a target."""
import gzip
import json
from types import SimpleNamespace as NS
from unittest.mock import patch

import pytest

from opendbc.car.landrover.radar_interface import RadarScanDecoder, SCAN_TIMEOUT_NS
from openpilot.selfdrive.ui.onroad.defender_radar import RadarMarkerScans, RADAR_DBC_NAME
from openpilot.selfdrive.ui.landrover.marker_receiver import OrderedReceiver
from openpilot.selfdrive.ui.landrover.marker_scan_diagnostics import HISTORY_LIMIT, MISSING_LIMIT
from openpilot.selfdrive.ui.landrover.radar_motion import Motion
from openpilot.selfdrive.ui.tests.test_defender_radar_lifecycle import scan_frames, START, PERIOD, SLOT


def update(core, counter, *, omit=None):
  now = START+counter*PERIOD
  core.set_motion(Motion(time_ns=now, car_ns=now, speed=20., curvature_error=.00001, reason=None))
  frames = scan_frames(core.decoder, counter)
  msg = NS(logMonoTime=now, valid=True,
           can=[NS(address=a, dat=d, src=b) for a, d, b in frames if a != omit])
  with patch('openpilot.selfdrive.ui.landrover.marker_receiver.time.monotonic_ns', return_value=now):
    core.consume(msg, now)
  return now


def test_missing_other_slot_is_named_without_accepting_partial_or_changing_decoder():
  scans, native = RadarMarkerScans(), RadarScanDecoder(RADAR_DBC_NAME, capture_slot_metadata=True)
  missing = scans.decoder.layout.slots[29][4]
  for i in range(8):
    stamp = START+i*PERIOD
    frames = [f for f in scan_frames(scans, i) if not (i == 3 and f[0] == missing)]
    scans.update(stamp, frames, processed_ns=stamp+15_000_000)
    native.update([(stamp, frames)])
    assert scans.decoder.last_result == native.last_result
    assert scans.decoder.result_counts == native.result_counts
    assert (scans.decoder.latest.start_ns if scans.decoder.latest else None) == (native.latest.start_ns if native.latest else None)
    if i == 4:
      report = scans.timing()['scan_diagnostics']
      rejected = report['history'][-1]
      assert rejected['reason'] == 'MISSING_MEMBERS'
      assert rejected['missing'] == (('RadarSlot_29_M4', 29, 4),)
      assert rejected['missing_count'] == 1 and rejected['missing_omitted'] == 0
      assert rejected['received_members'] == rejected['expected_members']-1
      assert rejected['event_to_process_ns'] == 15_000_000
      assert rejected['closed_ns'] == stamp and rejected['time_kind'] == 'next_header'
      assert scans.publication.start_ns != START+3*PERIOD


def test_missing_list_history_and_json_size_are_bounded_and_no_raw_payload_is_recorded():
  scans = RadarMarkerScans()
  header = scans.decoder.layout.scan_header
  for i in range(100):
    stamp = START+i*PERIOD
    frames = [f for f in scan_frames(scans, i) if f[0] == header]
    scans.update(stamp, frames, processed_ns=stamp+1)
  report = scans.timing()['scan_diagnostics']
  assert len(report['history']) == HISTORY_LIMIT
  assert report['sequence'] == 99
  assert report['history_evictions'] == 99-HISTORY_LIMIT
  assert all(len(row['missing']) == MISSING_LIMIT for row in report['history'])
  assert all(row['missing_count'] == 246 and row['missing_omitted'] == 246-MISSING_LIMIT for row in report['history'])
  encoded = json.dumps(report, allow_nan=False)
  assert len(encoded) < 6000
  assert 'payload' not in encoded and 'raw_bytes' not in encoded


def test_unrelated_empty_event_does_not_create_a_scan_timeout_or_false_diagnostic():
  scans = RadarMarkerScans()
  frames = scan_frames(scans, 0)
  scans.update(START, frames[:64], processed_ns=START)
  scans.update(START+10_000_000_000, [], processed_ns=START+10_000_000_000)
  assert scans.decoder.diagnostics()['sequence'] == 0
  scans.update(START+SCAN_TIMEOUT_NS+1, frames[64:65], processed_ns=START+10_000_000_000)
  result = scans.decoder.diagnostics()['history'][-1]
  assert result['reason'] == 'SCAN_TIMEOUT' and result['closed_ns'] is None
  assert result['processed_ns'] != result['observed_ns']


def test_external_expire_does_not_relabel_the_previous_processing_time():
  scans = RadarMarkerScans()
  scans.update(START, scan_frames(scans, 0)[:64], processed_ns=START+1)
  scans.expire(START+SCAN_TIMEOUT_NS+1)
  result = scans.decoder.diagnostics()['history'][-1]
  assert result['reason'] == 'SCAN_TIMEOUT'
  assert result['processed_ns'] is None and result['event_to_process_ns'] is None


def test_recovery_distinguishes_stability_from_emphasis_and_repeated_publications():
  core = OrderedReceiver(epoch=(7, START))
  missing = core.decoder.decoder.layout.slots[29][4]
  states = []
  for i in range(10):
    now = update(core, i, omit=missing if i == 4 else None)
    proof = core.qualification()
    states.append(core.snapshot(now)[8]['acceptance_recovery'])
    for _ in range(3):
      core.observe_accepted(now)
    assert core.qualification() == proof
  # Partial scan 4 is rejected at header 5. Scans 5/6/7 must recover normally.
  recovering = [p['current'] for p in states[6:9]]
  assert [r['accepted_scans_after_loss'] for r in recovering] == [1, 2, 3]
  assert [r['qualification_count'] for r in recovering] == [0, 1, 2]
  assert recovering[0]['emphasized_slot'] is None
  assert recovering[1]['emphasized_slot'] is None
  assert recovering[2]['emphasized_slot'] == SLOT
  assert recovering[2]['normal_to_now_ns'] == 2*PERIOD
  assert recovering[2]['loss_to_now_ns'] == 3*PERIOD
  assert len(states[9]['history']) == 1


@pytest.mark.parametrize('reason', ['INVALID_MOTION_INPUT', 'STALE_MOTION_INPUT'])
def test_recovery_instrumentation_cannot_restore_a_cleared_qualification(reason):
  core = OrderedReceiver(epoch=(7, START))
  for i in range(5):
    update(core, i)
  assert core.qualification()['count'] == 2
  core.set_motion(Motion(reason=reason))
  assert core.qualification()['count'] == 0
  assert core.qualification()['reason'] == reason


def test_scan_diagnostics_and_recovery_survive_the_existing_json_writer(tmp_path):
  from openpilot.selfdrive.ui.landrover.tests.test_marker_journal import pending, writer, ROUTE
  core = OrderedReceiver(epoch=(7, START))
  missing = core.decoder.decoder.layout.slots[29][4]
  for i in range(6):
    now = update(core, i, omit=missing if i == 4 else None)
  timing = core.snapshot(now)[8]
  record = pending()
  record[2]['receiver_observation'] = {'timing': timing}
  journal = writer(tmp_path)
  journal._accept(record)
  journal._finish_file(True)
  path = next((tmp_path / ROUTE).glob('*.jsonl.gz'))
  with gzip.open(path, 'rt') as stream:
    result = next(json.loads(row) for row in stream if json.loads(row).get('kind') == 'sample')
  recorded = result['context']['receiver_observation']['timing']
  assert recorded['scan_diagnostics']['history'][-1]['missing'] == [['RadarSlot_29_M4', 29, 4]]
  assert recorded['acceptance_recovery']['current'] is None
  assert recorded['scan_diagnostics']['history'][-1]['reason'] == 'MISSING_MEMBERS'
