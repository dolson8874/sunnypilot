"""Sampling follows actual worker progress, including omissions and unknown routes."""
import gzip
import json
import pickle
import socket
import struct
import time

import numpy as np
import pytest

from openpilot.selfdrive.ui.landrover.marker_journal import JournalProfile, bounded_record
from openpilot.selfdrive.ui.landrover.marker_journal_process import JournalProcess
from openpilot.selfdrive.ui.landrover.marker_journal_transport import (
  BRIDGE_REVISION, ACK_LIMIT, Receipts, sample_due, sample_signature, compact_pending, encode_receipt,
)
from openpilot.selfdrive.ui.landrover.tests.test_marker_journal import pending, writer, full_slot_pending, ROUTE, STAMP


def acknowledgement(number, journal):
  value = Receipts(); value.feed(encode_receipt(number, journal))
  return value.latest


def test_unknown_route_and_unsupported_signature_disable_early_coalescing(tmp_path):
  journal = writer(tmp_path)
  journal._route_getter = lambda: None
  journal._accept(pending())
  ack = acknowledgement(1, journal)
  assert sample_due(pending(STAMP+100_000_000), journal.profile, ack[2], ack[3])
  journal._last_signature = (np.array([1]),)
  ack = acknowledgement(2, journal)
  assert ack[2:] == (0, None, None, 0, 0)
  assert journal.counts['unavailable_receipts'] == 1


@pytest.mark.parametrize('options', ({}, {'sample_ns':200_000_000, 'transition_ns':50_000_000}))
def test_same_cadence_as_real_writer_with_transitions_and_repeated_times(tmp_path, options):
  journal = writer(tmp_path, **options)
  for offset, slot in ((0,4),(50,4),(100,5),(150,5),(200,4),(200,4),(400,4),(500,9),(600,9)):
    item = pending(STAMP+offset*1_000_000, slot)
    ack = acknowledgement(1, journal)
    due = sample_due(item, journal.profile, ack[2], ack[3])
    written = journal.counts['records']; journal._accept(item)
    assert (journal.counts['records'] != written) == due
  journal._finish_file(True)


def test_compaction_preserves_full_record_and_prunes_only_acknowledged_history():
  data = full_slot_pending()
  instance, snap, context, selection, life = data
  # Large per-history projection audit is intentionally absent from JSON
  # transition rows. Keep it intact on latest draws and in the input snapshot.
  history = tuple((*e[:5], tuple(i._replace(projection={'audit':'x'*1000}) for i in e[5]), *e[6:]) for e in snap[2])
  data = (instance, (snap[0],snap[1],history,*snap[3:]),context,selection,life)
  watermark = history[5][0]
  state = (BRIDGE_REVISION, 1, STAMP, None, instance, watermark, 1)
  reduced, counts = compact_pending(data, state)
  assert bounded_record(data, after_sequence=watermark) == bounded_record(reduced, after_sequence=watermark)
  assert reduced[1][0] is data[1][0] and reduced[2] is context
  assert counts[0] == 6 and counts[1] > 0
  assert all(i.projection is not None for e in data[1][2] for i in e[5])
  assert len(pickle.dumps(reduced,protocol=5)) < len(pickle.dumps(data,protocol=5))
  foreign = (*state[:4], 'other-instance', *state[5:])
  kept,_ = compact_pending(data, foreign)
  assert len(kept[1][2]) == len(data[1][2])


def test_compaction_keeps_exact_audit_value_references_idempotent():
  data = list(pending())
  data[3] = {'sample':{'audit_ns':STAMP,'audit_source':'observer_accepted_publication','motion':{'speed':3.}},
             'decision':{'decision_ns':STAMP,'motion':{'speed':3.}}}
  reduced,_ = compact_pending(tuple(data))
  assert bounded_record(tuple(data)) == bounded_record(reduced)
  assert 'motion' in data[3]['sample'] and reduced[3]['sample']['value_references']['motion']=='selection.decision.motion'


def test_receipt_reassembles_every_split_and_never_waits_on_empty_socket(tmp_path):
  journal = writer(tmp_path); journal._accept(pending()); raw = encode_receipt(1,journal)
  for split in range(len(raw)+1):
    reader = Receipts(); reader.feed(raw[:split]); reader.feed(raw[split:])
    assert reader.latest[2] == STAMP and reader.latest[3] == sample_signature(pending())
  a,b = socket.socketpair();a.settimeout(1.)
  try:
    started = time.monotonic();assert Receipts().read(a) is None
    assert time.monotonic()-started < .05
  finally:a.close();b.close();journal._finish_file(True)


@pytest.mark.parametrize('bad', (struct.pack('!I',ACK_LIMIT+1), struct.pack('!I',0),
                                 struct.pack('!I',2)+b'{}'))
def test_receipt_bounds_and_invalid_shapes(bad):
  with pytest.raises(ValueError):Receipts().feed(bad)


def test_duplicate_receipt_is_rejected(tmp_path):
  journal=writer(tmp_path);journal._accept(pending());raw=encode_receipt(1,journal)
  with pytest.raises(ValueError,match='order'):Receipts().feed(raw+raw)
  journal._finish_file(True)


def wait_for(check):
  until=time.monotonic()+2.
  while not check() and time.monotonic()<until:time.sleep(.005)
  assert check()


def test_actual_child_preselects_without_losing_transition_or_next_sample(tmp_path):
  journal=JournalProcess(directory=tmp_path,profile=JournalProfile(min_free_bytes=0),route=ROUTE)
  journal.start();assert journal.submit(pending())
  wait_for(lambda:journal.counts['acknowledged_inputs']==1)
  assert journal.submit(pending(STAMP+100_000_000))
  wait_for(lambda:journal.counts['coalesced_draws']==1)
  assert journal.submit(pending(STAMP+150_000_000,slot=9))
  wait_for(lambda:journal.counts['acknowledged_inputs']==2)
  assert journal.submit(pending(STAMP+250_000_000,slot=9))
  wait_for(lambda:journal.counts['coalesced_draws']==2)
  assert journal.submit(pending(STAMP+350_000_000,slot=9))
  journal.close()
  assert journal.last_error is None and journal.state=='stopped'
  rows=[json.loads(v) for p in (tmp_path/ROUTE).glob('*.jsonl.gz') for v in gzip.open(p,'rt')]
  assert [r['draw_ns'] for r in rows if r['kind']=='sample']==[STAMP,STAMP+150_000_000,STAMP+350_000_000]
  status=json.loads((tmp_path/ROUTE/'journal-status.json').read_text())
  assert status['complete'] and status['counts']['coalesced_draws']==status['counts']['bridge_coalesced_draws']==2
  assert journal.counts['sent']==3


def test_lagged_receipt_fast_batch_falls_back_to_worker_cadence(tmp_path):
  journal=JournalProcess(directory=tmp_path,profile=JournalProfile(min_free_bytes=0,transition_ns=50_000_000),route=ROUTE)
  for offset,slot in ((0,4),(50,5),(100,4),(200,5),(250,5),(400,5)):
    assert journal.submit(pending(STAMP+offset*1_000_000,slot))
  journal.start();journal.close()
  assert journal.last_error is None
  rows=[json.loads(v) for p in (tmp_path/ROUTE).glob('*.jsonl.gz') for v in gzip.open(p,'rt')]
  assert [r['draw_ns'] for r in rows if r['kind']=='sample']==[STAMP,STAMP+50_000_000,STAMP+100_000_000,STAMP+200_000_000,STAMP+400_000_000]
  status=json.loads((tmp_path/ROUTE/'journal-status.json').read_text());assert status['counts']['coalesced_draws']==1
