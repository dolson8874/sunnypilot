import json
import gzip
import time

import pytest

from openpilot.selfdrive.ui.landrover.marker_diagnostics import Element, Item, RenderDiagnostics, Source
from openpilot.selfdrive.ui.landrover.marker_journal import MarkerJournal, JournalProfile, bounded_record, OWNER
from openpilot.selfdrive.ui.landrover.recording_mode import explicit_recording_mode
from openpilot.selfdrive.ui.onroad.defender_radar import Target, SlotObservation
from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode

ROUTE = '00000031--eb1374fb6b'
STAMP = 10_000_000_000


@pytest.mark.parametrize('values', [{'queue_size': 0}, {'queue_size': 100}, {'max_record_bytes': 131073},
                                    {'transition_ns': 0}, {'max_total_bytes': 0}])
def test_profile_cannot_enable_unbounded_queue_or_records(values):
  with pytest.raises(ValueError):
    JournalProfile(**values)


def pending(stamp=STAMP, slot=4, *, gate=None, instance='test', generation=1):
  diagnostics = RenderDiagnostics()
  diagnostics.instance = instance
  target = Target(stamp - 20_000_000, 25., .2, -1., slot=slot, valid_until_ns=stamp + 100_000_000)
  model = Target(stamp - 5_000_000, 30., .2, -1.)
  element = Element(True, None, '25  -1.0', (100., 100.), (90., 70., 30., 20.))
  items = (Item('model', model, triangle=element, numbers=element),
           Item('radar', target, Source(None, (target.time_ns, stamp - 10, stamp - 5, stamp - 1)),
                triangle=element, label=element, numbers=element))
  diagnostics.record(stamp, model.time_ns, stamp - 2, stamp - 1, True, True, None, items, gate=gate)
  selection = {'decision': {'decision_ns': stamp - 1, 'selected_slot': slot, 'selection_reason': 'NEAREST_STABLE',
                             'pairing_reason': 'MULTIPLE_CANDIDATES', 'paired': False},
               'sample': {'audit_ns': stamp - 1, 'candidates': [{'slot': slot, 'reason': 'ELIGIBLE'}]}}
  context = {'camera': None, 'viewport': None, 'colors_rgba': {'radar': [0, 220, 255, 255]}}
  return (instance, diagnostics.snapshot(), context, selection, (('radar', slot, (slot, generation)),))


def writer(tmp_path, **options):
  profile = JournalProfile(min_free_bytes=0, **options)
  journal = MarkerJournal(directory=tmp_path, route_getter=lambda: ROUTE, profile=profile, metadata_getter=lambda: {'test': True})
  journal._source = {'test': True}
  return journal


def test_json_preserves_source_times_units_and_actual_results_without_claiming_identity():
  record = bounded_record(pending())
  assert record['context']['camera'] is None
  assert record['lead_distance_comparison']['model_minus_radar_m'] == 5.
  assert record['lead_distance_comparison']['additional_distance_correction_m'] == 0
  assert record['lead_distance_comparison']['same_physical_vehicle'] is None
  assert record['lead_distance_comparison']['time_difference_ms'] == 15
  assert record['render']['latest']['distance_unit'] == 'm'
  assert record['render']['latest']['items'][1]['source'][1][0] == STAMP - 20_000_000
  assert record['selection']['decision']['paired'] is False
  assert record['source_lifecycles'][0][2][1] == 1
  assert 'not_final_screen' in record['semantics']
  json.dumps(record, allow_nan=False)


def full_slot_pending():
  diagnostics = RenderDiagnostics()
  element = Element(True, None, '39', (1000., 500.), (980., 460., 45., 40.))
  for i in range(20):
    stamp = STAMP + i * 50_000_000
    items = tuple(Item('surrounding', Target(stamp - 10, 20. + slot, .3, -1., slot=slot),
                       label=element if slot != i else Element(False, 'NO_LABEL_SPACE'),
                       projected_anchor=(1000. + slot, 500.)) for slot in range(40))
    observations = tuple(SlotObservation(i, 'occupied', None, item.target, None) for i, item in enumerate(items))
    diagnostics.record(stamp, stamp - 5, stamp - 3, stamp - 2, True, False, None, items,
                       all_slots=True, surrounding_enabled=True, slots=observations)
  selection = {'decision': {'selected_slot': 0, 'decision_ns': stamp - 2},
               'sample': {'audit_ns': stamp - 2, 'candidates': [{'slot': i, 'reason': 'ELIGIBLE',
                 'stable': True, 'distance_m': 20. + i, 'm2_age_ms': 0.01, 'm3_age_ms': 0.02,
                 'model_numeric': {'dt_s': .01, 'range_residual_m': .3, 'speed_residual_mps': .2}} for i in range(40)]}}
  return diagnostics.instance, diagnostics.snapshot(), {'camera': None}, selection, ()


def test_all_40_current_results_and_candidate_reasons_fit_the_json_budget():
  record = bounded_record(full_slot_pending())
  assert not record['render']['latest_omitted']
  assert len(record['render']['latest']['items']) == 40
  assert len(record['selection']['sample']['candidates']) == 40
  assert len(json.dumps(record).encode()) < JournalProfile().max_record_bytes


def test_sampling_5hz_and_major_transition_cap_are_separate_from_draw_frequency(tmp_path):
  journal = writer(tmp_path)
  for i in range(21):
    journal._accept(pending(STAMP + i * 50_000_000))
  journal._finish_file(True)
  assert journal.counts['records'] == 6
  assert journal.counts['coalesced_draws'] == 15
  rows = [json.loads(s) for s in gzip.open(next((tmp_path / ROUTE).glob('*.jsonl.gz')), 'rt').read().splitlines()]
  assert [r['draw_ns'] for r in rows if r['kind'] == 'sample'] == [STAMP + i * 200_000_000 for i in range(6)]
  assert rows[0]['kind'] == 'header' and rows[-1]['complete']


def test_major_changes_and_rotation_are_bounded(tmp_path):
  journal = writer(tmp_path, segment_ns=250_000_000)
  for i in range(11):
    journal._accept(pending(STAMP + i * 50_000_000, slot=i))
  journal._finish_file(True)
  assert journal.counts['records'] == 6
  assert len(list((tmp_path / ROUTE).glob('*.jsonl.gz'))) == 2
  assert not list((tmp_path / ROUTE).glob('*.partial.jsonl.gz'))


def test_queue_drop_is_nonblocking_and_does_not_run_any_file_or_encoder_operation(tmp_path):
  journal = writer(tmp_path, queue_size=1)
  assert journal.submit(pending())
  start = time.monotonic()
  assert not journal.submit(pending())
  assert time.monotonic() - start < .1
  assert journal.counts['queue_drops'] == 1
  assert not list(tmp_path.iterdir())


def test_oversize_sample_leaves_an_explicit_omission_record(tmp_path):
  journal = writer(tmp_path, max_record_bytes=100)
  journal._accept(pending())
  journal._finish_file(True)
  rows = [json.loads(s) for s in gzip.open(next((tmp_path / ROUTE).glob('*.jsonl.gz')), 'rt').read().splitlines()]
  assert rows[1]['kind'] == 'omission' and rows[1]['reason'] == 'RECORD_BYTE_LIMIT'
  assert rows[-1]['counts']['oversize_records'] == 1


def test_writer_failure_disables_only_journal_and_reports_queue_loss(tmp_path, monkeypatch):
  journal = writer(tmp_path)
  def fail(*args):
    raise OSError('injected disk failure')
  monkeypatch.setattr(journal, '_accept', fail)
  journal.submit(pending())
  journal.start()
  journal.close()
  assert not journal._thread.is_alive()
  assert journal.counts['write_errors'] == 1
  assert 'injected disk failure' in journal.last_error
  assert not journal.submit(pending())
  assert journal.counts['disabled_samples'] == 1


def test_shutdown_drains_and_completes_json_without_a_video(tmp_path):
  journal = writer(tmp_path)
  journal.submit(pending())
  journal.start()
  journal.close()
  assert not journal._thread.is_alive()
  assert journal.counts['records'] == 1
  state = json.loads((tmp_path / ROUTE / 'journal-status.json').read_text())
  assert state['complete'] and state['kind'] == OWNER
  assert not list(tmp_path.rglob('*.mp4'))


def test_unknown_route_is_not_guessed(tmp_path, monkeypatch):
  journal = writer(tmp_path)
  journal._route_getter = lambda: None
  journal._accept(pending())
  assert journal.counts['unknown_route_samples'] == 1 and not list(tmp_path.iterdir())
  events = []
  monkeypatch.setattr('openpilot.selfdrive.ui.landrover.marker_journal.cloudlog.event', lambda *a, **kw: events.append((a, kw)))
  journal.submit(pending(STAMP + 200_000_000))
  journal.start()
  journal.close()
  assert events[-1][0][0] == 'defender_marker_journal_finished'
  assert events[-1][1]['counters']['unknown_route_samples'] == 2
  assert not list(tmp_path.rglob('*.jsonl.gz'))


def test_retention_removes_only_completed_owned_older_routes(tmp_path):
  old = writer(tmp_path)
  old._accept(pending())
  old._finish_file(True)
  protected = tmp_path / 'unowned'; protected.mkdir(); (protected / 'keep').write_text('keep')
  new = writer(tmp_path, max_total_bytes=1)
  new._route = '00000032--eb1374fb6b'
  new._folder = tmp_path / new._route
  new._retention()
  assert not (tmp_path / ROUTE).exists() and (protected / 'keep').exists()


def test_partial_and_unrecognized_files_are_never_pruned(tmp_path):
  journal = writer(tmp_path)
  journal._accept(pending())
  journal._finish_file(False)
  journal._folder = None
  journal.profile = JournalProfile(min_free_bytes=0, max_total_bytes=1)
  with pytest.raises(OSError):
    journal._retention()
  assert list((tmp_path / ROUTE).glob('*.partial.jsonl.gz'))


@pytest.mark.parametrize('old,new', [('off', 'off'), ('on', 'on'), ('markers', 'off'), ('bad', 'off')])
def test_recording_default_migration_preserves_explicit_on(old, new):
  class Params:
    value = old
    def get(self, *args, **kwargs):
      return self.value
    def put(self, key, value, **kwargs):
      self.value = value
  params = Params()
  assert explicit_recording_mode(params) == RecordingMode(new)
  if old == 'markers':
    assert params.value == 'off'
