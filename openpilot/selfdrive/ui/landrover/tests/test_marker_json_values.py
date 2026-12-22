"""04a scalar/record failures must not disable the independent journal."""
import gzip
import json

import numpy as np
import pytest

from openpilot.selfdrive.ui.landrover.marker_json import JsonValueError, json_ready
from openpilot.selfdrive.ui.landrover.marker_journal import JournalProfile
from openpilot.selfdrive.ui.landrover.marker_journal_process import JournalProcess
from openpilot.selfdrive.ui.landrover.tests.test_marker_journal import pending, writer, ROUTE, STAMP
from openpilot.selfdrive.ui.landrover.tests.test_marker_projection import surface, project


def changed_pending(stamp=STAMP, *, projection=None, context=None):
  value = list(pending(stamp))
  snapshot = list(value[1]); latest = list(snapshot[0]); items = list(latest[8])
  if projection is not None:
    items[1] = items[1]._replace(projection=projection)
  latest[8] = tuple(items); snapshot[0] = tuple(latest); value[1] = tuple(snapshot)
  value[2] = {**value[2], **(context or {})}
  return tuple(value)


def records(folder):
  return [json.loads(line) for path in (folder/ROUTE).glob('*.jsonl.gz') for line in gzip.open(path, 'rt')]


def test_numpy_scalars_preserve_values_and_nonfinite_unknown_without_mutation():
  original = {'stds': (np.float32(.35), np.float64(.25)), 'int': np.uint32(4294967295),
              'valid': np.bool_(True), 'bad': [np.float32('nan'), float('inf')]}
  result = json_ready(original)
  assert result == {'stds': [float(np.float32(.35)), .25], 'int': 4294967295, 'valid': True, 'bad': [None, None]}
  json.dumps(result, allow_nan=False)
  assert isinstance(original['stds'][0], np.float32) and np.isnan(original['bad'][0])


@pytest.mark.parametrize('bad', [np.array([1.]), complex(1, 2), object(), {np.int64(2): 1}, {float('nan'): 1}])
def test_unsupported_values_have_bounded_explicit_field_path(bad):
  with pytest.raises(JsonValueError) as raised:
    json_ready({'audit': bad})
  assert raised.value.path.startswith('$.audit') and len(str(raised.value)) < 300


def test_cycles_depth_and_node_count_are_bounded():
  cycle = []; cycle.append(cycle)
  for value in (cycle, [0]*65537):
    with pytest.raises(JsonValueError, match='limit exceeded'):
      json_ready(value)


def test_actual_ground_consensus_with_renderer_float32_edges_is_json_ready():
  # ModelRenderer stores edge stds as float32; plain float64 fixtures missed it.
  s = surface(end=1.843, probabilities=(.1,)*4, stds=(.4,)*4)
  x = np.array([0., 10., 30.])
  s.edges = [(np.column_stack((x, np.full(3, y), np.full(3, 1.4))), std)
             for y, std in zip((-5., 5.), np.array([.2, .2], dtype=np.float32), strict=True)]
  point, audit = project(s)
  assert point is not None and 'lateral_enclosure_stds' in audit
  assert all(type(v) is float for v in audit['lateral_enclosure_stds'])
  json.dumps(audit, allow_nan=False)


def test_float32_in_size_check_projection_and_context_survives_real_writer(tmp_path):
  journal = writer(tmp_path)
  journal._accept(changed_pending(projection={'std': np.float32(.35)}, context={'count': np.uint32(8)}))
  journal._finish_file(True)
  row = next(r for r in records(tmp_path) if r['kind'] == 'sample')
  assert row['render']['latest']['items'][1]['projection']['std'] == float(np.float32(.35))
  assert row['context']['count'] == 8 and row['json_value_revision'] == 1
  assert not journal.counts['serialization_errors']


@pytest.mark.parametrize('phase', ('assemble', 'normalize'))
def test_bad_record_is_omitted_then_next_record_is_written(tmp_path, phase):
  bad = {'unsupported': np.array([1.])}
  journal = writer(tmp_path)
  journal._accept(changed_pending(**({'projection': bad} if phase == 'assemble' else {'context': bad})))
  journal._accept(pending(STAMP+200_000_000))
  journal._finish_file(True)
  rows = records(tmp_path)
  omitted = next(r for r in rows if r['kind'] == 'omission')
  assert omitted['record_error']['phase'] == phase and 'unsupported' in omitted['record_error']['field']
  assert omitted['reason'] == 'UNSERIALIZABLE_RECORD'
  assert sum(r['kind'] == 'sample' for r in rows) == 1
  assert journal.counts['serialization_errors'] == 1 and journal.counts[phase+'_errors'] == 1
  assert not journal.counts['write_errors'] and not journal.counts['worker_errors']
  status = json.loads((tmp_path/ROUTE/'journal-status.json').read_text())
  assert status['complete'] and status['error'] is None
  assert status['last_record_error'] == omitted['record_error']


def test_omission_messages_are_rate_limited_and_last_error_is_retained(tmp_path, monkeypatch):
  calls = []
  monkeypatch.setattr('openpilot.selfdrive.ui.landrover.marker_journal.cloudlog.event', lambda *a, **k: calls.append((a, k)))
  journal = writer(tmp_path)
  for i in range(27):
    journal._accept(changed_pending(STAMP+i*200_000_000, context={'bad': np.array([1.])}))
  journal._finish_file(True)
  errors = [k for a, k in calls if a[0] == 'defender_marker_record_omitted']
  assert len(errors) == 2 and journal.counts['serialization_errors'] == 27
  assert journal.last_record_error['draw_ns'] == STAMP+26*200_000_000


def test_real_child_keeps_stream_after_invalid_projection_and_context(tmp_path):
  journal = JournalProcess(directory=tmp_path, profile=JournalProfile(min_free_bytes=0), route=ROUTE)
  for i, change in enumerate(({'projection': {'std': np.float32(.35)}},
                              {'projection': {'bad': np.array([1.])}},
                              {'context': {'bad': np.array([1.])}}, {})):
    assert journal.submit(changed_pending(STAMP+i*200_000_000, **change))
  journal.start(); journal.close()
  assert journal.last_error is None and journal.state == 'stopped' and journal.process.returncode == 0
  rows = records(tmp_path)
  assert [r['kind'] for r in rows] == ['header', 'sample', 'omission', 'omission', 'sample', 'end']
  status = json.loads((tmp_path/ROUTE/'journal-status.json').read_text())
  assert status['complete'] and status['counts']['serialization_errors'] == 2
  assert status['counts'].get('write_errors', 0) == status['counts'].get('worker_errors', 0) == 0
