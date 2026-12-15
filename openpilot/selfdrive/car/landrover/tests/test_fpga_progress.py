"""Overall progress and parser ordering tests; no USB/JTAG hardware."""
from copy import deepcopy

import pytest

from openpilot.selfdrive.car.landrover.fpga.progress import JobProgress, read_progress
from openpilot.selfdrive.car.landrover.fpga.programmer import ProgressDecoder


def ready():
  model = JobProgress('program')
  model.prepare_done()
  token = model.begin('probe')
  model.feed(token, 'loading_helper', 100)
  model.end(token)
  return model


def status(model):
  return {'operation': 'program', 'progress': model.snapshot(), 'local_update_complete': model.finished}


def test_all_stages_fill_one_bar_once_and_never_claim_success_from_tool_hundred():
  model = JobProgress('program')
  values = [model.overall]
  model.prepare_done(); values.append(model.overall)
  for scope, events in [('probe', [('loading_helper', 30), ('loading_helper', 100)]),
                        ('program', [('erasing', 100), ('writing', 50), ('writing', 100), ('tool_verify', 100)]),
                        ('readback', [('readback', 100)]), ('reboot', [])]:
    token = model.begin(scope); values.append(model.overall)
    for stage, percent in events:
      assert model.feed(token, stage, percent)
      values.append(model.overall)
      assert model.overall < 100 and not model.finished
    model.end(token); values.append(model.overall)
  assert model.overall == 99.9
  model.finish(); values.append(model.overall)
  assert values == sorted(values) and values.count(100) == 1
  assert model.completed == 7 and read_progress(status(model))['finished']


def test_work_stage_percent_is_not_time_or_the_tool_local_percent():
  model = ready(); token = model.begin('program')
  model.feed(token, 'erasing', 100)
  model.feed(token, 'writing', 50)
  assert model.overall == 50.0  # Three whole stage intervals plus half the fourth, out of seven.
  assert model.snapshot()['step'] == 4 and model.completed == 2


def test_probe_one_byte_read_is_not_the_final_readback():
  model = JobProgress('program'); model.prepare_done(); token = model.begin('probe')
  before = model.snapshot()
  assert not model.feed(token, 'readback', 100) and model.snapshot() == before
  assert model.feed(token, 'loading_helper', 50)
  assert model.snapshot()['step'] == 2


def test_duplicate_delayed_and_wrong_call_events_do_not_rewind_or_skip_stages():
  model = ready(); token = model.begin('program')
  assert not model.feed(token, 'tool_verify', 100)
  assert model.feed(token, 'erasing', 100)
  assert model.feed(token, 'writing', 80)
  before = model.snapshot()
  for stage, percent in [('writing', 20), ('writing', 80), ('erasing', 100), ('loading_helper', 100)]:
    assert not model.feed(token, stage, percent) and model.snapshot() == before
  model.end(token)
  new = model.begin('readback'); before = model.snapshot()
  assert not model.feed(token, 'tool_verify', 100) and model.snapshot() == before
  assert model.feed(new, 'readback', 20)


@pytest.mark.parametrize('cut', range(len(b'\x1b[32m\rErasing: [==] 100%\rWriting: [==] 50.00%') + 1))
def test_every_split_ansi_and_cr_uses_committed_decoder_without_resetting_overall(cut):
  payload = b'\x1b[32m\rErasing: [==] 100%\rWriting: [==] 50.00%'
  model = ready(); token = model.begin('program')
  decoder = ProgressDecoder(lambda stage, value: model.feed(token, stage, value))
  decoder.feed(payload[:cut]); decoder.feed(payload[cut:])
  assert model.overall == 50.0 and model.snapshot()['stage'] == 'write'


def test_late_stderr_output_cannot_rewind_the_stdout_stage():
  model = ready(); token = model.begin('program')
  callback = lambda stage, value: model.feed(token, stage, value)
  stdout, stderr = ProgressDecoder(callback), ProgressDecoder(callback)
  stdout.feed(b'\rErasing: [] 100%\rWriting: [] 80%')
  before = model.overall
  stderr.feed(b'\rWriting: [] 20%\rErasing: [] 100%')
  assert model.overall == before and model.snapshot()['stage'] == 'write'


@pytest.mark.parametrize('value', [-1, 101, float('nan'), float('inf'), True, '50', None])
def test_invalid_native_progress_never_changes_the_job(value):
  model = ready(); token = model.begin('program'); before = model.snapshot()
  assert not model.feed(token, 'erasing', value) and model.snapshot() == before


def test_tool_hundred_then_failure_freezes_below_complete_and_stops_callbacks():
  model = ready(); token = model.begin('program')
  for stage in ('erasing', 'writing', 'tool_verify'): model.feed(token, stage, 100)
  before = model.overall; model.fail()
  assert before == model.overall < 100
  assert not model.feed(token, 'tool_verify', 100)
  with pytest.raises(ValueError): model.finish()
  assert read_progress(status(model))['failed']


def test_reset_is_a_new_job_with_a_new_id_not_a_new_stage_or_timestamp():
  one, two = ready(), JobProgress('program')
  assert one.job_id != two.job_id and two.overall == 0 and one.overall > 0


@pytest.mark.parametrize('operation,scopes', [('verify', ['probe', 'readback', 'reboot']), ('reboot', ['probe', 'reboot'])])
def test_guarded_internal_operations_do_not_invent_a_write_stage(operation, scopes):
  model = JobProgress(operation); model.prepare_done()
  for scope in scopes: model.end(model.begin(scope))
  model.finish()
  assert 'write' not in model.plan and model.overall == 100


@pytest.mark.parametrize('field,value', [('schema', True), ('step', 8), ('step', True), ('total', 4), ('stage', 'write'),
                                       ('completed_steps', 7), ('overall_percent', 100), ('overall_percent', -1),
                                       ('step_percent', float('nan')), ('finished', 'true'), ('failed', 1), ('job_id', 'old')])
def test_malformed_or_old_receipts_cannot_supply_an_overall_percentage(field, value):
  model = ready(); model.begin('program')
  data = deepcopy(status(model)); data['progress'][field] = value
  assert read_progress(data) is None
  assert read_progress({'operation': [], 'progress': model.snapshot()}) is None
  assert read_progress({'phase': 'programming', 'percent': 100}) is None


def test_real_failed_tool_progress_does_not_certify_the_job():
  import sys
  from openpilot.selfdrive.car.landrover.fpga.programmer import run_tool, ToolError
  model = ready(); token = model.begin('program')
  code = "import sys; print('Erasing: [] 100%\\rWriting: [] 100%\\rReading: [] 100%', flush=True); sys.exit(1)"
  with pytest.raises(ToolError):
    run_tool([sys.executable, '-c', code], lambda: None, timeout=3.,
             progress=lambda stage, value: model.feed(token, stage, value))
  model.fail()
  assert model.overall < 100 and not model.finished



def test_old_job_callback_cannot_match_the_next_jobs_first_scope():
  old, new = JobProgress('program'), JobProgress('program')
  old.prepare_done(); old_token = old.begin('probe')
  new.prepare_done(); new_token = new.begin('probe')
  before = new.snapshot()
  assert old_token != new_token
  assert not new.feed(old_token, 'loading_helper', 100) and new.snapshot() == before
  assert new.feed(new_token, 'loading_helper', 25)
