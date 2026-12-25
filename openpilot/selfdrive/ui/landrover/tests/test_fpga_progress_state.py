"""Exercise the UI with worker receipts, including the normal maintenance latch."""
import json

import pytest

from openpilot.selfdrive.car.landrover.fpga import maintenance, programmer, worker
from openpilot.selfdrive.car.landrover.fpga.progress import JobProgress
from openpilot.selfdrive.car.landrover.tests.test_fpga_update import job_setup as _job_setup
from openpilot.selfdrive.ui.landrover.tests.test_fpga import panel as _panel


panel, job_setup = _panel, _job_setup


@pytest.fixture
def reports(monkeypatch):
  records = []
  write_json = worker.write_json

  def capture(path, value):
    write_json(path, value)
    if path.name == 'status.json':
      records.append(json.loads(json.dumps(value)))

  monkeypatch.setattr(worker, 'write_json', capture)
  return records


def rgba(color):
  return color.r, color.g, color.b, color.a


def test_normal_worker_latch_keeps_stage_percent_and_neutral_background(panel, job_setup, reports):
  view, _, popen, _ = panel
  factory, events, _, _, _ = job_setup
  job = factory()
  job.run('program', '1-2', programmer.Device('1-2', 'test', 1, 3).token)
  active = [r for r in reports if r['phase'] in maintenance.ACTIVE_PHASES]
  protected = [r for r in active if r['recovery_required']]
  assert {'programming', 'verifying', 'rebooting'} <= {r['phase'] for r in protected}
  values = []
  for status in active:
    before = json.dumps(status, sort_keys=True)
    view.status = status
    assert view.progress_state() == 'running'
    assert view.progress_text().startswith('Overall ')
    assert 'failed' not in view.progress_text().lower() and not view.footer_text()
    assert rgba(view.progress_color()) == (25, 105, 180, 255)
    assert rgba(view.progress_background()) == (50, 55, 65, 255)
    values.append(view.progress_value())
    assert json.dumps(status, sort_keys=True) == before
  assert values == sorted(values) and all(v < 100 for v in values)
  assert [e for e in events if e != 'guard'] == ['probe', 'program', 'verify', 'reboot']
  assert not maintenance.blocked(job.directory)
  assert reports[-1]['local_update_complete'] and reports[-1]['image_verified']
  assert not reports[-1]['boot_verified'] and not reports[-1]['recovery_required']
  popen.assert_not_called()


@pytest.mark.parametrize('method', ['program', 'verify', 'reboot'])
def test_real_worker_failure_receipts_stay_red_and_keep_the_cause(panel, job_setup, reports, monkeypatch, method):
  view, _, popen, _ = panel
  factory, _, _, _, adapter = job_setup

  def fail(*args):
    raise programmer.ToolError('simulated ' + method + ' failure')

  monkeypatch.setattr(adapter, method, fail)
  job = factory()
  with pytest.raises(programmer.ToolError):
    job.run('program', '1-2', programmer.Device('1-2', 'test', 1, 3).token)
  view.status = reports[-1]
  assert view.status['phase'] == 'recovery_required' and maintenance.blocked(job.directory)
  assert view.progress_state() == 'failed'
  assert 'failed' in view.progress_text().lower()
  assert 'simulated ' + method + ' failure' in view.footer_text()
  assert rgba(view.progress_color()) == (170, 45, 35, 255)
  assert rgba(view.progress_background()) == (70, 30, 30, 255)
  assert view.progress_value() < 100 and not view.current_completion()
  popen.assert_not_called()


@pytest.mark.parametrize('old_boot', [False, True])
@pytest.mark.parametrize('marker', [False, True])
def test_stopped_or_old_boot_job_does_not_stay_blue(panel, tmp_path, old_boot, marker):
  view, _, popen, _ = panel
  directory = tmp_path / 'interrupted'
  maintenance.write_json(directory / 'status.json', {
    'phase': 'programming', 'operation': 'program',
    'boot_id': 'old-boot' if old_boot else maintenance.boot_id(),
  })
  if marker:
    maintenance.write_json(directory / 'maintenance.json', {'verified': False})
  view.status = maintenance.read_status(directory)
  assert view.status['phase'] == ('recovery_required' if marker else 'failed')
  assert view.progress_state() == 'failed'
  assert rgba(view.progress_color()) == (170, 45, 35, 255)
  assert rgba(view.progress_background()) == (70, 30, 30, 255)
  assert 'interrupted' in view.footer_text()
  popen.assert_not_called()


def test_failed_progress_is_not_covered_by_an_active_phase(panel):
  view, _, _, _ = panel
  progress = JobProgress('program')
  progress.fail()
  view.status = {'phase': 'programming', 'operation': 'program', 'progress': progress.snapshot()}
  assert view.progress_state() == 'failed' and view.progress_text() == 'Update failed'
  assert rgba(view.progress_background()) == (70, 30, 30, 255)


def test_previous_firmware_difference_does_not_override_current_progress(panel, monkeypatch):
  view, _, _, _ = panel
  monkeypatch.setattr(view, 'received_firmware_state', lambda: 'different')
  view.status = {'phase': 'programming', 'recovery_required': True, 'substage': 'writing'}
  assert view.progress_state() == 'running' and view.progress_text() == 'Writing flash'
  assert not view.footer_text() and rgba(view.progress_color()) == (25, 105, 180, 255)
  view.status = {'phase': 'idle'}
  assert view.progress_state() == 'mismatch'
  assert view.progress_text() == 'Received firmware differs from the file'
  assert rgba(view.progress_color()) == (170, 45, 35, 255)
  assert rgba(view.progress_background()) == (70, 30, 30, 255)
