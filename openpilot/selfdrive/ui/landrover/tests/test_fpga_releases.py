"""Explicit device choices: default/restoration and the explicit counter trial."""
import pytest

from openpilot.selfdrive.car.landrover.fpga.releases import RELEASE_PARAM
from openpilot.selfdrive.car.landrover.fpga import maintenance
from openpilot.selfdrive.ui.landrover import fpga
from openpilot.selfdrive.ui.landrover.tests.test_fpga import panel as _panel, current_job as _current_job
from openpilot.system.ui.widgets import DialogResult

panel, current_job = _panel, _current_job
NORMAL = 'Build 6 (default / restore)'
TRIAL = 'Build 13 (warning and ADAS hold trial)'
TRIAL_ID = 'build13-warning-adas-hold'
BYTE = 'Build 14 (single-byte trial)'
BYTE_ID = 'build14-fr31-byte-trial'


def choose(panel, monkeypatch, label):
  view, _, _, _ = panel
  dialogs = []
  monkeypatch.setattr(fpga.gui_app, 'push_widget', dialogs.append)
  view.choose_firmware()
  dialog = dialogs[-1]
  assert dialog.options == [NORMAL, TRIAL, BYTE]
  dialog.selection = label
  dialog._callback(DialogResult.CONFIRM)
  return dialogs


def test_default_restore_and_explicit_trial_persist_without_launching(panel, monkeypatch):
  view, _, popen, params = panel
  assert view.firmware_values()[1] == '2.0.0 / build 6'
  assert params.get(RELEASE_PARAM) in (None, 'build6')
  choose(panel, monkeypatch, TRIAL)
  assert params.get(RELEASE_PARAM) == TRIAL_ID
  view.hide_event()
  view.show_event()
  assert view._release.id == TRIAL_ID and view.firmware_values()[1] == '2.0.0 / build 13'
  assert 'ADAS hold' in view.release_notice()
  assert 'observation' in view.release_notice()
  choose(panel, monkeypatch, NORMAL)
  assert params.get(RELEASE_PARAM) == 'build6' and view._release.id == 'build6'
  assert view.release_notice() == '' and not params.get_bool('OffroadMode')
  popen.assert_not_called()


@pytest.mark.parametrize('retired', ['build5-restore', 'build7-warning-test-nolog', 'build9-warning-cache-logging'])
def test_retired_choice_is_displayed_as_build6_without_automatic_write_or_launch(panel, retired):
  view, _, popen, params = panel
  params.put(RELEASE_PARAM, retired, block=True)
  view.refresh_release()
  assert view._release.id == 'build6' and view.file_label() == 'Select firmware: 2.0.0 / build 6'
  assert params.get(RELEASE_PARAM) == retired and not params.get_bool('OffroadMode')
  popen.assert_not_called()


def test_onroad_or_active_update_cannot_open_file_selector(panel, monkeypatch):
  view, state, popen, params = panel
  dialogs = []
  monkeypatch.setattr(fpga.gui_app, 'push_widget', dialogs.append)
  state.is_offroad = lambda: False
  view.choose_firmware()
  assert len(dialogs) == 1 and not isinstance(dialogs[-1], fpga.MultiOptionDialog)
  state.is_offroad = lambda: True
  dialogs.clear()
  view.status = {'phase': 'programming'}
  view.choose_firmware()
  assert not dialogs and params.get(RELEASE_PARAM) != TRIAL_ID
  popen.assert_not_called()


def test_file_cannot_change_while_an_external_job_holds_the_lock(panel, monkeypatch):
  view, _, popen, params = panel
  dialogs = []
  monkeypatch.setattr(fpga.gui_app, 'push_widget', dialogs.append)
  view.choose_firmware()
  dialog = dialogs[-1]
  dialog.selection = TRIAL
  with maintenance.lease(fpga.STATE_DIR / 'job.lock'):
    dialog._callback(DialogResult.CONFIRM)
  assert params.get(RELEASE_PARAM) != TRIAL_ID
  popen.assert_not_called()


def test_changed_choice_after_confirmation_requires_a_new_confirmation(current_job, panel, monkeypatch):
  view, _, _ = current_job
  popen = panel[2]
  dialogs = []
  monkeypatch.setattr(fpga.gui_app, 'push_widget', dialogs.append)
  before = popen.call_count
  view.params.put(RELEASE_PARAM, TRIAL_ID, block=True)
  view.start('program', expected_release_id='build6')
  assert dialogs and view._release.id == TRIAL_ID
  assert popen.call_count == before


def test_start_freezes_build13_in_worker_arguments(panel, monkeypatch):
  view, _, popen, params = panel
  from openpilot.selfdrive.car.landrover.fpga.programmer import Device

  d = Device('1-2', 'synthetic', 1, 2)
  monkeypatch.setattr(fpga, 'devices', lambda: [d])
  params.put(RELEASE_PARAM, TRIAL_ID, block=True)
  view.device = d
  view.port = d.port
  view.start('program', expected_release_id=TRIAL_ID)
  argv = popen.call_args.args[0]
  assert argv[argv.index('--release') + 1] == TRIAL_ID
  assert view._job_context['release_id'] == TRIAL_ID and not params.get_bool('OffroadMode')


def test_switching_file_clears_current_job_evidence_but_preserves_history(current_job):
  view, _, _ = current_job
  saved = dict(view.status)
  assert view.current_receipt()
  view.params.put(RELEASE_PARAM, TRIAL_ID, block=True)
  view.refresh_release()
  assert view._job_context is None and not view.current_receipt()
  assert view.status == saved and view.firmware_values()[1] == '2.0.0 / build 13'


def test_malformed_selection_disables_programming_until_a_known_file_is_selected(panel):
  view, _, popen, params = panel
  params.put(RELEASE_PARAM, '../unapproved', block=True)
  view.refresh_release()
  assert view._release is None and not view.can_program()
  popen.assert_not_called()


def test_build13_selection_is_separate_and_does_not_start_update(panel, monkeypatch):
  view, _, popen, params = panel
  choose(panel, monkeypatch, 'Build 13 (warning and ADAS hold trial)')
  assert view._release.id == 'build13-warning-adas-hold'
  assert params.get(RELEASE_PARAM) == view._release.id
  assert 'ADAS hold' in view.release_notice()
  popen.assert_not_called()


def test_build14_selection_is_explicit_and_preserves_default_restore(panel, monkeypatch):
  view, _, popen, params = panel
  choose(panel, monkeypatch, BYTE)
  assert params.get(RELEASE_PARAM) == BYTE_ID
  assert view._release.id == BYTE_ID and view.firmware_values()[1] == '2.0.0 / build 14'
  assert 'single-byte' in view.release_notice()
  view.hide_event()
  view.show_event()
  assert view._release.id == BYTE_ID
  choose(panel, monkeypatch, NORMAL)
  assert view._release.id == 'build6'
  popen.assert_not_called()
