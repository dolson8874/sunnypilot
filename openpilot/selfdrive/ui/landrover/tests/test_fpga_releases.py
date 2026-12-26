"""The device file chooser never launches USB work or trusts an old receipt."""

from openpilot.selfdrive.car.landrover.fpga.releases import RELEASE_PARAM
from openpilot.selfdrive.car.landrover.fpga import maintenance
from openpilot.selfdrive.ui.landrover import fpga
from openpilot.selfdrive.ui.landrover.tests.test_fpga import panel as _panel, current_job as _current_job
from openpilot.system.ui.widgets import DialogResult

panel, current_job = _panel, _current_job


def choose(panel, monkeypatch, label):
  view, _, _, _ = panel
  dialogs = []
  monkeypatch.setattr(fpga.gui_app, 'push_widget', dialogs.append)
  view.choose_firmware()
  dialog = dialogs[-1]
  dialog.selection = label
  dialog._callback(DialogResult.CONFIRM)
  return dialogs


def test_build6_default_and_explicit_build5_selection_persist_without_launching(panel, monkeypatch):
  view, _, popen, params = panel
  assert view.firmware_values()[1] == '2.0.0 / build 6'
  assert view.file_label() == 'Select firmware: 2.0.0 / build 6'
  assert params.get(RELEASE_PARAM) in (None, 'build6')
  choose(panel, monkeypatch, 'Build 5 (restore)')
  assert params.get(RELEASE_PARAM) == 'build5-restore' and view.firmware_values()[1] == '2.0.0 / build 5'
  assert view.file_label() == 'Select firmware: 2.0.0 / build 5'
  view.hide_event()
  view.show_event()
  assert view._release.id == 'build5'
  assert not params.get_bool('OffroadMode')
  popen.assert_not_called()
  choose(panel, monkeypatch, 'Build 6 (update)')
  assert params.get(RELEASE_PARAM) == 'build6' and view._release.id == 'build6'


def test_saved_build4_uses_new_target_but_does_not_launch_programming(panel, monkeypatch):
  view, _, popen, params = panel
  params.put(RELEASE_PARAM, 'build4', block=True)
  view.refresh_release()
  assert view._release.id == 'build6' and view.firmware_values()[1] == '2.0.0 / build 6'
  dialogs = []
  monkeypatch.setattr(fpga.gui_app, 'push_widget', dialogs.append)
  view.choose_firmware()
  assert dialogs[-1].options == ['Build 6 (update)', 'Build 5 (restore)', 'Build 9 (warning tests, FlexRay logging)', 'Build 7 (warning tests, no raw logging)']
  assert not params.get_bool('OffroadMode')
  popen.assert_not_called()


def test_build7_trial_is_explicit_persistent_choice_and_can_return_to_product(panel, monkeypatch):
  view, _, popen, params = panel
  choose(panel, monkeypatch, 'Build 7 (warning tests, no raw logging)')
  assert params.get(RELEASE_PARAM) == 'build7-warning-test-nolog'
  view.hide_event()
  view.show_event()
  assert view._release.id == 'build7-warning-test-nolog'
  assert view.firmware_values()[1] == '2.0.0 / build 7'
  popen.assert_not_called()
  choose(panel, monkeypatch, 'Build 6 (update)')
  assert view._release.id == 'build6'
  choose(panel, monkeypatch, 'Build 5 (restore)')
  assert view._release.id == 'build5'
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
  assert not dialogs and params.get(RELEASE_PARAM) != 'build5'
  popen.assert_not_called()


def test_file_cannot_change_while_an_external_job_holds_the_lock(panel, monkeypatch):
  view, _, popen, params = panel
  dialogs = []
  monkeypatch.setattr(fpga.gui_app, 'push_widget', dialogs.append)
  view.choose_firmware()
  dialog = dialogs[-1]
  dialog.selection = 'Build 5 (restore)'
  with maintenance.lease(fpga.STATE_DIR / 'job.lock'):
    dialog._callback(DialogResult.CONFIRM)
  assert params.get(RELEASE_PARAM) != 'build5'
  popen.assert_not_called()


def test_changed_choice_after_confirmation_requires_a_new_confirmation(current_job, panel, monkeypatch):
  view, state, _ = current_job
  popen = panel[2]
  dialogs = []
  monkeypatch.setattr(fpga.gui_app, 'push_widget', dialogs.append)
  prior_calls = popen.call_count
  view.params.put(RELEASE_PARAM, 'build5-restore', block=True)
  view.start('program', expected_release_id='build6')
  assert dialogs and view._release.id == 'build5'
  assert popen.call_count == prior_calls


def test_start_freezes_build5_in_worker_arguments(panel, monkeypatch):
  view, _, popen, params = panel
  from openpilot.selfdrive.car.landrover.fpga.programmer import Device

  d = Device('1-2', 'synthetic', 1, 2)
  monkeypatch.setattr(fpga, 'devices', lambda: [d])
  params.put(RELEASE_PARAM, 'build5-restore', block=True)
  view.device = d
  view.port = d.port
  view.start('program', expected_release_id='build5')
  argv = popen.call_args.args[0]
  assert argv[argv.index('--release') + 1] == 'build5'
  assert view._job_context['release_id'] == 'build5'
  assert not params.get_bool('OffroadMode')


def test_switching_file_clears_current_job_evidence_but_preserves_history(current_job):
  view, _, _ = current_job
  saved = dict(view.status)
  assert view.current_receipt()
  view.params.put(RELEASE_PARAM, 'build5-restore', block=True)
  view.refresh_release()
  assert view._job_context is None and not view.current_receipt()
  assert view.status == saved and view.firmware_values()[1] == '2.0.0 / build 5'


def test_malformed_selection_disables_programming_until_user_selects_an_approved_file(panel):
  view, _, popen, params = panel
  params.put(RELEASE_PARAM, '../unapproved', block=True)
  view.refresh_release()
  assert view._release is None and not view.can_program()
  popen.assert_not_called()


def test_build9_is_explicit_choice_and_trial_notice_matches_selected_file(panel, monkeypatch):
  view, _, popen, params = panel
  choose(panel, monkeypatch, 'Build 9 (warning tests, FlexRay logging)')
  assert params.get(RELEASE_PARAM) == 'build9-warning-cache-logging'
  view.hide_event()
  view.show_event()
  assert view._release.identity == (2, 0, 0, 9)
  assert 'prior C2 counter and state' in view.release_notice()
  assert 'unverified' in view.release_notice()
  choose(panel, monkeypatch, 'Build 7 (warning tests, no raw logging)')
  assert 'inline use is not recommended' in view.release_notice()
  choose(panel, monkeypatch, 'Build 6 (update)')
  assert view.release_notice() == ''
  popen.assert_not_called()
