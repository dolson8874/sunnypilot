"""Maintenance UI is read-only until a separate explicitly confirmed job starts."""
from types import SimpleNamespace
from unittest.mock import Mock
from threading import Event

import pyray as rl
import pytest
from openpilot.common.params import Params
from openpilot.selfdrive.ui.landrover import fpga
from openpilot.selfdrive.car.landrover.fpga import programmer, worker
from openpilot.system.ui.widgets import DialogResult


@pytest.fixture
def panel(tmp_path, monkeypatch):
  params = Params(str(tmp_path / 'params'))
  params.put('CarPlatformBundle', {'platform': 'LANDROVER_DEFENDER_2023'}, block=True)
  monkeypatch.setattr(fpga.gui_app, 'font', lambda *args: rl.Font())
  monkeypatch.setattr('openpilot.system.ui.sunnypilot.widgets.list_view.Params', lambda: params)
  state = SimpleNamespace(is_offroad=lambda: True)
  monkeypatch.setattr(fpga, 'ui_state', state)
  monkeypatch.setattr(fpga, 'STATE_DIR', tmp_path / 'state')
  monkeypatch.setattr(fpga, 'read_status', lambda: {'phase': 'idle'})
  monkeypatch.setattr(fpga, 'devices', list)
  monkeypatch.setattr(fpga, 'usb_present', lambda: False)
  monkeypatch.setattr(fpga, 'wait_for_devices', lambda inventory: inventory())
  popen = Mock(return_value=SimpleNamespace(poll=lambda: None))
  monkeypatch.setattr(fpga.subprocess, 'Popen', popen)
  view = fpga.FpgaUpdatePanel(params)
  return view, state, popen, params


def finish_scan(view):
  view.scan.result(timeout=1.)
  view._update_state()


def test_menu_open_is_read_only_with_visible_connection_help(panel):
  view, state, popen, params = panel
  view.show_event()
  assert view._connection not in view.items  # Long help is opened on demand.
  assert view._status in view.items and view._start not in view.items  # Fixed bottom action.
  assert 'Micro USB (5-pin)' in view._connection.description
  assert 'USB2' in view._connection.description and 'USB-C to USB-A' in view._connection.description
  view._update_state()
  assert 'not connected' in view.details()
  assert view.device is None
  popen.assert_not_called()
  assert not params.get_bool('OffroadMode')  # Never forces vehicle operation through a menu.


def test_live_usb_connection_disconnect_and_reselect(panel, monkeypatch):
  view, _, popen, _ = panel
  d = programmer.Device('1-2', 'test', 1, 2)
  monkeypatch.setattr(fpga, 'devices', lambda: [d])
  view.refresh_at = 0.
  view._update_state()
  assert 'USB connected' in view.details()
  view.port = '1-2'
  view.device = programmer.Device('1-2', 'test', 1, 2)
  monkeypatch.setattr(fpga, 'devices', list)
  view.refresh_at = 0.
  view._update_state()
  assert view.port is None and 'retry' in view.details()
  popen.assert_not_called()


def test_program_requires_confirmation_offroad_and_configuration(panel, monkeypatch):
  view, state, popen, _ = panel
  view.port = '1-2'
  view.device = programmer.Device('1-2', 'test', 1, 2)
  view.status = {'phase': 'ready'}
  monkeypatch.setattr(fpga, 'programming_configured', lambda: True)
  monkeypatch.setattr(fpga, 'devices', lambda: [programmer.Device('1-2', 'test', 1, 2)])
  push = Mock()
  monkeypatch.setattr(fpga.gui_app, 'push_widget', push)
  captured = {}
  def dialog(port, callback):
    captured['callback'] = callback
    return SimpleNamespace(mode='vehicle')
  monkeypatch.setattr(fpga, 'MaintenanceConfirmDialog', dialog)
  view.confirm('program')
  finish_scan(view)
  popen.assert_not_called()
  captured['callback'](DialogResult.CANCEL)
  popen.assert_not_called()
  view.confirm('program')
  finish_scan(view)
  state.is_offroad = lambda: False
  captured['callback'](DialogResult.CONFIRM)
  popen.assert_not_called()
  state.is_offroad = lambda: True
  view.confirm('program')
  finish_scan(view)
  captured['callback'](DialogResult.CONFIRM)
  argv = popen.call_args.args[0]
  assert argv[-5:] == ['program', '--port', '1-2', '--device-token', view.device.token]
  assert popen.call_args.kwargs['stdout'] == fpga.subprocess.DEVNULL
  assert popen.call_args.kwargs['stderr'] == fpga.subprocess.DEVNULL
  assert '--spi' not in argv


@pytest.mark.parametrize('phase,label', [('verifying', 'Verifying'), ('rebooting', 'Rebooting FPGA'),
                                        ('checking_boot', 'Checking boot response'), ('complete', 'Complete'),
                                        ('recovery_required', 'Recovery required')])
def test_verify_boot_and_failure_have_distinct_visible_stages(panel, phase, label):
  view, _, popen, _ = panel
  view.status = {'phase': phase, 'elapsed': 12., 'percent': 40.}
  assert label in view.details() and '40.0%' in view.details() and '12 s' in view.details()
  if phase != 'complete':
    assert 'Complete' not in view.details()
  popen.assert_not_called()


def test_missing_profile_or_manifest_cannot_enable_writes(panel, monkeypatch):
  assert worker.TRUSTED_IMAGE_SHA256 == 'ddbd005e4d6b08360d9a99b6dc00e8ea9dfd916d3d563b8592351a46a7f1aa7f'
  assert 'flexrayGateway-xa7s50-mt25ql128-v1' in programmer.BOARD_PROFILES
  monkeypatch.setattr(worker, 'BOARD_PROFILES', {})
  assert not worker.programming_configured()


def test_replug_requires_new_explicit_selection(panel, monkeypatch):
  view, _, popen, _ = panel
  view.device = programmer.Device('1-2', 'test', 1, 2)
  view.port = view.device.port
  monkeypatch.setattr(fpga, 'devices', lambda: [programmer.Device('1-2', 'test', 1, 3)])
  view._update_state()
  assert view.device is None and view.port is None
  popen.assert_not_called()


def test_connected_without_readable_identity_offers_retry(panel, monkeypatch):
  view, _, popen, _ = panel
  monkeypatch.setattr(fpga, 'usb_present', lambda: True)
  view._update_state()
  assert 'detected' in view.details() and 'permissions' in view.details() and 'retry' in view.details()
  assert view.device is None
  popen.assert_not_called()


def test_diagnostic_bus_selector_is_removed_without_changing_saved_values(panel):
  view, _, popen, params = panel
  params.put('FlexrayDiagnosticBus', -1, block=True)
  assert not hasattr(view, 'choose_bus') and not hasattr(view, '_bus_label')
  view.show_event()
  assert params.get('FlexrayDiagnosticBus') == -1
  popen.assert_not_called()


def test_first_update_selects_one_board_and_requires_one_confirmation(panel, monkeypatch):
  view, _, popen, _ = panel
  d = programmer.Device('1-2', 'test', 1, 2)
  monkeypatch.setattr(fpga, 'programming_configured', lambda: True)
  monkeypatch.setattr(fpga, 'devices', lambda: [d])
  push = Mock()
  monkeypatch.setattr(fpga.gui_app, 'push_widget', push)
  assert view.can_program()  # Idle and unselected must still offer a search.
  view.confirm('program')
  finish_scan(view)
  popen.assert_not_called()
  confirmation = push.call_args.args[0]
  assert isinstance(confirmation, fpga.ConfirmDialog)
  assert view.device == d
  popen.assert_not_called()
  confirmation._callback(DialogResult.CONFIRM)
  assert popen.call_args.args[0][-1] == d.token


@pytest.mark.parametrize('phase,message', [
  ('awaiting_onroad', 'Switch to onroad'), ('boot_unconfirmed', 'No fresh FPGA'),
  ('boot_mismatch', 'does not match'), ('complete', 'confirmed onroad'),
])
def test_post_program_guidance_does_not_request_file_preflight_again(panel, phase, message):
  view, _, popen, _ = panel
  view.status = {'phase': phase, 'image_verified': True}
  text = view.details()
  assert message in text and 'Run the local preflight' not in text
  popen.assert_not_called()


def test_failed_park_evidence_is_not_reported_as_file_not_ready(panel):
  view, _, _, _ = panel
  view.status = {'phase': 'failed', 'failed_phase': 'preflight', 'files_verified': True, 'maintenance_verified': False,
                 'maintenance_evidence': {'voltage_mV': 154}, 'error': 'Park has not been confirmed'}
  text = view.details()
  assert 'files passed' in text and '154 mV' in text and 'Park has not been confirmed' in text


def test_update_refreshes_same_board_address_but_requires_confirmation(panel, monkeypatch):
  view, _, popen, _ = panel
  old = programmer.Device('1-2', 'test', 1, 2)
  new = programmer.Device('1-2', 'test', 1, 3)
  view.device, view.port = old, old.port
  monkeypatch.setattr(fpga, 'programming_configured', lambda: True)
  monkeypatch.setattr(fpga, 'devices', list)
  view._update_state()
  assert view.device is None and view.last_device == old
  monkeypatch.setattr(fpga, 'devices', lambda: [new])
  confirm = Mock()
  monkeypatch.setattr(view, 'confirm_selected', confirm)
  view.confirm('program')
  finish_scan(view)
  assert view.device == new and view.device.token != old.token
  confirm.assert_called_once_with('program')
  popen.assert_not_called()


def test_multiple_boards_and_replacement_board_require_selection(panel, monkeypatch):
  view, _, popen, _ = panel
  old = programmer.Device('1-2', 'original', 1, 2)
  view.device, view.port = old, old.port
  replacement = programmer.Device('1-2', 'replacement', 1, 3)
  other = programmer.Device('1-3', 'other', 1, 4)
  monkeypatch.setattr(fpga, 'programming_configured', lambda: True)
  monkeypatch.setattr(fpga, 'devices', lambda: [replacement, other])
  monkeypatch.setattr(fpga.gui_app, 'push_widget', Mock())
  confirm = Mock()
  monkeypatch.setattr(view, 'confirm_selected', confirm)
  view.confirm('program')
  finish_scan(view)
  assert set(view.dialog.options) == {replacement.port, other.port}
  view.dialog._callback(DialogResult.CANCEL)
  confirm.assert_not_called()
  popen.assert_not_called()


def test_unplug_after_confirmation_never_launches_a_job(panel, monkeypatch):
  view, _, popen, _ = panel
  view.device = programmer.Device('1-2', 'test', 1, 2)
  view.port = view.device.port
  monkeypatch.setattr(fpga, 'programming_configured', lambda: True)
  monkeypatch.setattr(fpga.gui_app, 'push_widget', Mock())
  view.start('program')
  assert view.device is None and 'after confirmation' in view.usb_message
  popen.assert_not_called()


def test_slow_search_does_not_block_ui_and_leaving_discards_results(panel, monkeypatch):
  view, _, popen, _ = panel
  entered, release = Event(), Event()
  def search(inventory):
    entered.set()
    assert release.wait(1.)
    return [programmer.Device('1-2', 'test', 1, 2)]
  monkeypatch.setattr(fpga, 'wait_for_devices', search)
  push = Mock()
  monkeypatch.setattr(fpga.gui_app, 'push_widget', push)
  view.choose_device()
  future = view.scan
  try:
    assert entered.wait(.5)
    assert not future.done()
    view._update_state()
    assert 'Searching' in view.details()
    view.hide_event()
    assert view.scan is None
  finally:
    release.set()
  future.result(timeout=1.)
  view._update_state()
  push.assert_not_called()
  popen.assert_not_called()


@pytest.mark.parametrize('present,expected', [(False, 'not connected'), (True, 'identity cannot be read')])
def test_update_search_failure_gives_specific_message_without_job(panel, monkeypatch, present, expected):
  view, _, popen, _ = panel
  monkeypatch.setattr(fpga, 'programming_configured', lambda: True)
  monkeypatch.setattr(fpga, 'usb_present', lambda: present)
  monkeypatch.setattr(fpga.gui_app, 'push_widget', Mock())
  view.confirm('program')
  finish_scan(view)
  assert expected in view.usb_message
  popen.assert_not_called()


def test_onroad_transition_during_search_discards_confirmation(panel, monkeypatch):
  view, state, popen, _ = panel
  monkeypatch.setattr(fpga, 'programming_configured', lambda: True)
  monkeypatch.setattr(fpga, 'devices', lambda: [programmer.Device('1-2', 'test', 1, 2)])
  push = Mock()
  monkeypatch.setattr(fpga.gui_app, 'push_widget', push)
  view.confirm('program')
  view.scan.result(timeout=1.)
  state.is_offroad = lambda: False
  view._update_state()
  assert view.scan is None
  assert push.call_count == 1  # Offroad guidance only; no update confirmation.
  popen.assert_not_called()


def test_current_connection_is_separate_from_previous_failure_and_text_is_larger(panel, monkeypatch):
  view, _, _, _ = panel
  status = {'phase': 'failed', 'failed_phase': 'probing', 'error': 'old failure'}
  monkeypatch.setattr(fpga, 'read_status', lambda: status)
  monkeypatch.setattr(fpga, 'devices', lambda: [programmer.Device('1-2', 'test', 1, 2)])
  view._update_state()
  text = view.details()
  assert text.startswith('FPGA USB connected.')
  assert 'Last operation: Failed' in text and 'old failure' in text
  from openpilot.system.ui.widgets.html_render import ElementType
  assert all(item._html_renderer.styles[ElementType.P]['size'] == 52 for item in (view._status, view._firmware))
  view._status._update_state()
  assert sum(element.type == ElementType.BR for element in view._status._html_renderer.elements) == view.summary().count('\n')


def test_primary_status_uses_short_reason_not_raw_bars_and_keeps_recovery_visible(panel):
  view, _, popen, _ = panel
  view.status = {'phase': 'recovery_required', 'failed_phase': 'programming', 'failed_substage': 'loading_helper',
                 'error': 'Selected FPGA USB disconnected or changed; first=Load SRAM: [====] 90.97%; tail=repeated',
                 'usb_evidence': {'reason': 'missing'}, 'elapsed': 5.46}
  text = view.summary()
  assert 'Loading flash helper' in text and 'USB disappeared' in text and 'unverified' in text
  assert 'first=' not in text and 'tail=' not in text and '[====]' not in text
  assert 'first=' in view.details()
  popen.assert_not_called()


def test_detail_help_is_read_only_escaped_and_separate_from_start(panel, monkeypatch):
  view, _, popen, _ = panel
  view.status = {'phase': 'failed', 'error': '<untrusted tool output>'}
  captured = {}
  monkeypatch.setattr(fpga.gui_app, 'push_widget', lambda item: None)
  monkeypatch.setattr(fpga, 'ConfirmDialog', lambda text, *a, **kw: captured.update(text=text, options=kw))
  view.show_details()
  assert '&lt;untrusted tool output&gt;' in captured['text']
  assert 'Micro USB' in captured['text'] and captured['options']['cancel_text'] == ''
  popen.assert_not_called()


def test_verified_reboot_failure_is_not_labeled_as_unverified_flash(panel):
  view, _, popen, _ = panel
  view.status = {'phase': 'recovery_required', 'image_verified': True, 'failed_phase': 'rebooting', 'elapsed': 10.}
  assert 'Verified; reboot required' in view.summary()
  assert 'unverified' not in view.summary()
  popen.assert_not_called()


def test_matching_firmware_can_still_start_manual_reinstallation(panel, monkeypatch):
  view, _, popen, _ = panel
  view.status = {'phase': 'complete', 'image_verified': True}
  monkeypatch.setattr(fpga, 'programming_configured', lambda: True)
  monkeypatch.setattr(fpga, 'devices', lambda: [programmer.Device('3-1', 'synthetic', 3, 2)])
  view.confirm_selected = Mock()
  assert view.can_program()
  view.confirm('program')
  finish_scan(view)
  view.confirm_selected.assert_called_once_with('program')
  popen.assert_not_called()


def test_single_confirmation_has_no_connection_selector_and_cancel_is_read_only(panel, monkeypatch):
  view, _, popen, params = panel
  monkeypatch.setattr(fpga, 'programming_configured', lambda: True)
  monkeypatch.setattr(fpga, 'devices', lambda: [programmer.Device('3-1', 'synthetic', 3, 2)])
  push = Mock()
  monkeypatch.setattr(fpga.gui_app, 'push_widget', push)
  view.confirm('program')
  finish_scan(view)
  dialog = push.call_args.args[0]
  assert isinstance(dialog, fpga.MaintenanceConfirmDialog) and not hasattr(dialog, 'mode_buttons')
  assert len(view.items) == 3
  dialog._callback(DialogResult.CANCEL)
  popen.assert_not_called()
  assert not params.get_bool('OffroadMode')
  view.confirm('program')
  finish_scan(view)
  push.call_args.args[0]._callback(DialogResult.CONFIRM)
  argv = popen.call_args.args[0]
  assert '--maintenance-mode' not in argv and '--vehicle-disconnected' not in argv
  assert not params.get_bool('OffroadMode')


def test_onroad_start_only_shows_guidance_and_does_not_scan_or_launch(panel, monkeypatch):
  view, state, popen, _ = panel
  monkeypatch.setattr(fpga, 'programming_configured', lambda: True)
  push = Mock()
  monkeypatch.setattr(fpga.gui_app, 'push_widget', push)
  state.is_offroad = lambda: False
  assert view.can_program()  # The enabled action explains why Offroad is needed.
  view.confirm('program')
  assert view.scan is None and push.call_count == 1
  popen.assert_not_called()


def test_onroad_transition_after_confirmation_never_starts_worker(panel, monkeypatch):
  view, state, popen, _ = panel
  monkeypatch.setattr(fpga, 'programming_configured', lambda: True)
  monkeypatch.setattr(fpga, 'devices', lambda: [programmer.Device('3-1', 'synthetic', 3, 2)])
  push = Mock()
  monkeypatch.setattr(fpga.gui_app, 'push_widget', push)
  view.confirm('program')
  finish_scan(view)
  dialog = push.call_args.args[0]
  state.is_offroad = lambda: False
  dialog._callback(DialogResult.CONFIRM)
  assert push.call_count == 2
  popen.assert_not_called()


def test_status_does_not_request_park_cable_selection_or_can_reception(panel):
  view, _, _, _ = panel
  for status in ({'phase': 'programming'}, {'phase': 'programming', 'maintenance_mode': 'usb'}):
    view.status = status  # Old receipts still render without obsolete mode instructions.
    assert 'Park' not in view.summary() and 'cables disconnected' not in view.summary()
    assert 'Offroad' in view.summary()
