"""Maintenance UI is read-only until a separate explicitly confirmed job starts."""
from types import SimpleNamespace
from unittest.mock import Mock
from threading import Event

import raylib_nb as rl
import pytest
from openpilot.common.params import Params
from openpilot.selfdrive.ui.landrover import fpga
from openpilot.selfdrive.car.landrover.fpga import programmer, worker
from openpilot.system.ui.widgets import DialogResult


@pytest.fixture
def panel(tmp_path, monkeypatch):
  monkeypatch.setattr(fpga, 'tr', lambda value: value)
  monkeypatch.setattr('openpilot.selfdrive.ui.landrover.fpga_notice.tr', lambda value: value)
  params = Params(str(tmp_path / 'params'))
  params.put('CarPlatformBundle', {'platform': 'LANDROVER_DEFENDER_2023'}, block=True)
  monkeypatch.setattr(fpga.gui_app, 'font', lambda *args: rl.Font())
  monkeypatch.setattr('openpilot.system.ui.sunnypilot.widgets.list_view.Params', lambda: params)
  class Device:
    interactive_timeout_override = (None, None)
    def set_override_interactive_timeout(self, timeout, *, owner=None):
      self.interactive_timeout_override = timeout, owner
  monkeypatch.setattr(fpga, 'device', Device())
  state = SimpleNamespace(is_offroad=lambda: True)
  monkeypatch.setattr(fpga, 'ui_state', state)
  monkeypatch.setattr(fpga, 'STATE_DIR', tmp_path / 'state')
  monkeypatch.setattr(fpga, 'read_status', lambda: {'phase': 'idle'})
  monkeypatch.setattr(fpga, 'devices', list)
  monkeypatch.setattr(fpga, 'usb_present', lambda: False)
  monkeypatch.setattr(fpga, 'wait_for_devices', lambda inventory: inventory())
  popen = Mock(return_value=SimpleNamespace(poll=lambda: None))
  monkeypatch.setattr(fpga.subprocess, 'Popen', popen)
  view = fpga.FpgaUpdateCard(params)
  # Geometry-only tests use a null font and must not call native text paint.
  monkeypatch.setattr(view._file, 'render', Mock())
  view.show_event()
  view._attempted = True
  yield view, state, popen, params
  view.hide_event()


def finish_scan(view):
  view.scan.result(timeout=1.)
  view._update_state()


def test_menu_open_is_read_only_with_visible_connection_help(panel):
  view, state, popen, params = panel
  view.show_event()
  assert not hasattr(view, 'scroller') and not hasattr(view, '_back')
  assert not hasattr(view, 'recovery_tools')
  assert 'Micro USB (5-pin)' in fpga.connection_help()
  assert 'USB2' in fpga.connection_help() and 'USB-C to USB-A' in fpga.connection_help()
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
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
  monkeypatch.setattr(fpga, 'devices', lambda: [programmer.Device('1-2', 'test', 1, 2)])
  push = Mock()
  monkeypatch.setattr(fpga.gui_app, 'push_widget', push)
  captured = {}
  def dialog(port, callback, release_label=None):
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
  assert argv[3:] == ['program', '--release', 'build6', '--port', '1-2', '--device-token', view.device.token]
  assert popen.call_args.kwargs['stdout'] == fpga.subprocess.DEVNULL
  assert popen.call_args.kwargs['stderr'] == fpga.subprocess.DEVNULL
  assert '--spi' not in argv


@pytest.mark.parametrize('phase,label', [('verifying', 'Verifying'), ('rebooting', 'Rebooting FPGA'),
                                        ('checking_boot', 'Checking boot response'), ('complete', 'Update successful'),
                                        ('recovery_required', 'Update failed')])
def test_verify_boot_and_failure_have_distinct_visible_stages(panel, phase, label):
  view, _, popen, _ = panel
  view.status = {'phase': phase, 'elapsed': 12., 'percent': 40.}
  assert label in view.details() and '40.0%' in view.details() and 'Elapsed' not in view.details() and '12 s' not in view.details()
  if phase != 'complete':
    assert 'Complete' not in view.details()
  popen.assert_not_called()


def test_missing_profile_or_manifest_cannot_enable_writes(panel, monkeypatch):
  assert worker.TRUSTED_IMAGE_SHA256 == '1f9c119464004828460cd3b141cb38f7d6ece7a4f27140709ae63287f688c370'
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
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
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
  ('awaiting_onroad', 'separate'), ('boot_unconfirmed', 'separate'),
  ('boot_mismatch', 'separate'), ('complete', 'separate'),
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
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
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
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
  monkeypatch.setattr(fpga, 'devices', lambda: [replacement, other])
  monkeypatch.setattr(fpga.gui_app, 'push_widget', Mock())
  confirm = Mock()
  monkeypatch.setattr(view, 'confirm_selected', confirm)
  view.confirm('program')
  finish_scan(view)
  assert set(view.dialog.options) == {fpga.device_label(replacement), fpga.device_label(other)}
  view.dialog._callback(DialogResult.CANCEL)
  confirm.assert_not_called()
  popen.assert_not_called()


def test_unplug_after_confirmation_never_launches_a_job(panel, monkeypatch):
  view, _, popen, _ = panel
  view.device = programmer.Device('1-2', 'test', 1, 2)
  view.port = view.device.port
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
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
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
  monkeypatch.setattr(fpga, 'usb_present', lambda: present)
  monkeypatch.setattr(fpga.gui_app, 'push_widget', Mock())
  view.confirm('program')
  finish_scan(view)
  assert expected in view.usb_message
  popen.assert_not_called()


def test_onroad_transition_during_search_discards_confirmation(panel, monkeypatch):
  view, state, popen, _ = panel
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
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
  assert view.stage_label() == 'Last operation: Failed - Checking FPGA'
  assert view.progress_value() is None and view.action_text() == 'Retry'


def test_primary_status_uses_short_reason_not_raw_bars_and_keeps_recovery_visible(panel):
  view, _, popen, _ = panel
  view.status = {'phase': 'recovery_required', 'failed_phase': 'programming', 'failed_substage': 'loading_helper',
                 'error': 'Selected FPGA USB disconnected or changed; first=Load SRAM: [====] 90.97%; tail=repeated',
                 'usb_evidence': {'reason': 'missing'}, 'elapsed': 5.46}
  text = view.summary()
  assert 'Update connection interrupted' in text and 'USB disappeared' in text
  assert 'Recovery required' not in text and 'unverified' not in text and 'Open help' not in text
  assert view.status['phase'] == 'recovery_required'
  assert 'USB disappeared' in dict(view.inline_info_rows())['Recorded cause']
  assert 'first=' not in text and 'tail=' not in text and '[====]' not in text
  assert 'first=' in view.details()
  popen.assert_not_called()


def test_detail_help_toggles_inline_without_opening_a_screen_or_starting_work(panel, monkeypatch):
  view, _, popen, _ = panel
  view.status = {'phase': 'failed', 'error': '<untrusted tool output>'}
  pushed, focused = Mock(), Mock()
  view.on_focus = focused
  monkeypatch.setattr(fpga.gui_app, 'push_widget', pushed)
  view.show_details()
  assert view._info_open and '<untrusted tool output>' in dict(view.inline_info_rows())['Recorded cause']
  assert 'Micro USB' in dict(view.inline_info_rows())['Connection']
  view.show_details()
  assert not view._info_open
  focused.assert_called_once()
  pushed.assert_not_called()
  popen.assert_not_called()


def test_detail_summary_bounds_original_errors_and_omits_raw_json(panel):
  view, _, popen, _ = panel
  error = 'FIRST_ERROR ' + 'repeat ' * 10000 + ' FINAL_ERROR'
  view.status = {'phase': 'failed', 'failed_phase': 'programming', 'error': error,
                 'usb_kernel': {'raw': 'large kernel log'}, 'usb_evidence': {'raw': 'raw USB JSON'}}
  rows = view.detail_rows()
  summary = dict(rows)['Result / cause']
  assert len(summary) <= 240 and 'FIRST_ERROR' in summary and 'FINAL_ERROR' in summary
  assert 'large kernel log' not in str(rows) and 'raw USB JSON' not in str(rows)
  assert view.status['error'] == error
  popen.assert_not_called()


def test_update_card_always_shows_connection_route_without_a_help_button(panel, monkeypatch):
  view, _, _, _ = panel
  view.status = {'phase': 'failed', 'error': 'first error ' + 'noise ' * 5000 + 'last error'}
  monkeypatch.setattr(fpga, 'measure_text_cached', lambda font, text, size: SimpleNamespace(x=len(text) * size / 2))
  monkeypatch.setattr(fpga, 'wrap_text', lambda font, text, size, width: [text])
  monkeypatch.setattr(view, 'version_lines', lambda width: ['Last received: Unknown', 'File: 2.0.0 / build 3'])
  layout = view.content_layout(rl.Rectangle(550, 25, 1560, 1030))
  assert not hasattr(view, '_details') and 'info_rows' not in layout
  assert any('USB2' in line and 'Micro USB' in line for line in layout['connection_lines'])
  assert layout['bar'].y > layout['connection'].y + layout['connection'].height
  assert layout['height'] <= 1030 and len(layout['caption_lines']) <= 2
  assert 'help' not in layout['caption'] and 'Recovery required' not in layout['caption']


def test_verified_reboot_failure_is_not_labeled_as_unverified_flash(panel):
  view, _, popen, _ = panel
  view.status = {'phase': 'recovery_required', 'image_verified': True, 'failed_phase': 'rebooting', 'elapsed': 10.}
  assert view.progress_text() == 'Write verified; reboot failed'
  assert view.status['image_verified'] and view.status['phase'] == 'recovery_required'
  assert 'unverified' not in view.summary()
  popen.assert_not_called()


def test_matching_firmware_can_still_start_manual_reinstallation(panel, monkeypatch):
  view, _, popen, _ = panel
  view.status = {'phase': 'complete', 'image_verified': True}
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
  monkeypatch.setattr(fpga, 'devices', lambda: [programmer.Device('3-1', 'synthetic', 3, 2)])
  view.confirm_selected = Mock()
  assert view.can_program()
  view.confirm('program')
  finish_scan(view)
  view.confirm_selected.assert_called_once_with('program')
  popen.assert_not_called()


def test_single_confirmation_has_no_connection_selector_and_cancel_is_read_only(panel, monkeypatch):
  view, _, popen, params = panel
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
  monkeypatch.setattr(fpga, 'devices', lambda: [programmer.Device('3-1', 'synthetic', 3, 2)])
  push = Mock()
  monkeypatch.setattr(fpga.gui_app, 'push_widget', push)
  view.confirm('program')
  finish_scan(view)
  dialog = push.call_args.args[0]
  assert isinstance(dialog, fpga.MaintenanceConfirmDialog) and not hasattr(dialog, 'mode_buttons')
  assert not hasattr(view, 'items') and not hasattr(view, 'recovery_tools')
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
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
  push = Mock()
  monkeypatch.setattr(fpga.gui_app, 'push_widget', push)
  state.is_offroad = lambda: False
  assert view.can_program()  # The enabled action explains why Offroad is needed.
  view.confirm('program')
  assert view.scan is None and push.call_count == 1
  popen.assert_not_called()


def test_onroad_transition_after_confirmation_never_starts_worker(panel, monkeypatch):
  view, state, popen, _ = panel
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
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
    assert view.footer_text() == '' and 'Programming' in view.summary()


def test_settings_construction_and_hidden_card_never_enumerate_usb(panel, monkeypatch):
  _, _, popen, params = panel
  inventory = Mock(side_effect=AssertionError('hidden settings must not enumerate USB'))
  monkeypatch.setattr(fpga, 'devices', inventory)
  fresh = fpga.FpgaUpdateCard(params)
  fresh._update_state()
  inventory.assert_not_called()
  inventory.side_effect = None
  inventory.return_value = []
  fresh.show_event()
  fresh._update_state()  # Visible card shows a read-only USB identity without Help.
  inventory.assert_called_once_with()
  inventory.reset_mock()
  fresh.hide_event()
  fresh.status = {'phase': 'failed'}
  fresh.refresh_at = 0.
  fresh._update_state()
  inventory.assert_not_called()
  popen.assert_not_called()


@pytest.mark.parametrize('percent', [-1, 101, float('nan'), float('inf'), True, None, '40'])
def test_invalid_percent_is_never_drawn_or_treated_as_overall_progress(panel, percent):
  view, _, _, _ = panel
  view.status = {'phase': 'programming', 'substage': 'writing', 'percent': percent}
  assert view.progress_value() is None and view.progress_text() == 'Writing flash'


@pytest.mark.parametrize('phase', ['verifying', 'rebooting', 'awaiting_onroad', 'complete', 'failed', 'recovery_required'])
def test_percent_from_a_previous_substage_is_not_reused_for_new_phases(panel, phase):
  view, _, _, _ = panel
  view.status = {'phase': 'programming', 'substage': 'writing', 'percent': 100}
  assert '%' not in view.progress_text()
  view.status['phase'] = phase
  assert view.progress_value() is None and '%' not in view.progress_text()
  if phase == 'awaiting_onroad':
    assert view.progress_text() == 'Previous update record; running firmware check pending' and 'separate' in view.footer_text()
    assert 'identity confirmed' not in view.footer_text()


@pytest.mark.parametrize('value', [0, 1, 42.3, 100])
def test_percentage_is_centered_in_the_whole_track_with_large_text(panel, monkeypatch, value):
  view, _, _, _ = panel
  from openpilot.selfdrive.car.landrover.fpga.progress import JobProgress
  model = JobProgress('program'); model.prepare_done(); model.end(model.begin('probe'))
  token = model.begin('program'); model.feed(token, 'erasing', 100); model.feed(token, 'writing', value)
  view.status = {'phase': 'programming', 'operation': 'program', 'progress': model.snapshot()}
  expected = f'Overall {int(model.overall)}% | Writing firmware'
  monkeypatch.setattr(fpga, 'measure_text_cached', lambda *args: rl.Vector2(500, 44))
  monkeypatch.setattr(fpga, 'wrap_text', lambda font, text, *args: [text])
  labels = Mock()
  monkeypatch.setattr(fpga, 'gui_label', labels)
  monkeypatch.setattr(fpga.rl, 'draw_rectangle_rounded', Mock())
  monkeypatch.setattr(fpga.rl, 'draw_rectangle_rec', Mock())
  monkeypatch.setattr(view._start, 'render', Mock())
  rect = rl.Rectangle(550, 25, 1560, 800)
  bar = view.content_layout(rect)['bar']
  view._render(rect)
  calls = [c for c in labels.call_args_list if c.args[1] == expected]
  assert len(calls) == 2  # Shadow and foreground.
  foreground = calls[-1]
  track = foreground.args[0]
  assert track.x + track.width / 2 == bar.x + bar.width / 2
  assert bar.y <= track.y and track.y + track.height <= bar.y + bar.height
  assert foreground.args[2] == 64 and foreground.kwargs['alignment'] == fpga.TextAlignment.CENTER
  assert foreground.kwargs['font_weight'] == fpga.FontWeight.BOLD


def test_hiding_and_reopening_keeps_worker_and_rejects_duplicate_update(panel, monkeypatch):
  view, _, popen, _ = panel
  child = SimpleNamespace(poll=lambda: None, terminate=Mock(), kill=Mock())
  view.child = child
  view.hide_event()
  assert view.child is child
  view.show_event()
  view.status = {'phase': 'programming', 'substage': 'writing', 'percent': 20}
  view.confirm('program')
  assert view.child is child and not view.can_program() and view.scan is None
  child.terminate.assert_not_called()
  child.kill.assert_not_called()
  popen.assert_not_called()


def test_pending_confirmation_cannot_start_a_job_after_page_was_hidden(panel, monkeypatch):
  view, _, popen, _ = panel
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
  monkeypatch.setattr(fpga, 'devices', lambda: [programmer.Device('1-2', 'synthetic', 1, 2)])
  push = Mock()
  monkeypatch.setattr(fpga.gui_app, 'push_widget', push)
  view.confirm('program')
  finish_scan(view)
  dialog = push.call_args.args[0]
  view.hide_event()
  dialog._callback(DialogResult.CONFIRM)
  popen.assert_not_called()


def test_external_job_disables_start_and_hidden_recovery_operations_are_not_ui_actions(panel):
  view, _, popen, _ = panel
  view.status = {'phase': 'verifying'}
  assert not view.available() and view.action_text() == 'Updating...'
  view.status = {'phase': 'recovery_required', 'image_verified': True}
  assert view.action_text() == 'Retry'
  assert not hasattr(view, 'recovery_tools')
  for operation in ('preflight', 'verify', 'reboot'):
    view.confirm(operation)
    view.start(operation)
  assert view.scan is None
  popen.assert_not_called()


def test_start_click_can_expand_an_idle_card_during_its_own_render(panel, monkeypatch):
  view, _, popen, _ = panel
  view.status = {'phase': 'idle'}
  view._attempted = False
  monkeypatch.setattr(fpga, 'measure_text_cached', lambda *args: rl.Vector2(500, 44))
  monkeypatch.setattr(fpga, 'wrap_text', lambda font, text, *args: [text])
  monkeypatch.setattr(fpga, 'gui_label', Mock())
  monkeypatch.setattr(fpga.rl, 'draw_rectangle_rounded', Mock())
  monkeypatch.setattr(fpga.rl, 'draw_rectangle_rec', Mock())
  monkeypatch.setattr(view._start, 'render', lambda rect: setattr(view, '_attempted', True))
  rect = rl.Rectangle(0, 0, 1560, 800)
  assert 'bar' in view.content_layout(rect) and view.progress_text() == 'Update ready'
  view._render(rect)  # Button changes state after geometry was measured.
  assert 'bar' in view.content_layout(rect)
  view._render(rect)
  popen.assert_not_called()


def test_inline_buttons_share_parent_scroll_touch_guard_and_clip(panel):
  view, _, _, _ = panel
  view.set_touch_valid_callback(lambda: False)
  assert not view._start._touch_valid() and not hasattr(view, '_details')
  viewport = rl.Rectangle(550, 25, 1560, 1030)
  view.set_parent_rect(viewport)
  view._start.set_rect(rl.Rectangle(550, 1100, 300, 72))
  assert view._start._hit_rect.height == 0


def test_offscreen_inline_card_does_not_render_or_poll_buttons(panel, monkeypatch):
  view, _, _, _ = panel
  view._parent_rect = rl.Rectangle(550, 25, 1560, 1030)
  draw = Mock(side_effect=AssertionError('offscreen controls should not render'))
  monkeypatch.setattr(view._start, 'render', draw)
  view._render(rl.Rectangle(550, 1100, 1560, 200))
  draw.assert_not_called()


def test_confirmation_shows_description_and_lsusb_address_without_topology_or_serial(panel, monkeypatch):
  view, _, popen, _ = panel
  device = programmer.Device('3-1', 'synthetic-private', 3, 2, description='Xilinx Flexray Gateway Board')
  view.device, view.port = device, device.port
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
  labels = []
  monkeypatch.setattr(fpga, 'MaintenanceConfirmDialog', lambda label, callback, release_label=None: labels.append(label) or object())
  monkeypatch.setattr(fpga.gui_app, 'push_widget', Mock())
  view.confirm_selected('program')
  assert labels == ['003:002 - Xilinx Flexray Gateway Board']
  assert '3-1' not in labels[0] and device.serial not in labels[0]
  popen.assert_not_called()


def test_same_description_on_two_boards_selects_by_address_then_preserves_worker_binding(panel, monkeypatch):
  view, _, popen, _ = panel
  first = programmer.Device('3-1', 'synthetic-first', 3, 2, description='Xilinx Flexray Gateway Board')
  second = programmer.Device('3-2', 'synthetic-second', 3, 3, description=first.description)
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
  monkeypatch.setattr(fpga, 'devices', lambda: [first, second])
  monkeypatch.setattr(fpga.gui_app, 'push_widget', Mock())
  view.confirm_selected = Mock()
  view.confirm('program'); finish_scan(view)
  assert view.dialog.options == ['003:002 - Xilinx Flexray Gateway Board', '003:003 - Xilinx Flexray Gateway Board']
  view.dialog.selection = view.dialog.options[1]
  view.dialog._callback(DialogResult.CONFIRM)
  assert view.device is second and view.port == '3-2'
  view.confirm_selected.assert_called_once_with('program')
  popen.assert_not_called()


def test_unknown_description_falls_back_without_guessing_board_name_or_showing_topology():
  assert fpga.device_label(programmer.Device('3-1', 'synthetic-private', 3, 2)) == '003:002 - FTDI USB (0403:6011)'


def test_device_description_in_rich_confirmation_is_escaped(panel, monkeypatch):
  view, _, _, _ = panel
  device = programmer.Device('3-1', 'synthetic-private', 3, 2, description='<board> & test')
  captured = []
  monkeypatch.setattr(fpga.MaintenanceConfirmDialog, 'set_text', lambda self, text: captured.append(text))
  fpga.MaintenanceConfirmDialog(fpga.device_label(device), lambda result: None)
  assert '&lt;board&gt; &amp; test' in captured[0] and '<board>' not in captured[0]


@pytest.mark.parametrize('width', [1100, 1560, 2100])
def test_usb_address_is_inside_progress_bar_and_separate_from_version(panel, monkeypatch, width):
  view, _, _, _ = panel
  monkeypatch.setattr(fpga, 'measure_text_cached', lambda font, text, size: rl.Vector2(len(text) * 22, size))
  monkeypatch.setattr(fpga, 'wrap_text', lambda font, text, *args: [text])
  monkeypatch.setattr(view, 'firmware_values', lambda: ('255.255.255 / build 4294967295', '255.255.255 / build 4294967295'))
  board = programmer.Device('3-1', 'not-for-display', 3, 2, description='Xilinx Flexray Gateway Board')
  view.observe_usb([board])
  view.status = {'phase': 'programming', 'substage': 'writing', 'percent': 25, 'elapsed': 12345}
  layout = view.content_layout(rl.Rectangle(550, 25, width, 900))
  bar, usb = layout['bar'], layout['usb']
  assert bar.y <= usb.y and usb.y + usb.height < layout['progress'].y
  assert usb.x + usb.width < bar.x + bar.width
  assert layout['usb_lines'] == ['003:002 - Xilinx Flexray Gateway Board']
  assert board.serial not in str(layout) and board.port not in str(layout)
  assert 1 <= len(layout['version_lines']) <= 2 and 'elapsed' not in layout
  assert layout['bar'].y > layout['versions'].y + layout['versions'].height


def test_elapsed_is_absent_from_main_and_details_but_receipt_is_unchanged(panel):
  view, _, _, _ = panel
  view.status = {'phase': 'programming', 'substage': 'writing', 'percent': 42.3, 'elapsed': 9876.5}
  assert 'Elapsed' not in view.summary() + view.details()
  assert '9876' not in view.summary() + view.details()
  assert view.status['elapsed'] == 9876.5


def test_connection_is_unknown_before_a_fresh_check_and_after_reopening(panel):
  view, _, _, _ = panel
  assert view.connection_text() == 'USB not checked'
  view._usb_checked = True
  view.usb_message = 'FPGA USB connected.'
  assert view.connection_text() == 'USB connected'
  view.hide_event(); view.show_event()
  assert view.connection_text() == 'USB not checked'


@pytest.mark.parametrize('phase,label', [
  ('awaiting_onroad', 'Previous update record; running firmware check pending'), ('complete', 'Previous update record; running firmware check pending'),
  ('boot_unconfirmed', 'Previous update record; running firmware check pending'), ('boot_mismatch', 'Previous update record; running firmware check pending'),
  ('failed', 'Update failed'), ('recovery_required', 'Update failed'),
])
def test_completion_copy_distinguishes_finished_work_from_confirmed_running_firmware(panel, phase, label):
  view, _, _, _ = panel
  view.status = {'phase': phase, 'image_verified': True, 'boot_verified': phase == 'complete',
                 'substage': 'writing', 'percent': 100}
  assert view.progress_text() == label and view.progress_value() is None
  if phase == 'awaiting_onroad':
    assert 'separate' in view.footer_text() and not view.status['boot_verified']
    assert 'matches' not in view.footer_text()
  elif phase == 'complete':
    assert 'separate' in view.footer_text()
  elif phase in ('failed', 'recovery_required'):
    assert 'Update complete' not in view.progress_text() and 'Update successful' not in view.progress_text()


def test_substage_hundred_percent_is_not_update_complete_before_the_boot_request(panel):
  view, _, _, _ = panel
  for phase, substage in [('programming', 'writing'), ('programming', 'tool_verify'), ('verifying', 'readback')]:
    view.status = {'phase': phase, 'substage': substage, 'percent': 100}
    assert '%' not in view.progress_text()
  view.status = {'phase': 'rebooting', 'image_verified': True}
  assert view.progress_text() == 'Rebooting FPGA'


@pytest.mark.parametrize('age, expected', [(None, 'Previous session'), (12., '12 s ago')])
def test_compact_firmware_details_preserve_observation_age(panel, monkeypatch, age, expected):
  view, state, _, _ = panel
  state.defender_fpga = SimpleNamespace(view=SimpleNamespace(enabled=True, current='observed', target='target',
                                                            age=age, historical=True))
  monkeypatch.setattr(fpga, 'version_text', lambda identity: identity)
  assert 'Last drive observation: observed (' + expected + ')' in dict(view.detail_rows())['Firmware']


@pytest.fixture
def current_job(panel, monkeypatch):
  from openpilot.selfdrive.car.landrover.fpga.monitor import NoticeView, TARGET
  view, state, popen, _ = panel
  device = programmer.Device('3-1', 'synthetic-current-board', 3, 2, description='Xilinx Flexray Gateway Board')
  monkeypatch.setattr(fpga, 'devices', lambda: [device])
  monkeypatch.setattr(fpga, 'programming_configured', lambda *args: True)
  popen.return_value = SimpleNamespace(pid=4321, poll=lambda: 0)
  state.defender_fpga = SimpleNamespace(receiver=SimpleNamespace(manifest_hash='a' * 64),
                                      view=NoticeView(enabled=True, state='matching', bus=1, current=TARGET,
                                                      age=0., onroad=True, check_state='complete'))
  view.device, view.port = device, device.port
  view.start('program')
  assert popen.call_count == 1 and view._job_context is not None
  view.observe_usb([device])
  stamp = fpga.time.monotonic()
  view.status = {'phase': 'awaiting_onroad', 'operation': 'program', 'pid': 4321, 'boot_id': view._boot_id,
                 'started_at': stamp, 'manifest_sha256': 'a' * 64, 'device_identity': device.identity,
                 'firmware_version': fpga.EXPECTED_RELEASE['firmware_version'], 'build_id': fpga.EXPECTED_RELEASE['build_id'],
                 'image_verified': True, 'boot_verified': False, 'rebooted_at': stamp, 'diagnostic_bus': 1}
  return view, state, device


def test_current_readback_needs_running_confirmation_before_success(current_job):
  from openpilot.selfdrive.car.landrover.fpga.monitor import TARGET
  view, _, _ = current_job
  assert view.current_receipt() and not view.current_completion()
  assert view.progress_text() == 'Written and verified'
  assert view.footer_text() == fpga.RUNTIME_GUIDANCE
  view.status.update(phase='complete', boot_verified=True, verified_identity_at=fpga.time.monotonic(),
                     observed_identity=[TARGET.major, TARGET.minor, TARGET.patch, TARGET.build_id])
  assert view.current_completion() and view.progress_text() == 'Update and running firmware confirmed'
  assert 'Update complete' not in view.progress_text()


@pytest.mark.parametrize('change', ['boot', 'pid', 'start', 'manifest', 'release', 'build', 'identity', 'current_manifest'])
def test_mismatched_receipt_does_not_certify_the_connected_board(current_job, change):
  view, state, _ = current_job
  assert view.current_receipt()
  key, value = {'boot': ('boot_id', 'different-boot'), 'pid': ('pid', 4322), 'start': ('started_at', 0.),
                'manifest': ('manifest_sha256', 'b' * 64), 'release': ('firmware_version', '1.0.0'),
                'build': ('build_id', 1), 'identity': ('device_identity', 'other-board'),
                'current_manifest': ('manifest_sha256', 'a' * 64)}[change]
  view.status[key] = value
  if change == 'current_manifest':
    state.defender_fpga.receiver.manifest_hash = 'b' * 64
  assert not view.current_receipt() and view.progress_text() == 'Previous update record; running firmware check pending'


@pytest.mark.parametrize('change', ['disconnected', 'new_address', 'new_serial', 'multiple'])
def test_usb_continuity_loss_is_not_repaired_by_reconnecting_the_old_board(current_job, change):
  view, _, device = current_job
  assert view.current_receipt()
  replacement = {'disconnected': [], 'new_address': [programmer.Device(device.port, device.serial, device.bus, 3)],
                 'new_serial': [programmer.Device(device.port, 'another-board', device.bus, device.address)],
                 'multiple': [device, programmer.Device('3-2', 'second-board', 3, 4)]}[change]
  view.observe_usb(replacement)
  assert view._job_context is None and view.progress_text() == 'Previous update record; running firmware check pending'
  view.observe_usb([device])
  assert not view.current_receipt() and view.progress_text() == 'Previous update record; running firmware check pending'


@pytest.mark.parametrize('phase', ['complete', 'awaiting_onroad', 'boot_unconfirmed'])
def test_saved_success_is_history_even_when_matching_usb_and_can_are_present(panel, monkeypatch, phase):
  from openpilot.selfdrive.car.landrover.fpga.monitor import NoticeView, TARGET
  view, state, popen, _ = panel
  device = programmer.Device('3-1', 'synthetic-old-board', 3, 2)
  view.observe_usb([device])
  view.status = {'phase': phase, 'operation': 'program', 'image_verified': True, 'boot_verified': True,
                 'firmware_version': '2.0.0', 'build_id': 2, 'reported_at': 1797048000.}
  state.defender_fpga = SimpleNamespace(view=NoticeView(enabled=True, current=TARGET, state='matching', age=0.,
                                                      check_state='complete', bus=1, onroad=True))
  assert view.progress_text() == 'Previous update record; running firmware check pending' and not view.current_completion()
  rows = dict(view.inline_info_rows())
  assert '2.0.0 / build 2' in rows['Last operation']
  assert rows['USB connection'].startswith('003:002 - ')
  assert view.status['boot_verified'] is True
  popen.assert_not_called()


def test_hiding_discards_ui_verification_but_keeps_worker_and_saved_result(current_job):
  view, _, device = current_job
  receipt = dict(view.status)
  child = view.child
  view.hide_event(); view.show_event(); view.observe_usb([device])
  assert view.child is child and view.status == receipt
  assert view._job_context is None and view.progress_text() == 'Previous update record; running firmware check pending'


def test_recovery_latch_overrides_a_complete_receipt(current_job):
  view, _, _ = current_job
  view.status.update(phase='complete', recovery_required=True, boot_verified=True)
  assert view.progress_text() == 'Update failed'
  assert 'help' not in view.footer_text() and view.status['recovery_required']


@pytest.mark.parametrize('bad', ['expired', 'future', 'stale_view', 'wrong_bus', 'wrong_observation'])
def test_uncertain_can_observation_cannot_complete_the_current_job(current_job, bad):
  from dataclasses import replace
  from openpilot.selfdrive.car.landrover.fpga.monitor import TARGET
  view, state, _ = current_job
  stamp = fpga.time.monotonic()
  view.status.update(phase='complete', boot_verified=True, verified_identity_at=stamp,
                     observed_identity=[TARGET.major, TARGET.minor, TARGET.patch, TARGET.build_id])
  if bad == 'expired': view.status['verified_identity_at'] = stamp - 4
  if bad == 'future': view.status['verified_identity_at'] = stamp + 100
  if bad == 'stale_view': state.defender_fpga.view = replace(state.defender_fpga.view, age=3.)
  if bad == 'wrong_bus': view.status['diagnostic_bus'] = 0
  if bad == 'wrong_observation': view.status['observed_identity'] = [1, 0, 0, 1]
  assert not view.current_completion() and view.progress_text() == 'Written and verified'


def test_open_help_reads_usb_description_without_selecting_or_programming(panel, monkeypatch):
  view, _, popen, _ = panel
  device = programmer.Device('3-1', 'not-for-display', 3, 2, description='Xilinx Flexray Gateway Board')
  monkeypatch.setattr(fpga, 'devices', lambda: [device])
  view.status = {'phase': 'idle'}
  view._attempted = False
  view.show_details(); view._update_state()
  assert view.device is None  # Enumeration for display is not permission to select/program.
  label = dict(view.inline_info_rows())['USB connection']
  assert label == '003:002 - Xilinx Flexray Gateway Board'
  assert device.serial not in label and device.port not in label
  popen.assert_not_called()



def test_incomplete_usb_inventory_revokes_current_verification(current_job):
  view, _, device = current_job
  found = programmer.DeviceInventory()
  found.append(device)
  found.errors.append({'port': 'synthetic-unreadable', 'attribute': 'serial', 'errno': 13})
  assert view.current_receipt()
  view.observe_usb(found)
  assert view._job_context is None and not view.current_receipt()
  view.observe_usb([device])
  assert view.progress_text() == 'Previous update record; running firmware check pending'



def finished_progress():
  from openpilot.selfdrive.car.landrover.fpga.progress import JobProgress
  model = JobProgress('program'); model.prepare_done()
  for scope in ('probe', 'program', 'readback', 'reboot'): model.end(model.begin(scope))
  model.finish()
  return model.snapshot()


def test_overall_hundred_requires_current_job_successful_worker_exit_and_keeps_reception_separate(current_job):
  view, _, _ = current_job
  view.status.update(progress=finished_progress(), local_update_complete=True, write_result='passed',
                     tool_verify_result='passed', readback_result='passed', reboot_result='passed',
                     readback_bytes=1541500, expected_readback_bytes=1541500,
                     program_successes=1, readback_successes=1, fpga_boots=1)
  view.child = SimpleNamespace(poll=lambda: None)
  assert view.progress_value() == 99.9 and view.progress_text() == 'Overall 99% | Saving update result'
  view.child = SimpleNamespace(poll=lambda: 0)
  assert view.progress_value() == 100 and view.progress_text() == 'Written and verified'
  assert view.footer_text() == fpga.RUNTIME_GUIDANCE
  rows = dict(view.inline_info_rows())
  assert '1,541,500/1,541,500 bytes match' == rows['Full readback']
  assert rows['Operation counts'] == 'Write 1 | Readback 1 | Reboot 1'
  assert 'Last operation' not in rows
  view.status.update(phase='boot_unconfirmed')
  assert view.progress_value() == 100 and view.progress_text() == 'FPGA firmware not received'
  assert view.footer_text() == fpga.CAN_GUIDANCE


def test_completed_job_cannot_fill_a_new_or_reconnected_boards_bar(current_job):
  view, _, device = current_job
  view.status.update(progress=finished_progress(), local_update_complete=True)
  assert view.progress_value() == 100
  view.observe_usb([]); view.observe_usb([device])
  assert view.progress_value() is None and view.progress_text() == 'Previous update record; running firmware check pending'


@pytest.mark.parametrize('readback,reboot,write,label', [
  ('failed', 'pending', 'passed', 'Verification failed'),
  ('passed', 'failed', 'passed', 'Write verified; reboot failed'),
  ('passed', 'passed', 'passed', 'Write verified; finalization failed'),
  ('pending', 'pending', 'failed', 'Firmware write failed'),
])
def test_result_categories_do_not_turn_verified_writes_into_write_failures(panel, readback, reboot, write, label):
  view, _, _, _ = panel
  view.status = {'phase': 'recovery_required', 'recovery_required': True, 'local_update_complete': False,
                 'readback_result': readback, 'reboot_result': reboot, 'write_result': write, 'failed_step': 'readback'}
  assert view.progress_text() == label and 'Recovery required' not in view.footer_text()
  assert view.status['recovery_required'] is True


def test_normal_overall_progress_has_one_line_and_no_repeated_power_or_stage_rows(panel, monkeypatch):
  from openpilot.selfdrive.car.landrover.fpga.progress import JobProgress
  view, _, _, _ = panel
  model = JobProgress('program'); model.prepare_done(); model.end(model.begin('probe'))
  token = model.begin('program'); model.feed(token, 'erasing', 100); model.feed(token, 'writing', 50)
  view.status = {'phase': 'programming', 'operation': 'program', 'progress': model.snapshot()}
  assert view.progress_value() == 50 and view.progress_text() == 'Overall 50% | Writing firmware'
  assert view.footer_text() == ''
  monkeypatch.setattr(fpga, 'measure_text_cached', lambda *args: rl.Vector2(400, 44))
  monkeypatch.setattr(fpga, 'wrap_text', lambda font, text, *args: [text])
  layout = view.content_layout(rl.Rectangle(550, 25, 1560, 1030))
  assert layout['stage_text'] == '' and layout['progress_lines'] == ['Overall 50% | Writing firmware']
  assert not layout['caption'] and 'info_rows' not in layout
  assert layout['usb'].y >= layout['bar'].y


def test_malformed_overall_metadata_does_not_reuse_the_native_percent(panel):
  view, _, _, _ = panel
  view.status = {'phase': 'programming', 'operation': 'program', 'percent': 100,
                 'progress': {'schema': 1, 'overall_percent': 100}}
  assert view.progress_value() is None and '%' not in view.progress_text()



def test_local_verified_pending_runtime_is_amber_and_failure_is_red(current_job):
  view, _, _ = current_job
  view.status.update(progress=finished_progress(), local_update_complete=True)
  color = view.progress_color()
  assert (color.r, color.g, color.b) == (155, 100, 15)
  view.status.update(phase='recovery_required')
  color = view.progress_color()
  assert (color.r, color.g, color.b) == (170, 45, 35)



def test_final_stage_does_not_round_incomplete_work_up_to_hundred(panel):
  from openpilot.selfdrive.car.landrover.fpga.progress import JobProgress
  view, _, _, _ = panel
  model = JobProgress('program'); model.prepare_done()
  for scope in ('probe', 'program', 'readback', 'reboot'): model.end(model.begin(scope))
  assert model.overall == 99.9 and not model.finished
  view.status = {'phase': 'rebooting', 'operation': 'program', 'progress': model.snapshot()}
  assert view.progress_value() == 99.9 and view.progress_text().startswith('Overall 99%')
  assert '100%' not in view.progress_text()


def test_failure_caption_does_not_repeat_the_failed_stage_as_if_it_were_still_running(panel):
  view, _, _, _ = panel
  view.status = {'phase': 'recovery_required', 'readback_result': 'passed', 'reboot_result': 'failed',
                 'failed_step': 'reboot', 'usb_evidence': {'reason': 'missing'}}
  assert view.progress_text() == 'Write verified; reboot failed'
  assert 'USB disappeared' in view.footer_text() and 'Recovery required' not in view.footer_text()
  assert 'Rebooting' not in view.footer_text()



def test_stage_local_percent_is_only_a_distinct_inline_detail(panel):
  from openpilot.selfdrive.car.landrover.fpga.progress import JobProgress
  view, _, _, _ = panel
  model = JobProgress('program'); model.prepare_done(); model.end(model.begin('probe'))
  token = model.begin('program'); model.feed(token, 'erasing', 100); model.feed(token, 'writing', 72)
  view.status = {'phase': 'programming', 'operation': 'program', 'progress': model.snapshot(),
                 'substage': 'writing', 'percent': 72}
  assert view.progress_text().startswith('Overall 53%')
  assert dict(view.inline_info_rows())['Stage progress'] == '72.0%'
  view.status['substage'] = 'loading_helper'
  assert 'Stage progress' not in dict(view.inline_info_rows())


def test_only_current_update_request_or_live_child_holds_the_visible_offroad_screen(panel):
  view, state, _, _ = panel
  view.status = {'phase': 'programming'}  # A stale receipt alone must not hold a screen.
  view._sync_screen_hold()
  assert fpga.device.interactive_timeout_override == (None, None)
  view._hold_requested = True
  view._sync_screen_hold()
  assert fpga.device.interactive_timeout_override[1] is view._screen_hold
  view.status = {'phase': 'failed'}  # Keep the requested result visible, too.
  view._sync_screen_hold()
  assert fpga.device.interactive_timeout_override[1] is view._screen_hold
  state.is_offroad = lambda: False
  view._sync_screen_hold()
  assert fpga.device.interactive_timeout_override == (None, None)
  state.is_offroad = lambda: True
  view.child = SimpleNamespace(poll=lambda: None, terminate=Mock(), kill=Mock())
  view.hide_event()
  assert fpga.device.interactive_timeout_override == (None, None)
  view.show_event()
  assert fpga.device.interactive_timeout_override[1] is view._screen_hold
  view.child.terminate.assert_not_called()
  view.child.kill.assert_not_called()
  view.hide_event()
  assert fpga.device.interactive_timeout_override == (None, None)


@pytest.mark.parametrize('stage, label', [('loading_helper', 'Helper transfer (Upload)'), ('erasing', 'Erase'),
                                         ('writing', 'Write'), ('tool_verify', 'Verify'), ('readback', 'Full readback verification')])
def test_actual_native_substage_is_named_without_inventing_a_percentage(panel, stage, label):
  view, _, _, _ = panel
  view.status = {'phase': 'programming', 'substage': stage, 'percent': 100}
  assert view.progress_stage_text() == label
  assert view.progress_value() is None and '%' not in view.progress_text()


def test_cached_wrapped_connection_text_is_not_mutated_on_each_layout(panel, monkeypatch):
  view, _, _, _ = panel
  cached = {}
  def wrap(font, text, *args):
    return cached.setdefault(text, [text])
  monkeypatch.setattr(fpga, 'wrap_text', wrap)
  monkeypatch.setattr(fpga, 'measure_text_cached', lambda *args: rl.Vector2(400, 44))
  rect = rl.Rectangle(0, 0, 1560, 1030)
  first = view.content_layout(rect)
  for _ in range(20):
    latest = view.content_layout(rect)
    assert latest['height'] == first['height'] and latest['connection_lines'] == first['connection_lines']
  assert all(len(lines) == 1 for lines in cached.values())


def test_reused_helper_does_not_invent_upload_and_stale_substage_cannot_override_current_step(panel):
  from openpilot.selfdrive.car.landrover.fpga.progress import JobProgress
  view, _, _, _ = panel
  model = JobProgress('program'); model.prepare_done(); model.begin('probe')
  view.status = {'phase': 'probing', 'operation': 'program', 'progress': model.snapshot()}
  assert view.progress_stage_text() == '2/7 | Checking FPGA helper'
  view.status['substage'] = 'writing'
  assert view.progress_stage_text() == '2/7 | Checking FPGA helper'
  view.status['substage'] = 'loading_helper'
  assert view.progress_stage_text() == '2/7 | Helper transfer (Upload)'


def test_timer_refresh_runs_with_a_modal_above_the_card_and_unregisters_on_hide(panel, monkeypatch):
  view, _, _, _ = panel
  view.hide_event()
  add, remove = Mock(), Mock()
  monkeypatch.setattr(fpga.gui_app, 'add_nav_stack_tick', add)
  monkeypatch.setattr(fpga.gui_app, 'remove_nav_stack_tick', remove)
  view.show_event()
  add.assert_called_once_with(view._sync_screen_hold)
  view._hold_requested = True
  add.call_args.args[0]()  # App ticks run even when the confirmation dialog covers the card.
  assert fpga.device.interactive_timeout_override[1] is view._screen_hold
  view.hide_event()
  remove.assert_called_once_with(view._sync_screen_hold)
  assert fpga.device.interactive_timeout_override == (None, None)
