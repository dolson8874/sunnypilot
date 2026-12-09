"""Maintenance UI is read-only until a separate explicitly confirmed job starts."""
from types import SimpleNamespace
from unittest.mock import Mock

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
  popen = Mock(return_value=SimpleNamespace(poll=lambda: None))
  monkeypatch.setattr(fpga.subprocess, 'Popen', popen)
  view = fpga.FpgaUpdatePanel(params)
  return view, state, popen, params


def test_menu_open_is_read_only_with_visible_connection_help(panel):
  view, state, popen, params = panel
  view.show_event()
  assert view._connection.description_visible and view._status.description_visible
  assert 'Micro USB (5-pin)' in view._connection.description
  assert 'USB2' in view._connection.description and 'USB-C to USB-A' in view._connection.description
  view._update_state()
  assert 'not connected' in view.details()
  assert not view.can_program()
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
  push = Mock()
  monkeypatch.setattr(fpga.gui_app, 'push_widget', push)
  captured = {}
  def dialog(text, button, callback):
    captured['callback'] = callback
    return 'confirmation'
  monkeypatch.setattr(fpga, 'ConfirmDialog', dialog)
  view.confirm('program')
  popen.assert_not_called()
  captured['callback'](DialogResult.CANCEL)
  popen.assert_not_called()
  view.confirm('program')
  state.is_offroad = lambda: False
  captured['callback'](DialogResult.CONFIRM)
  popen.assert_not_called()
  state.is_offroad = lambda: True
  view.confirm('program')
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
  assert worker.TRUSTED_IMAGE_SHA256 == '54bfcc04a409d88b1f56b6728d663ff4367e20c430cb0d3f7f1f74e074a6ecba'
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
  assert not view.can_program()
  popen.assert_not_called()


def test_identity_bus_is_explicit_offroad_only_and_never_starts_programming(panel, monkeypatch):
  view, state, popen, params = panel
  assert view._bus_label() == 'Disabled'
  callback = {}
  def dialog(title, options, current, **kwargs):
    assert options == ['Disabled', 'CAN0', 'CAN1', 'CAN2', 'CAN3']
    assert current == 'Disabled'
    callback.update(kwargs)
    return SimpleNamespace(selection='CAN1')
  push = Mock()
  monkeypatch.setattr(fpga, 'MultiOptionDialog', dialog)
  monkeypatch.setattr(fpga.gui_app, 'push_widget', push)
  view.choose_bus()
  state.is_offroad = lambda: False
  callback['callback'](DialogResult.CONFIRM)
  assert params.get('FlexrayDiagnosticBus', return_default=True) == -1
  state.is_offroad = lambda: True
  callback['callback'](DialogResult.CONFIRM)
  assert params.get('FlexrayDiagnosticBus') == 1 and view._bus_label() == 'CAN1'
  state.is_offroad = lambda: False
  view.choose_bus()
  push.assert_called_once()
  params.put('CarPlatformBundle', {'platform': 'RANGEROVER_VOGUE_2017'}, block=True)
  state.is_offroad = lambda: True
  assert not view.available()
  view.choose_bus()
  push.assert_called_once()
  popen.assert_not_called()
