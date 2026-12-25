"""Opening an eligible menu allows CAN observation, never vehicle actions."""
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
import raylib_nb as rl

from openpilot.selfdrive.ui.landrover import fpga
from openpilot.selfdrive.ui.landrover.tests.test_fpga import panel as _panel
from openpilot.selfdrive.car.landrover.fpga.monitor import NoticeView, TARGET
from openpilot.selfdrive.car.landrover.fpga.update_policy import Observation
from openpilot.selfdrive.car.landrover.fpga.programmer import Device

panel = _panel


def install_monitor(view, state, *, check='complete'):
  now = fpga.time.monotonic()
  monitor = NS(
    view=NoticeView(enabled=True, current=TARGET, state='matching', check_state=check, bus=1,
                    age=0., onroad=False, observation_mode='menu', identity_source='menu',
                    check_started=now-1., menu_visible=True),
    policy=NS(record=Observation(TARGET, now, 'test-boot', 'menu')),
    boot='test-boot', menu_owner=view,
    set_menu_visible=Mock(), restart_menu_check=Mock(),
  )
  state.defender_fpga = monitor
  return monitor


def test_menu_lifecycle_and_visible_viewport_scope_the_observer(panel):
  view, state, popen, _ = panel
  monitor = install_monitor(view, state)
  view._sync_screen_hold()
  monitor.set_menu_visible.assert_called_with(view, True)
  view._rect = rl.Rectangle(0, 1500, 1500, 500)
  view._parent_rect = rl.Rectangle(0, 0, 2160, 1080)
  view._sync_screen_hold()
  monitor.set_menu_visible.assert_called_with(view, False)
  view._parent_rect = None
  view.status = {'phase': 'programming'}
  view._sync_screen_hold()
  monitor.set_menu_visible.assert_called_with(view, False)
  view.hide_event()
  monitor.set_menu_visible.assert_called_with(view, False)
  popen.assert_not_called()


def test_wrong_vehicle_and_onroad_do_not_request_menu_can(panel):
  view, state, popen, params = panel
  monitor = install_monitor(view, state)
  state.is_offroad = lambda: False
  view._sync_screen_hold()
  monitor.set_menu_visible.assert_called_with(view, False)
  state.is_offroad = lambda: True
  params.put('CarPlatformBundle', {'platform': 'TOYOTA'}, block=True)
  view._sync_screen_hold()
  monitor.set_menu_visible.assert_called_with(view, False)
  popen.assert_not_called()


@pytest.mark.parametrize('bad', ['hidden', 'busy', 'wrong_owner', 'old_stamp', 'onroad_record', 'expired', 'wrong_bus'])
def test_menu_identity_needs_a_current_owner_epoch_and_fresh_record(panel, bad):
  view, state, popen, _ = panel
  monitor = install_monitor(view, state)
  assert view.received_firmware_state() == 'matching'
  if bad == 'hidden': view._shown = False
  elif bad == 'busy': view.status = {'phase': 'programming'}
  elif bad == 'wrong_owner': monitor.menu_owner = object()
  elif bad == 'old_stamp': monitor.policy.record = replace(monitor.policy.record, stamp=monitor.view.check_started-.1)
  elif bad == 'onroad_record': monitor.policy.record = replace(monitor.policy.record, source='onroad')
  elif bad == 'expired': monitor.view = replace(monitor.view, check_state='expired')
  elif bad == 'wrong_bus': monitor.view = replace(monitor.view, bus=0)
  assert view.received_firmware_state() is None
  assert not view.current_completion()  # A CAN report is not a saved flash receipt.
  popen.assert_not_called()


def test_live_menu_identity_and_missing_can_have_distinct_non_failure_copy(panel):
  view, state, popen, _ = panel
  monitor = install_monitor(view, state)
  assert view.progress_text() == 'Received firmware matches the file'
  view.observe_usb([Device('1-2', 'test', 1, 2)])
  monitor.restart_menu_check.assert_called_once_with(view)
  monitor.view = replace(monitor.view, check_state='expired')
  view.usb_message = 'FPGA USB connected.'
  assert view.progress_text() == 'USB connected; running firmware check pending'
  assert 'power saving' in view.footer_text()
  assert view.progress_state() == 'unknown'
  assert (view.progress_color().r, view.progress_color().g) == (25, 105)
  popen.assert_not_called()


def test_stored_notice_is_shown_as_history_and_clears_when_pending_is_cleared(monkeypatch):
  from openpilot.selfdrive.ui.landrover import fpga_notice
  from openpilot.selfdrive.car.landrover.tests.test_fpga_notifications import OLD

  draw = Mock()
  monkeypatch.setattr(fpga_notice, 'gui_label', draw)
  monkeypatch.setattr(fpga_notice, 'tr', lambda value: value)
  monkeypatch.setattr(fpga_notice.rl, 'draw_rectangle_rounded', Mock())
  monitor = NS(view=NoticeView(enabled=True, state='waiting', onroad=True, pending=OLD, current=OLD,
                              target=TARGET, onroad_due=True), acknowledge=Mock())
  notice = fpga_notice.OnroadFpgaNotice(clock=lambda: 10.)
  rect = rl.Rectangle(0, 0, 2160, 1080)
  notice.render(rect, monitor)
  labels = [call.args[1] for call in draw.call_args_list]
  assert 'Stored FPGA update reminder' in labels
  monitor.acknowledge.assert_called_once_with('onroad')
  draw.reset_mock()
  monitor.view = replace(monitor.view, state='matching', current=TARGET, pending=None, onroad_due=False)
  notice.render(rect, monitor)
  draw.assert_not_called()
