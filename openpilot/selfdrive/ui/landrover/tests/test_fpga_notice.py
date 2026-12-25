from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import raylib_nb as rl
import pytest

from openpilot.selfdrive.car.landrover.fpga.monitor import NoticeView, TARGET
from openpilot.selfdrive.ui.landrover import fpga_notice as module
from openpilot.system.flexray_logd.diagnostics import FirmwareIdentity

OLD = FirmwareIdentity(1, 1, 0, 6)


@pytest.fixture(autouse=True)
def english_source_labels(monkeypatch):
  monkeypatch.setattr(module, 'tr', lambda value: value)


def monitor(onroad):
  view = NoticeView(enabled=True, state='recommended', bus=1, current=OLD, pending=OLD,
                    onroad=onroad, onroad_due=onroad, offroad_due=not onroad, historical=not onroad, cycle=1, age=1.)
  return SimpleNamespace(view=view, acknowledge=Mock(), params=object())


def test_onroad_notice_contains_menu_guidance_and_defers_to_driving_alerts(monkeypatch):
  labels = Mock()
  monkeypatch.setattr(module, 'gui_label', labels)
  monkeypatch.setattr(module.rl, 'draw_rectangle_rounded', Mock())
  m = monitor(True)
  now = [10.]
  notice = module.OnroadFpgaNotice(clock=lambda: now[0])
  rect = rl.Rectangle(0., 0., 2160., 1080.)
  notice.render(rect, m, allowed=False)
  m.acknowledge.assert_not_called()
  labels.assert_not_called()
  now[0] = 100.
  notice.render(rect, m)
  m.acknowledge.assert_called_once_with('onroad')
  assert module.UPDATE_GUIDANCE in [call.args[1] for call in labels.call_args_list]
  assert all(0 <= call.args[0].x < call.args[0].x + call.args[0].width <= 2160 for call in labels.call_args_list)
  labels.reset_mock()
  m.view = replace(m.view, onroad_due=False)
  now[0] = 109.
  notice.render(rect, m)
  assert 'FPGA update needed' in [call.args[1] for call in labels.call_args_list]
  assert m.acknowledge.call_count == 1


def test_matching_disabled_or_other_vehicle_never_show_a_notice(monkeypatch):
  draw = Mock()
  monkeypatch.setattr(module, 'gui_label', draw)
  notice = module.OnroadFpgaNotice(clock=lambda: 10.)
  m = monitor(True)
  for view in (NoticeView(), replace(m.view, state='matching', current=TARGET, pending=None),
               replace(m.view, state='stale', pending=None), replace(m.view, onroad=False)):
    m.view = view
    notice.render(rl.Rectangle(0, 0, 2160, 1080), m)
  draw.assert_not_called()
  m.acknowledge.assert_not_called()


def test_offroad_card_view_uses_registered_settings_callback_without_a_second_updater(monkeypatch):
  monkeypatch.setattr(module.gui_app, 'font', lambda *args: rl.Font())
  m = monitor(False)
  notice = module.OffroadFpgaNotice()
  monkeypatch.setattr(notice, 'render', Mock())
  rect = rl.Rectangle(40, 145, 1305, 855)
  assert notice.render_if_needed(rect, m)
  notice._dismiss()
  m.acknowledge.assert_called_once_with('offroad')
  m.acknowledge.reset_mock()
  open_settings = Mock()
  notice.set_open_callback(open_settings)
  push = Mock()
  monkeypatch.setattr(module.gui_app, 'push_widget', push)
  notice._open()
  m.acknowledge.assert_called_once_with('offroad')
  open_settings.assert_called_once_with()
  push.assert_not_called()
  m.view = replace(m.view, offroad_due=False)
  assert not notice.render_if_needed(rect, m)


def test_details_distinguish_current_historical_and_unknown_reception():
  view = monitor(False).view
  assert 'Last drive observation' in module.firmware_details(view)
  assert '1.1.0 / build 6' in module.firmware_details(view)
  assert '2.0.0 / build 6' in module.firmware_details(view)
  assert 'Received firmware' in module.firmware_details(replace(view, onroad=True, historical=False))
  previous = replace(view, age=None, state='waiting')
  assert 'Previous session' in module.firmware_details(previous)
  assert 'Waiting' in module.firmware_details(None)


def test_pending_badge_survives_ui_restart_and_uses_space_left_of_debug(monkeypatch):
  labels = Mock()
  monkeypatch.setattr(module, 'gui_label', labels)
  monkeypatch.setattr(module.rl, 'draw_rectangle_rounded', Mock())
  m = monitor(True)
  m.view = replace(m.view, onroad_due=False)
  notice = module.OnroadFpgaNotice(clock=lambda: 100.)
  rect = rl.Rectangle(0, 0, 2160, 1080)
  notice.render(rect, m, right_debug=True)
  assert [c.args[1] for c in labels.call_args_list] == ['FPGA update needed', 'Vehicle > FPGA (Offroad)']
  assert all(c.args[0].x + c.args[0].width < 2160 - 240 for c in labels.call_args_list)
  m.acknowledge.assert_not_called()
  labels.reset_mock()
  notice.render(rect, m, allowed=False, right_debug=True)
  labels.assert_not_called()
  m.view = replace(m.view, state='matching', pending=None)
  notice.render(rect, m)
  labels.assert_not_called()


def test_offroad_notice_selects_existing_land_rover_and_focuses_inline_card(monkeypatch):
  from enum import IntEnum
  key = IntEnum('Panel', ['DEVICE', 'LANDROVER'])
  focus = Mock()
  panel = SimpleNamespace(focus_fpga=focus)
  settings = SimpleNamespace(_panels={key.DEVICE: object(), key.LANDROVER: SimpleNamespace(instance=panel)})
  notice = SimpleNamespace(set_open_callback=Mock())
  home = SimpleNamespace(_fpga_notice=notice)
  events = []
  open_settings = Mock(side_effect=lambda target: events.append(('open', target)))
  focus.side_effect = lambda: events.append(('focus',))
  module.connect_fpga_notice(home, settings, open_settings)
  callback = notice.set_open_callback.call_args.args[0]
  callback()
  assert events == [('open', key.LANDROVER), ('focus',)]
  assert settings._panels[key.LANDROVER].instance is panel


def test_notice_without_navigation_does_not_dismiss_or_construct_updater(monkeypatch):
  monkeypatch.setattr(module.gui_app, 'font', lambda *args: rl.Font())
  notice = module.OffroadFpgaNotice()
  notice.monitor = monitor(False)
  notice._open()
  notice.monitor.acknowledge.assert_not_called()
