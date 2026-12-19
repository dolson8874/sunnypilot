"""Real Device timer API with a deterministic clock; no USB or worker actions."""
from types import SimpleNamespace
from unittest.mock import Mock

from openpilot.selfdrive.ui import ui_state as state
from openpilot.selfdrive.ui.landrover.fpga_screen import UpdateScreenHold


class TestDevice:
  __test__ = False
  interactive_timeout_override = state.Device.interactive_timeout_override
  set_override_interactive_timeout = state.Device.set_override_interactive_timeout
  tick = state.Device._update_wakefulness

  def __init__(self, clock):
    self.clock = clock
    self._override_interactive_timeout = None
    self._interactive_timeout_owner = None
    self._ignition = False
    self._prev_timed_out = False
    self._interactive_timeout_callbacks = [Mock()]
    self._set_awake = Mock()
    self._reset_interactive_timeout()

  def _reset_interactive_timeout(self):
    self._interaction_time = self.clock() + (self._override_interactive_timeout or 5)


def test_real_timer_does_not_navigate_during_update_and_restores_normal_timeout(monkeypatch):
  now = [0.]
  monkeypatch.setattr(state, 'ui_state', SimpleNamespace(ignition=False))
  monkeypatch.setattr(state, 'gui_app', SimpleNamespace(mouse_events=[], sunnypilot_ui=lambda: False))
  monkeypatch.setattr(state.time, 'monotonic', lambda: now[0])
  device = TestDevice(lambda: now[0])
  hold = UpdateScreenHold(device)
  for t in range(0, 601):
    now[0] = float(t)
    hold.update(True)
    device.tick()
  device._interactive_timeout_callbacks[0].assert_not_called()
  hold.update(False)
  assert device.interactive_timeout_override == (None, None)
  now[0] += 6.
  device.tick()
  device._interactive_timeout_callbacks[0].assert_called_once_with()


def test_previous_override_and_owner_are_restored_without_clearing_another_screen():
  device = TestDevice(lambda: 0.)
  previous = object()
  device.set_override_interactive_timeout(300, owner=previous)
  hold = UpdateScreenHold(device)
  hold.update(True)
  hold.update(False)
  assert device.interactive_timeout_override == (300, previous)
  hold.update(True)
  other = object()
  device.set_override_interactive_timeout(5, owner=other)
  hold.update(True)
  hold.update(False)
  assert device.interactive_timeout_override == (5, other)


def test_existing_ownerless_call_replaces_hold_and_is_not_overwritten_on_release():
  device = TestDevice(lambda: 0.)
  hold = UpdateScreenHold(device)
  hold.update(True)
  device.set_override_interactive_timeout(300)
  hold.update(True)
  hold.update(False)
  assert device.interactive_timeout_override == (300, None)
