from types import SimpleNamespace

import pytest
import pyray as rl

from openpilot.selfdrive.ui.mici.onroad.driver_state import DriverStateRenderer as CompactDriverState
from openpilot.selfdrive.ui.onroad.driver_state import BTN_SIZE, DriverStateRenderer
from openpilot.selfdrive.ui.sunnypilot import model_info
from openpilot.selfdrive.ui.sunnypilot.onroad import lane_preference as overlay
from openpilot.system.ui.lib.application import MouseEvent, MousePos


def test_menu_onroad_and_overlay_keep_fresh_control_guards(monkeypatch):
  cs = SimpleNamespace(canValid=True, standstill=False, vEgo=8.0, steerFaultTemporary=False, steerFaultPermanent=False,
                       steeringPressed=False, leftBlinker=False, rightBlinker=False)
  cc = SimpleNamespace(latActive=False)
  ss = SimpleNamespace(alertType=model_info.BELOW_STEER_SPEED_WARNING, alertSize="small", enabled=False, state="disabled")
  mads = SimpleNamespace(state="enabled", enabled=True)
  model = SimpleNamespace(meta=SimpleNamespace(laneChangeState="off"))

  class Streams(dict):
    pass

  sm = Streams(carState=cs, carControl=cc, selfdriveState=ss, selfdriveStateSP=SimpleNamespace(mads=mads), modelV2=model)
  sm.valid = dict.fromkeys(sm, True)
  sm.recv_time = dict.fromkeys(sm, 1.0)
  mode = SimpleNamespace(offroad=False)
  params = SimpleNamespace(put=lambda key, value: saved.append((key, value)))
  saved = []
  monkeypatch.setattr(model_info, "ui_state", SimpleNamespace(is_offroad=lambda: mode.offroad, sm=sm, params=params))
  monkeypatch.setattr(model_info.time, "monotonic", lambda: 1.1)
  monkeypatch.setattr(model_info, "lane_preference_available", lambda: True)
  allowed = model_info.onroad_lane_preference_edit_allowed
  assert allowed()
  assert model_info.lane_preference_edit_allowed()
  assert model_info.save_lane_preference(2, allow_onroad=True)
  assert saved == [(model_info.PREFERENCE_PARAM, 2)]

  mads.state = "overriding"
  assert not allowed()
  mads.state = "enabled"
  cs.steeringPressed = True
  assert not allowed()
  cs.steeringPressed = False
  ss.alertType = "other/warning"
  assert not allowed()
  ss.alertSize = "none"
  cc.latActive = True
  assert allowed()
  model.meta.laneChangeState = "laneChangeStarting"
  assert not allowed()
  model.meta.laneChangeState = "off"
  sm.recv_time["carControl"] = 0.8
  assert not allowed()
  assert not model_info.lane_preference_edit_allowed()
  assert not model_info.save_lane_preference(3, allow_onroad=True)
  assert saved == [(model_info.PREFERENCE_PARAM, 2)]

  cs.standstill, cs.vEgo = True, 0.0
  assert model_info.lane_preference_edit_allowed()
  sm.recv_time["carState"] = 0.8
  assert not model_info.lane_preference_edit_allowed()
  mode.offroad = True
  assert model_info.lane_preference_edit_allowed()
  assert model_info.save_lane_preference(4, allow_onroad=True)


@pytest.mark.parametrize("compact, center", [(True, (268, 120)), (False, (1080, 540))])
def test_face_opens_centered_panel_and_inactivity_hides_it(monkeypatch, compact, center):
  state = SimpleNamespace(now=0.0, value=-2, allowed=True)
  edits = []
  monkeypatch.setattr(overlay.time, "monotonic", lambda: state.now)
  monkeypatch.setattr(overlay, "onroad_lane_preference_edit_allowed", lambda: state.allowed)
  monkeypatch.setattr(overlay, "current_lane_preference", lambda: state.value)

  def save(level, *, from_driving_view):
    assert from_driving_view
    if level not in range(-10, 11):
      return False
    state.value = level
    edits.append(level)
    return True

  monkeypatch.setattr(overlay, "save_lane_preference", save)
  panel = overlay.OnroadLanePreference(compact=compact)
  face = rl.Rectangle(10, 10, 60, 60)
  icon = (40, 40)

  def update(now, events=None, trigger=face):
    state.now = now
    events = [] if events is None else events
    panel.update(events, trigger, center)
    return events

  def touch(point, t, down=False, up=False):
    return MouseEvent(MousePos(*point), 0, down, up, down and not up, t)

  def tap(point, t):
    return [touch(point, t, down=True), touch(point, t, up=True)]

  assert len(update(0, tap(center, 0))) == 2
  assert panel._panel() is None
  assert not update(0, tap(icon, 0))
  assert panel._deadline == 5 and not edits
  rect = panel._panel()
  assert (rect.x + rect.width / 2, rect.y + rect.height / 2) == center
  minus = (rect.x + 10, center[1])

  assert not update(1, tap(minus, 1))
  assert not update(2, tap(minus, 2))
  assert edits == [-3, -4] and panel._deadline == 7
  update(6.9)
  assert panel._panel() is not None
  update(7)
  assert panel._panel() is None and panel._level == -4

  assert len(update(8, tap(icon, 8), trigger=None)) == 2
  assert panel._panel() is None
  assert not update(9, tap(icon, 9))
  assert not update(10, [touch(minus, 10, down=True)])
  assert not update(10.1, [touch(minus, 10.1, up=True)], trigger=None)
  assert edits == [-3, -4] and panel._panel() is None

  state.value = -10
  update(11, tap(icon, 11))
  assert not update(12, tap(minus, 12))
  assert edits == [-3, -4] and panel._deadline == 16


def test_face_hit_areas_follow_existing_icon_visibility_and_position():
  compact = SimpleNamespace(should_draw=True, _fade_filter=SimpleNamespace(x=0.9), rect=rl.Rectangle(16, 10, 60, 60))
  assert CompactDriverState.face_touch_rect(compact) == compact.rect
  compact.should_draw = False
  assert CompactDriverState.face_touch_rect(compact) is None

  wide = SimpleNamespace(is_visible=True, position_x=1950.0, position_y=920.0)
  box = DriverStateRenderer.face_touch_rect(wide)
  assert (box.x + BTN_SIZE / 2, box.y + BTN_SIZE / 2) == (1950, 920)
  wide.is_visible = False
  assert DriverStateRenderer.face_touch_rect(wide) is None
