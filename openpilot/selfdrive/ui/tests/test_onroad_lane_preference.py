from types import SimpleNamespace

from openpilot.selfdrive.ui.sunnypilot import model_info
from openpilot.selfdrive.ui.sunnypilot.onroad import lane_preference as overlay
from openpilot.system.ui.lib.application import MouseEvent, MousePos


def test_onroad_edit_requires_fresh_control_and_allows_defender_low_speed_warning(monkeypatch):
  cs = SimpleNamespace(canValid=True, vEgo=8.0, steerFaultTemporary=False, steerFaultPermanent=False,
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
  monkeypatch.setattr(model_info, "ui_state", SimpleNamespace(is_offroad=lambda: False, sm=sm))
  monkeypatch.setattr(model_info.time, "monotonic", lambda: 1.1)
  monkeypatch.setattr(model_info, "lane_preference_available", lambda: True)
  allowed = model_info.onroad_lane_preference_edit_allowed
  assert allowed()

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
  sm.recv_time['carControl'] = 0.8
  assert not allowed()


def test_open_and_each_valid_tap_reset_timer_and_consume_only_overlay_touches(monkeypatch):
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
  panel = overlay.OnroadLanePreference(compact=True)

  def update(now, events=None, position=(268, 120)):
    state.now = now
    events = [] if events is None else events
    panel.update(events, position)
    return events

  def touch(x, t, down=False, up=False):
    return MouseEvent(MousePos(x, 120), 0, down, up, down and not up, t)

  assert not update(0, [touch(268, 0, down=True), touch(268, 0, up=True)])
  assert panel._deadline == 3 and not edits
  assert not update(1, [touch(190, 1, down=True), touch(190, 1, up=True)])
  assert not update(2, [touch(190, 2, down=True), touch(190, 2, up=True)])
  assert edits == [-3, -4] and panel._deadline == 5
  update(5)
  assert panel._deadline is None and panel._level == -4

  assert len(update(6, [touch(20, 6, down=True), touch(268, 6, up=True)])) == 2
  update(7, [touch(268, 7, down=True), touch(268, 7, up=True)])
  assert not update(8, [touch(190, 8, down=True)])
  state.allowed = False
  assert not update(8.1, [touch(190, 8.1, up=True)])
  assert edits == [-3, -4] and panel._deadline is None

  state.value = -10
  state.allowed = True
  update(9, [touch(268, 9, down=True), touch(268, 9, up=True)])
  assert not update(10, [touch(190, 10, down=True), touch(190, 10, up=True)])
  assert edits == [-3, -4] and panel._deadline == 12
