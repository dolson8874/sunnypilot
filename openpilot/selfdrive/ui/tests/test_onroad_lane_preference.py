from types import SimpleNamespace

import numpy as np
import pytest
import raylib_nb as rl

from openpilot.cereal import log
from openpilot.selfdrive.ui.mici.onroad import augmented_road_view as compact_view
from openpilot.selfdrive.ui.mici.onroad import hud_renderer as compact_hud
from openpilot.selfdrive.ui.mici.onroad.alert_renderer import Alert
from openpilot.selfdrive.ui.onroad import augmented_road_view as wide_view
from openpilot.selfdrive.ui.sunnypilot import model_info
from openpilot.selfdrive.ui.sunnypilot.onroad import blendful
from openpilot.selfdrive.ui.sunnypilot.onroad import lane_preference as overlay
from openpilot.selfdrive.ui.sunnypilot.onroad import speed_renderer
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
def test_hud_tap_opens_panel_and_inactivity_hides_it(monkeypatch, compact, center):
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
  hud_target = rl.Rectangle(10, 10, 60, 60)
  hud_center = (40, 40)

  def update(now, events=None, trigger=hud_target):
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
  assert not update(0, tap(hud_center, 0))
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

  assert len(update(8, tap(hud_center, 8), trigger=None)) == 2
  assert panel._panel() is None
  assert not update(9, tap(hud_center, 9))
  assert not update(10, [touch(minus, 10, down=True)])
  assert not update(10.1, [touch(minus, 10.1, up=True)], trigger=None)
  assert edits == [-3, -4] and panel._panel() is None

  state.value = -10
  update(11, tap(hud_center, 11))
  assert not update(12, tap(minus, 12))
  assert edits == [-3, -4] and panel._deadline == 16


@pytest.mark.parametrize("metric, unit", [(True, "km/h"), (False, "mph")])
def test_wide_speed_digits_follow_sidebar_and_ignore_unit_and_max_taps(monkeypatch, metric, unit):
  state = SimpleNamespace(hide_v_ego_ui=False, is_metric=metric)
  monkeypatch.setattr(speed_renderer, "ui_state", state)
  monkeypatch.setattr(speed_renderer, "tr", lambda s: s)
  monkeypatch.setattr(speed_renderer, "measure_text_cached", lambda _, text, size: rl.Vector2(len(text) * 30, size * 1.24))
  drawn = []
  monkeypatch.setattr(speed_renderer.rl, "draw_text_ex", lambda _, text, pos, *args: drawn.append((text, pos)))
  renderer = SimpleNamespace(speed=44, _font_bold=None, _font_medium=None)
  events = []
  monkeypatch.setattr(wide_view.gui_app, "_mouse_events", events)
  monkeypatch.setattr(wide_view, "device", SimpleNamespace(awake=True))
  monkeypatch.setattr(wide_view, "ui_state", SimpleNamespace(sm=None))
  panel = overlay.OnroadLanePreference(compact=False)
  monkeypatch.setattr(overlay, "onroad_lane_preference_edit_allowed", lambda: True)
  monkeypatch.setattr(overlay, "current_lane_preference", lambda: 0)
  view = SimpleNamespace(enabled=True,
                         _hud_renderer=SimpleNamespace(speed_renderer=renderer), _lane_preference=panel)
  low_speed = Alert(size=log.SelfdriveState.AlertSize.small, alert_type=model_info.BELOW_STEER_SPEED_WARNING)
  can_error = Alert(size=log.SelfdriveState.AlertSize.small, alert_type="canError/immediateDisable")
  for sidebar_width in (0, 300):
    view._content_rect = rl.Rectangle(sidebar_width, 0, 2160 - sidebar_width, 1080)
    speed_renderer.SpeedRenderer.render(renderer, view._content_rect)
    (speed_text, speed_pos), (unit_text, unit_pos) = drawn[-2:]
    assert speed_text == "44" and unit_text == unit
    unit_center = MousePos(unit_pos.x + len(unit) * 15, 290)
    speed_center = MousePos(speed_pos.x + 30, 180)
    assert renderer.speed_touch_rect.y + renderer.speed_touch_rect.height == pytest.approx(unit_pos.y)
    for point in (unit_center, MousePos(sidebar_width + 140, 130)):
      events[:] = [MouseEvent(point, 0, True, False, True, 0), MouseEvent(point, 0, False, True, False, 0)]
      wide_view.AugmentedRoadView._update_lane_preference(view, None)
      assert len(events) == 2 and not panel.is_open
    for alert in (None, low_speed):
      events[:] = [MouseEvent(speed_center, 0, True, False, True, 0), MouseEvent(speed_center, 0, False, True, False, 0)]
      wide_view.AugmentedRoadView._update_lane_preference(view, alert)
      assert not events and panel.is_open
      wide_view.AugmentedRoadView._update_lane_preference(view, can_error)
      assert not panel.is_open
  state.hide_v_ego_ui = True
  speed_renderer.SpeedRenderer.render(renderer, view._content_rect)
  assert renderer.speed_touch_rect is None


def test_wide_speed_tap_keeps_initial_width_and_cancels_when_layout_or_eligibility_changes(monkeypatch):
  state = SimpleNamespace(allowed=True)
  monkeypatch.setattr(overlay, "onroad_lane_preference_edit_allowed", lambda: state.allowed)
  monkeypatch.setattr(overlay, "current_lane_preference", lambda: 1)
  panel = overlay.OnroadLanePreference(compact=False)
  three_digits, two_digits = rl.Rectangle(90, 70, 320, 180), rl.Rectangle(130, 70, 240, 180)
  point, center = MousePos(100, 180), (250, 540)
  for changed, allowed, visible, opens in ((False, True, True, True), (True, True, True, False),
                                           (False, False, True, False), (False, True, False, False)):
    state.allowed = True
    panel.update([MouseEvent(point, 0, True, False, True, 0)], three_digits, center)
    state.allowed = allowed
    events = [MouseEvent(point, 0, False, True, False, 0)]
    panel.update(events, two_digits if visible else None, (center[0] + 150, center[1]) if changed else center)
    assert panel.is_open is opens
    assert not events
    panel.close()


def test_wide_readout_visibility_and_placement_in_driving_view(monkeypatch):
  monkeypatch.setattr(wide_view, "ui_state", SimpleNamespace(sm=None))
  monkeypatch.setattr(wide_view, "device", SimpleNamespace(awake=True))
  state = SimpleNamespace(alert=None)
  drawn = []
  panel = SimpleNamespace(is_open=False, render=lambda: None)
  view = SimpleNamespace(enabled=True, _lane_preference=panel, _content_rect=rl.Rectangle(330, 30, 1800, 1020),
                         alert_renderer=SimpleNamespace(get_alert=lambda _: state.alert),
                         _update_lane_preference=lambda _: None,
                         _hud_renderer=SimpleNamespace(speed_renderer=SimpleNamespace(unit_bottom=331)),
                         model_renderer=SimpleNamespace(blendful=SimpleNamespace(draw_preference_readout=lambda *args: drawn.append(args))))
  wide_view.AugmentedRoadView._render_lane_preference(view)
  assert len(drawn) == 1 and drawn[0][1] == 344
  panel.is_open = True
  wide_view.AugmentedRoadView._render_lane_preference(view)
  panel.is_open = False
  state.alert = Alert(size=log.SelfdriveState.AlertSize.small, alert_type=model_info.BELOW_STEER_SPEED_WARNING)
  wide_view.AugmentedRoadView._render_lane_preference(view)
  assert len(drawn) == 1


def test_wide_blendful_readout_requires_fresh_applied_nonzero_preference(monkeypatch):
  class Streams(dict):
    pass

  data = SimpleNamespace(blendfulPreference=0, blendfulPreferenceReady=True, blendfulTrust=0.8, blendfulCurvature=0.0)
  cs = SimpleNamespace(vEgo=20.0, canValid=True, steerFaultTemporary=False, steerFaultPermanent=False)
  cc = SimpleNamespace(latActive=True)
  sm = Streams(modelDataV2SP=data, carState=cs, carControl=cc)
  sm.valid = dict.fromkeys(sm, True)
  sm.recv_time = dict.fromkeys(sm, 1.0)
  now = SimpleNamespace(t=1.0)
  monkeypatch.setattr(blendful, "ui_state", SimpleNamespace(sm=sm))
  monkeypatch.setattr(blendful.time, "monotonic", lambda: now.t)
  monkeypatch.setattr(blendful.gui_app, "font", lambda _: None)
  readout = blendful.BlendfulRenderer(inline_readout=False)
  readout._center_points = np.ones((2, 2))
  readout._trust = 0.8
  drawn = []
  monkeypatch.setattr(readout, "_draw_readout", lambda r, *, show_units: drawn.append(
    (r.x, r.y, r.width, r.height, show_units, readout._pull_display.x)))

  def draw():
    count = len(drawn)
    readout.draw_preference_readout(rl.Rectangle(330, 30, 1800, 1020), 344)
    return len(drawn) > count

  assert not draw()
  data.blendfulPreference = -2
  assert draw()
  assert drawn[-1] == (1100, 344, 260, 90, True, 0)
  data.blendfulPreferenceReady = False
  assert not draw()
  data.blendfulPreferenceReady = True
  data.blendfulCurvature = -0.001
  assert draw() and drawn[-1][-1] < 0.0
  data.blendfulPreference, data.blendfulCurvature = 2, 0.001
  sm.recv_time['modelDataV2SP'] = now.t = 1.1
  assert draw() and drawn[-1][-1] > 0.0
  now.t = 1.4
  assert not draw()
  sm.recv_time = dict.fromkeys(sm, now.t)
  cc.latActive = False
  assert not draw()
  cc.latActive = True
  cs.canValid = False
  assert not draw()
  cs.canValid = True
  assert draw()
  data.blendfulPreference = 0
  assert not draw()


def test_compact_blendful_readout_keeps_existing_placement_without_units(monkeypatch):
  monkeypatch.setattr(blendful.UIStateSP, "lateral_active", lambda _: True)
  monkeypatch.setattr(blendful.gui_app, "font", lambda _: None)
  monkeypatch.setattr(blendful, "draw_polygon", lambda *args: None)
  readout = blendful.BlendfulRenderer(rect_relative=True)
  readout._center_points = np.ones((2, 2))
  readout._trust = 0.8
  drawn = []
  monkeypatch.setattr(readout, "_draw_readout", lambda r, *, show_units=False: drawn.append((r.x, r.y, r.width, r.height, show_units)))
  readout.draw(rl.Rectangle(0, 0, 476, 240))
  assert drawn == [(143, 10, 190, 76, False)]


def test_compact_wheel_target_tracks_the_visible_normal_wheel(monkeypatch):
  class Filter:
    x = 0.0

    def update(self, value):
      self.x = value
      return value

  state = SimpleNamespace(started=True, received_since_started=lambda _: True, status=compact_hud.UIStatus.LAT_ONLY, sm={"carState": SimpleNamespace(steeringAngleDeg=15)})
  monkeypatch.setattr(compact_hud, "ui_state", state)
  monkeypatch.setattr(compact_hud.gui_app, "sunnypilot_ui", lambda: True)
  for method in ("draw_texture_pro", "draw_texture_ex"):
    monkeypatch.setattr(compact_hud.rl, method, lambda *args: None)
  hud = object.__new__(compact_hud.HudRenderer)
  hud._txt_wheel = hud._txt_wheel_critical = SimpleNamespace(width=50, height=50)
  hud._txt_exclamation_point = SimpleNamespace(width=9, height=44)
  hud._turn_intent = SimpleNamespace(render=lambda _: None)
  hud._wheel_angle_filter, hud._wheel_critical_filter = Filter(), Filter()
  hud._status = SimpleNamespace(weight=lambda status: float(status == state.status), color=lambda _: rl.WHITE)
  hud._txt_wheel_highlight = hud._txt_wheel
  hud._show_wheel_critical = False
  bsm = SimpleNamespace(detected=False)
  hud._has_blind_spot_detected = lambda: bsm.detected
  rect = rl.Rectangle(5, 7, 476, 240)
  hud._draw_steering_wheel(rect)
  touch_rect = hud.wheel_touch_rect()
  assert (touch_rect.x, touch_rect.y, touch_rect.width, touch_rect.height) == (218, 187, 50, 50)
  bsm.detected = True
  assert hud.wheel_touch_rect() is None
  hud._draw_steering_wheel(rect)
  bsm.detected = False
  assert hud.wheel_touch_rect() is None
  hud.set_wheel_critical_icon(True)
  hud._draw_steering_wheel(rect)
  assert hud.wheel_touch_rect() is None
  hud.set_wheel_critical_icon(False)
  state.status = compact_hud.UIStatus.DISENGAGED
  hud._draw_steering_wheel(rect)
  assert hud.wheel_touch_rect() is None


def test_compact_low_speed_notice_only_opens_wheel_panel_when_text_fits(monkeypatch):
  low_speed = Alert(size=log.SelfdriveState.AlertSize.small, alert_type=model_info.BELOW_STEER_SPEED_WARNING)
  other = Alert(size=log.SelfdriveState.AlertSize.small, alert_type="canError/immediateDisable")
  events = []
  monkeypatch.setattr(compact_view.gui_app, "_mouse_events", events)
  state = SimpleNamespace(navigation_enabled=False, nav_destination_set=False, alert=None, text_bottom=None, edit_allowed=True)
  monkeypatch.setattr(compact_view, "ui_state", state)
  monkeypatch.setattr(overlay, "onroad_lane_preference_edit_allowed", lambda: state.edit_allowed)
  monkeypatch.setattr(overlay, "current_lane_preference", lambda: -2)
  panel = overlay.OnroadLanePreference(compact=True)
  view = SimpleNamespace(enabled=True, rect=rl.Rectangle(0, 0, 536, 240), _lane_preference=panel,
                         _alert_renderer=SimpleNamespace(will_render=lambda: (state.alert, False),
                                                         rendered_text_bottom=lambda _: state.text_bottom),
                         _hud_renderer=SimpleNamespace(wheel_touch_rect=lambda: rl.Rectangle(21, 176, 50, 50)),
                         is_swiping_left=lambda: False)
  view._lane_preference_center = lambda alert: compact_view.AugmentedRoadView._lane_preference_center(view, alert)

  def tap(point=MousePos(45, 200)):
    events[:] = [MouseEvent(point, 0, True, False, True, 0), MouseEvent(point, 0, False, True, False, 0)]
    compact_view.AugmentedRoadView.update_lane_preference(view, True)

  tap()
  assert not events and panel._panel().y == 88
  state.alert = low_speed
  for bottom in (None, 170):
    state.text_bottom = bottom
    tap()
    assert not events and panel._panel() is None
  tap(MousePos(400, 120))
  assert len(events) == 2 and panel._panel() is None

  state.text_bottom = 156
  state.edit_allowed = False
  tap()
  assert not events and panel._panel() is None

  # The warning is initially unlaid out. Space becoming available before release
  # must not turn the swallowed tap into a request to open the panel.
  state.edit_allowed = True
  state.text_bottom = None
  point = MousePos(45, 200)
  events[:] = [MouseEvent(point, 0, True, False, True, 0)]
  compact_view.AugmentedRoadView.update_lane_preference(view, True)
  assert not events and not panel.is_open
  state.text_bottom = 156
  events[:] = [MouseEvent(point, 0, False, True, False, 0)]
  compact_view.AugmentedRoadView.update_lane_preference(view, True)
  assert not events and not panel.is_open

  tap()
  assert not events and panel._panel().y == 168
  state.navigation_enabled = state.nav_destination_set = True
  tap()
  assert not events and not panel.is_open
  state.navigation_enabled = state.nav_destination_set = False
  state.alert = other
  tap()
  assert len(events) == 2 and panel._panel() is None


@pytest.mark.parametrize('metric, expected', [(True, '10 cm'), (False, '4.0 in')])
def test_blendful_display_units_do_not_change_correction(metric, expected, monkeypatch):
  from unittest.mock import Mock

  monkeypatch.setattr(blendful, 'ui_state', SimpleNamespace(is_metric=metric))
  monkeypatch.setattr(blendful.gui_app, 'font', lambda _: None)
  monkeypatch.setattr(blendful, 'measure_text_cached', lambda *args: rl.Vector2(100, 44))
  for name in ('draw_rectangle_rounded', 'draw_rectangle', 'draw_triangle_fan'):
    monkeypatch.setattr(rl, name, Mock())
  drawn = Mock()
  monkeypatch.setattr(rl, 'draw_text_ex', drawn)
  renderer = blendful.BlendfulRenderer()
  renderer._pull_display.x = -.1016
  renderer._trust_display.x = .8
  renderer._draw_readout(rl.Rectangle(0, 0, 260, 90), show_units=True)
  assert drawn.call_args.args[1] == expected
  assert renderer._pull_display.x == -.1016 and renderer._trust_display.x == .8


@pytest.mark.parametrize('runner_tinygrad', [True, False])
@pytest.mark.parametrize('supported', [True, False])
def test_preference_uses_verified_capability_not_runner_name(runner_tinygrad, supported, monkeypatch):
  params = SimpleNamespace(get_bool=lambda key: True)
  state = SimpleNamespace(active_runner_tinygrad=runner_tinygrad, blendful_supported=supported, params=params)
  monkeypatch.setattr(model_info,'ui_state',state)
  assert model_info.blendful_available() == supported
  assert model_info.lane_preference_available() == supported
  params.get_bool = lambda key: False
  assert not model_info.lane_preference_available()
