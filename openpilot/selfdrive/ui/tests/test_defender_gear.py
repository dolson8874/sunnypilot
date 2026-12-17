from types import SimpleNamespace
from unittest.mock import Mock

import raylib_nb as rl
import pytest

from openpilot.cereal import log, messaging
from openpilot.selfdrive.ui.onroad import defender_gear as gear
from openpilot.selfdrive.ui.onroad import augmented_road_view as road
from opendbc.car.landrover.gear_candidate import DISPLAY_TIMEOUT_NS, GearObservation
from opendbc.car.landrover.values import CAR


START = 1_000_000_000


@pytest.mark.parametrize('selector,compact', [('D', 'D'), ('S Auto', 'SA'), ('P', 'P'), ('R', 'R'), ('N', 'N')]
                              + [(f'S{i}', f'S{i}') for i in range(1, 9)])
def test_one_line_readout_preserves_selector_and_candidate(selector, compact):
  observation = GearObservation(4, START, selector, START + 100)
  assert gear.readout_text(observation, START + 100) == f'{compact} / 4'
  assert gear.readout_text(observation, START + DISPLAY_TIMEOUT_NS) == f'{compact} / --'
  assert gear.readout_text(GearObservation(), START) == '-- / --'
  assert gear.readout_text(observation, START - 1) == '-- / --'
  # Values outside 1..8 are evidence, not an invitation to invent an engaged gear.
  assert gear.readout_text(GearObservation(12, START, selector, START), START) == f'{compact} / 12'


def test_can_reader_uses_actual_can_fields_and_drops_invalid_events(monkeypatch):
  widget = gear.DefenderGearReadout()
  valid = messaging.new_message('can', 3)
  valid.valid = True
  valid.logMonoTime = START
  valid.can[0] = {'address': 0x18d, 'dat': (4 << 52).to_bytes(8, 'little'), 'src': 0}
  valid.can[1] = {'address': 0x18d, 'dat': bytes(8), 'src': 1}
  valid.can[2] = {'address': 0x18d, 'dat': bytes(8), 'src': 6}
  invalid = messaging.new_message('can', 1)
  invalid.valid = False
  invalid.logMonoTime = START + 10
  invalid.can[0] = {'address': 0x18d, 'dat': bytes(8), 'src': 0}
  pending = iter((valid.as_reader(), invalid.as_reader()))
  def receive(_):
    msg = next(pending, None)
    if msg is None:
      widget._stop.set()
    return msg
  monkeypatch.setattr(gear, 'drop_realtime', Mock())
  socket = Mock()
  monkeypatch.setattr(gear.messaging, 'sub_sock', socket)
  monkeypatch.setattr(gear.messaging, 'recv_one', receive)
  widget._run()
  socket.assert_called_once_with('can', timeout=50)
  assert widget._observation.candidate_raw == 4
  assert widget._observation.candidate_ns == START
  widget.stop()
  assert widget._observation == GearObservation()


def test_receiver_failure_is_optional_and_not_restarted_every_draw(monkeypatch):
  widget = gear.DefenderGearReadout()
  monkeypatch.setattr(gear, 'drop_realtime', Mock())
  monkeypatch.setattr(gear.messaging, 'sub_sock', Mock(side_effect=OSError('test read failure')))
  error = Mock()
  monkeypatch.setattr(gear.cloudlog, 'exception', error)
  widget._run()
  assert widget._failed
  thread = Mock()
  monkeypatch.setattr(gear.threading, 'Thread', thread)
  widget._start()
  widget._start()
  thread.assert_not_called()
  error.assert_called_once()
  widget.stop()
  widget._start()
  thread.assert_called_once()


@pytest.mark.parametrize('right_debug', (False, True))
def test_panel_uses_large_text_and_stays_inside_c3_bounds(monkeypatch, right_debug):
  widget = gear.DefenderGearReadout()
  widget._observation = GearObservation(4, START, 'S5', START)
  monkeypatch.setattr(widget, '_start', Mock())
  monkeypatch.setattr(gear.time, 'monotonic_ns', lambda: START)
  monkeypatch.setattr(gear.gui_app, 'font', Mock())
  monkeypatch.setattr(gear, 'font_fallback', lambda font: font)
  monkeypatch.setattr(gear, 'measure_text_cached', lambda font, text, size: rl.Vector2(len(text) * size / 2, size))
  panel, text = Mock(), Mock()
  monkeypatch.setattr(rl, 'draw_rectangle_rounded', panel)
  monkeypatch.setattr(rl, 'draw_text_ex', text)
  rect = rl.Rectangle(30, 30, 2100, 1020)
  widget.draw(rect, right_debug=right_debug)
  bounds = panel.call_args.args[0]
  assert bounds.x < rect.x + rect.width / 2
  status = gear.indicator_rect(rect, right_debug=right_debug)
  assert bounds.y + bounds.height + 12 <= status.y
  assert bounds.x + bounds.width <= rect.x + rect.width - (224 if right_debug else 0)
  assert bounds.y + bounds.height < rect.y + rect.height
  assert [c.args[1] for c in text.call_args_list] == ['S5 / 4']
  assert all(c.args[3] == gear.FONT_SIZE for c in text.call_args_list)


@pytest.mark.parametrize('condition', ('enabled', 'disabled', 'other_car', 'old_trip', 'invalid_cp', 'mid_alert', 'full_alert', 'lane_editor'))
def test_gear_overlay_is_defender_only_and_yields_to_alerts(condition, monkeypatch):
  class SM(dict):
    valid = {'carParams': condition != 'invalid_cp'}
    recv_frame = {'carParams': 9 if condition == 'old_trip' else 10}
  sm = SM(carParams=SimpleNamespace(carFingerprint=CAR.RANGEROVER_VOGUE_2017 if condition == 'other_car' else CAR.LANDROVER_DEFENDER_2023),
          selfdriveState=SimpleNamespace(alertSize={'mid_alert': log.SelfdriveState.AlertSize.mid,
                                                    'full_alert': log.SelfdriveState.AlertSize.full}.get(condition, log.SelfdriveState.AlertSize.none)))
  state = SimpleNamespace(sm=sm, started_frame=10, defender_gear_candidate=condition != 'disabled', developer_ui=None)
  monkeypatch.setattr(road, 'ui_state', state)
  widget = Mock()
  view = SimpleNamespace(_gear_readout=widget, _content_rect=rl.Rectangle(0, 0, 2100, 1020),
                         _lane_preference=SimpleNamespace(is_open=condition == 'lane_editor'))
  road.AugmentedRoadView._render_defender_gear(view)
  assert widget.draw.called == (condition == 'enabled')
  assert widget.stop.called == (condition in ('disabled', 'other_car', 'old_trip', 'invalid_cp'))


def test_hiding_onroad_view_stops_optional_receivers(monkeypatch):
  monkeypatch.setattr(road.gui_app, 'sunnypilot_ui', lambda: False)
  view = SimpleNamespace(_lead_markers=Mock(), _gear_readout=Mock())
  road.AugmentedRoadView.hide_event(view)
  view._gear_readout.stop.assert_called_once()
  view._lead_markers.stop.assert_called_once()


@pytest.mark.parametrize('width', (1530., 1800., 2100.))
@pytest.mark.parametrize('bottom_debug', (False, True))
@pytest.mark.parametrize('alert_height', (0., 271.))
def test_readout_reserves_icon_status_debug_alert_and_radar_areas(width, bottom_debug, alert_height):
  rect = rl.Rectangle(30, 30, width, 1020)
  radar = road.DefenderLeadMarkers._readout_bounds(rect)
  bounds = gear.readout_rect(rect, 280., bottom_debug=bottom_debug, alert_height=alert_height, avoid=radar)
  assert bounds is not None
  status = gear.indicator_rect(rect, bottom_debug=bottom_debug, alert_height=alert_height)
  assert not rl.check_collision_recs(bounds, status)
  assert bounds.y+ bounds.height < status.y
  assert bounds.y >= rect.y+24
  assert radar is None or not rl.check_collision_recs(bounds, radar)
  assert bounds.y+bounds.height < rect.y+rect.height-alert_height


def test_too_small_layout_is_hidden_instead_of_clipping():
  assert gear.readout_rect(rl.Rectangle(0,0,180,150),300) is None
