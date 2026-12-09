import math
from types import SimpleNamespace
from unittest.mock import Mock

import pyray as rl

from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
from openpilot.selfdrive.ui.onroad.defender_radar import MAX_RECEIVE_GAP_NS, RadarMarkerScans, Target, model_target, select_radar_target
from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.radar_interface import SCAN_TIMEOUT_NS


START = 2_000_000_000
PERIOD = 50_000_000


def test_model_relative_speed_and_projection_sign():
  lead = SimpleNamespace(prob=.9, x=[31.52], y=[.5], v=[15.])
  model = SimpleNamespace(leadsV3=[lead], velocity=SimpleNamespace(x=[18.]))
  assert model_target(model, START) == Target(START, 30., -.5, -3.)
  lead.prob = math.nan
  assert model_target(model, START) is None


def test_radar_candidate_on_curved_path_and_match_ambiguity():
  vision = Target(START, 30., 1.5, -2.)
  same = Target(START, 29.8, 1.5, -2.1)
  adjoining = Target(START, 22., -2., -2.)
  duplicate = Target(START, 31., 1.6, -2.2)
  path_x = [0., 30., 50.]
  path_y = [0., -1.5, -2.]
  assert select_radar_target((adjoining, same), vision, path_x, path_y, START) == (same, True)
  assert select_radar_target((adjoining, same, duplicate), vision, path_x, path_y, START) == (None, False)
  assert select_radar_target((adjoining, same), None, path_x, path_y, START) == (same, False)
  assert select_radar_target((same,), vision, path_x, path_y, START + SCAN_TIMEOUT_NS + 1) == (None, False)


def test_vision_cannot_choose_the_radar_target():
  nearer = Target(START, 24., 1.5, 5.)
  camera_like = Target(START, 34., 1.5, -2.)
  vision = Target(START, 34., 1.5, -2.)
  path_x = [0., 60.]
  path_y = [-1.5, -1.5]
  assert select_radar_target((camera_like, nearer), vision, path_x, path_y, START) == (nearer, False)
  # The second target is outside the ego corridor but in the same line of sight.
  occluding = Target(START, 12., -.2, 0.)
  assert select_radar_target((camera_like, occluding), vision, path_x, path_y, START) == (camera_like, False)
  assert select_radar_target((camera_like,), vision, path_x, path_y, START) == (camera_like, True)
  assert select_radar_target((nearer._replace(stable=False), camera_like), vision, path_x, path_y, START) == (None, False)
  assert select_radar_target((camera_like, occluding._replace(stable=False)), vision, path_x, path_y, START) == (camera_like, False)


def test_radar_candidates_require_consecutive_can1_scans():
  scans = RadarMarkerScans()

  def stable_targets():
    return tuple(target for target in scans.targets if target.stable)

  m0, _, m2, _, m4, _ = scans.decoder.layout.slots[4]

  def frames(counter, distance=30, source=1, reinitialized=False, index=5):
    payloads = {m0: (0x1fdfc50 << 36) if reinitialized else 0,
                m2: (distance * 10) << 28 | 2008 << 39 | 1032 << 51,
                m4: index << 20 | 7 << 16}
    return [CanData(address, (counter | payloads.get(address, 0)).to_bytes(frame.size, 'little'), source)
            for address, frame in sorted(scans.decoder.layout.messages.items())]

  scans.update(START, frames(14))
  scans.update(START + PERIOD, frames(15))
  assert stable_targets() == ()
  scans.update(START + 2 * PERIOD, frames(0, distance=45))
  assert stable_targets() == (Target(START + PERIOD, 30., 1., -2., slot=4, valid_until_ns=scans.deadline_ns),)
  scans.update(START + 3 * PERIOD, frames(1, source=0))
  scans.update(START + 4 * PERIOD, frames(1))
  assert stable_targets() == ()  # The slot jumped from 30 to 45 meters.
  scans.update(START + 5 * PERIOD, frames(2))
  assert stable_targets() == ()  # 45 to 30 meters also starts a new observation.
  scans.update(START + 6 * PERIOD, frames(3))
  assert stable_targets() == (Target(START + 5 * PERIOD, 30., 1., -2., slot=4, valid_until_ns=scans.deadline_ns),)
  scans.update(START + 6 * PERIOD + MAX_RECEIVE_GAP_NS + 1, frames(4))
  assert stable_targets() == ()
  stamp = START + 6 * PERIOD + MAX_RECEIVE_GAP_NS + 1
  scans.update(stamp + PERIOD, frames(5))
  scans.update(stamp + 2 * PERIOD, frames(6, reinitialized=True))
  assert stable_targets()
  scans.update(stamp + 3 * PERIOD, frames(7))
  assert stable_targets() == ()  # The reinitialized slot kept its previous position.
  scans.update(stamp + 4 * PERIOD, frames(8))
  assert stable_targets() == ()  # One new ordinary observation is insufficient.
  scans.update(stamp + 5 * PERIOD, frames(9, index=0))
  assert stable_targets()
  scans.update(stamp + 6 * PERIOD, frames(10))
  assert stable_targets() == ()  # A distance without a matching occupied slot index is ignored.


def test_filled_marker_uses_projected_tip_and_split_colors(monkeypatch):
  draw_triangle = Mock()
  monkeypatch.setattr(rl, "draw_triangle", draw_triangle)

  markers.DefenderLeadMarkers._draw_marker((100., 90.), markers.COMMA_COLOR, markers.RADAR_COLOR)

  outline, left, right = [call.args for call in draw_triangle.call_args_list]
  assert outline[1].x == 100. and outline[1].y == 90.
  assert outline[3] == rl.BLACK
  assert left[3] == markers.COMMA_COLOR
  assert right[3] == markers.RADAR_COLOR
  assert left[2].x == right[0].x == 100.


def test_close_unpaired_leads_keep_both_projected_tips(monkeypatch):
  widget = markers.DefenderLeadMarkers()
  draw_marker = Mock()
  monkeypatch.setattr(widget, "_draw_marker", draw_marker)

  rect = rl.Rectangle(0., 0., 300., 240.)
  points = ((100., 90.), (104., 93.))
  occupied = widget._draw_leads(rect, *points, paired=False)
  model, radar = draw_marker.call_args_list

  assert len(occupied) == 2
  assert model.args == (points[0], markers.COMMA_COLOR, markers.COMMA_COLOR)
  assert radar.args == (points[1], markers.RADAR_COLOR, markers.RADAR_COLOR)
  assert model.kwargs["top_offset"] < 0. < radar.kwargs["top_offset"]
  assert all(rect.x <= bounds.x <= bounds.x + bounds.width <= rect.x + rect.width for bounds in occupied)


def test_surrounding_marker_remains_when_numeric_label_does_not_fit(monkeypatch):
  widget = markers.DefenderLeadMarkers()
  widget._surrounding = (Target(START, 35., 3., -2., slot=7),)
  draw_marker, draw_text = Mock(), Mock()
  monkeypatch.setattr(widget, "_draw_marker", draw_marker)
  monkeypatch.setattr(rl, "draw_text_ex", draw_text)
  monkeypatch.setattr(markers.gui_app, "font", Mock())
  monkeypatch.setattr(markers, "font_fallback", lambda font: font)
  monkeypatch.setattr(markers, "measure_text_cached", lambda *args: rl.Vector2(500., 24.))
  renderer = SimpleNamespace(project_defender_lead=lambda *args: (200., 200.))

  widget._draw_surrounding(START, rl.Rectangle(0., 0., 420., 350.), renderer, [], None)

  draw_marker.assert_called_once_with((200., 200.), markers.SURROUNDING_COLOR, markers.SURROUNDING_COLOR, markers.SURROUNDING_MARKER_SIZE)
  draw_text.assert_not_called()


def test_readout_prioritizes_large_numeric_values(monkeypatch):
  widget = markers.DefenderLeadMarkers()
  draw_text = Mock()
  monkeypatch.setattr(rl, "draw_rectangle_rounded", Mock())
  monkeypatch.setattr(rl, "draw_text_ex", draw_text)
  monkeypatch.setattr(markers.gui_app, "font", Mock())
  monkeypatch.setattr(markers, "font_fallback", lambda font: font)
  monkeypatch.setattr(markers, "tr", lambda text: text)
  monkeypatch.setattr(markers, "measure_text_cached", lambda font, text, size: rl.Vector2(.42 * len(text) * size, size))

  bounds = widget._readout_bounds(rl.Rectangle(0., 0., 2100., 1040.))
  widget._draw_readout(bounds, Target(START, 100., 0., -8.4), Target(START, 19., 0., 1.2))

  model_name, model_value, radar_name, radar_value = [call.args for call in draw_text.call_args_list]
  assert model_value[1] == "100 m  -8.4 m/s"
  assert radar_value[1] == "19 m  +1.2 m/s"
  assert model_value[3] == radar_value[3] == markers.READOUT_VALUE_SIZE
  assert model_name[3] < model_value[3] and radar_name[3] < radar_value[3]
