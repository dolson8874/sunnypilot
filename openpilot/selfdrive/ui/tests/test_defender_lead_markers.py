import math
from types import SimpleNamespace
from unittest.mock import Mock

import raylib_nb as rl
import pytest

from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
from openpilot.selfdrive.ui.onroad.defender_radar import (
  DISPLAY_TRANSITION_HISTORY, MAX_RECEIVE_GAP_NS, MarkerDiagnostics, RadarMarkerScans, Target, select_radar_target,
)
from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.tests.radar_test_messages import seal_frames
from opendbc.car.landrover.radar_interface import SCAN_TIMEOUT_NS


START = 2_000_000_000
PERIOD = 50_000_000


def test_processed_relative_speed_and_projection_sign():
  from openpilot.selfdrive.ui.landrover.lead_distance import read_lead_one
  class SM(dict):
    valid = {'radarState': True}
    logMonoTime = {'radarState': START}
  lead = SimpleNamespace(present=True, dRel=30., yRel=-.5, vRel=-3.)
  sm = SM(radarState=SimpleNamespace(leadOne=lead))
  assert read_lead_one(sm, START).target == Target(START, 30., -.5, -3., valid_until_ns=START+SCAN_TIMEOUT_NS)
  lead.yRel = math.nan
  assert read_lead_one(sm, START).target is None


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
    packets = [CanData(address, ((counter & 15) | payloads.get(address, 0)).to_bytes(frame.size, 'little'), source)
               for address, frame in sorted(scans.decoder.layout.messages.items())]
    return [CanData(*packet) for packet in seal_frames(packets, counter)]

  scans.update(START, frames(254))
  scans.update(START + PERIOD, frames(255))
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
  monkeypatch.setattr(rl, "draw_triangle_fan", draw_triangle)

  markers.DefenderLeadMarkers._draw_marker((100., 90.), markers.COMMA_COLOR, markers.RADAR_COLOR)

  outline, left, right = [(*call.args[0], call.args[2]) for call in draw_triangle.call_args_list]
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


def test_general_marker_remains_when_only_its_label_does_not_fit(monkeypatch):
  widget = markers.DefenderLeadMarkers()
  widget._surrounding = (Target(START, 35., 3., -2., slot=7),)
  draw_marker, draw_text = Mock(), Mock()
  monkeypatch.setattr(widget, "_draw_marker", draw_marker)
  monkeypatch.setattr(rl, "draw_text_ex", draw_text)
  monkeypatch.setattr(markers.gui_app, "font", Mock())
  monkeypatch.setattr(markers, "font_fallback", lambda font: font)
  monkeypatch.setattr(markers, "measure_text_cached", lambda *args: rl.Vector2(500., 24.))
  renderer = SimpleNamespace(project_defender_lead=lambda *args, **kwargs: (200., 200.))

  widget._draw_surrounding(START, rl.Rectangle(0., 0., 420., 350.), renderer, [], None)

  draw_marker.assert_called_once()  # Ordinary marker is independent of its label.
  draw_text.assert_not_called()


def test_readout_prioritizes_large_numeric_values(monkeypatch):
  widget = markers.DefenderLeadMarkers()
  draw_text = Mock()
  monkeypatch.setattr(rl, "draw_rectangle_rounded", Mock())
  monkeypatch.setattr(rl, "draw_text_ex", draw_text)
  monkeypatch.setattr(markers.gui_app, "font", Mock())
  monkeypatch.setattr(markers, "font_fallback", lambda font: font)
  monkeypatch.setattr(markers, "measure_text_cached", lambda font, text, size: rl.Vector2(.42 * len(text) * size, size))

  bounds = widget._readout_bounds(rl.Rectangle(0., 0., 2100., 1040.))
  widget._draw_readout(bounds, Target(START, 100., 0., -8.4), Target(START, 19., 0., 1.2))

  model_distance, model_speed, radar_distance, radar_speed = [call.args for call in draw_text.call_args_list]
  assert [c[1] for c in (model_distance,radar_distance,model_speed,radar_speed)] == ['100.0','14.2','-8.4','+1.2']
  assert all(c[3] == markers.READOUT_VALUE_SIZE for c in (model_distance,radar_distance,model_speed,radar_speed))
  assert model_distance[5] == model_speed[5] == markers.COMMA_COLOR
  assert radar_distance[5] == radar_speed[5] == markers.RADAR_COLOR
  assert markers.READOUT_VALUE_SIZE == 56.
  edge = model_distance[2].x+.42*len(model_distance[1])*model_distance[3]
  assert edge == pytest.approx(radar_distance[2].x+.42*len(radar_distance[1])*radar_distance[3],abs=1e-4)
  assert model_speed[2].x == pytest.approx(edge+12.,abs=1e-4)
  assert model_speed[2].x == radar_speed[2].x > model_distance[2].x
  assert radar_distance[2].y > model_distance[2].y


def test_selection_audit_never_uses_model_or_a_new_200ms_gate_to_promote_farther_target():
  now = START + 250_000_000
  near = Target(START, 12., 1., -1., slot=14, valid_until_ns=now + 100_000_000)
  farther = Target(START + 25_000_000, 22., 1., -1., slot=32, valid_until_ns=now + 100_000_000)
  vision = Target(now, 22., 1., -1.)
  audit = {}
  assert select_radar_target((near, farther), vision, [0., 100.], [-1., -1.], now, audit=audit) == (near, False)
  assert audit['ranked_slots'] == [14, 32] and audit['selected_slot'] == 14
  assert audit['candidates'][0]['m2_age_ms'] == 250.
  assert audit['pairing_reason'] == 'MULTIPLE_CANDIDATES'
  audit = {}
  assert select_radar_target((near._replace(stable=False), farther), vision, [0., 100.], [-1., -1.], now, audit=audit) == (None, False)
  assert audit['selection_reason'] == 'NEAREST_UNSTABLE'


def test_audit_preserves_independent_m2_m3_age_and_separates_numeric_match_from_pairing():
  from opendbc.car.landrover.radar_interface import SlotReceipt
  near = Target(START, 20., 1., -1., slot=4)
  other = near._replace(distance=30., slot=8)
  vision = Target(START, 20., 1., -1.)
  audit = {}
  receipts = {4: SlotReceipt(START, START + 10_000_000, START + 20_000_000, START + 50_000_000)}
  assert select_radar_target((near, other), vision, [0., 100.], [-1., -1.], START + 50_000_000,
                             audit=audit, receipts=receipts) == (near, False)
  row = audit['candidates'][0]
  assert row['m2_age_ms'] == 50. and row['m3_age_ms'] == 40.
  assert row['model_numeric']['range_residual_m'] == 0.
  assert not audit['paired'] and audit['pairing_reason'] == 'MULTIPLE_CANDIDATES'


def test_diagnostic_logging_is_bounded_and_off_the_drawing_path(monkeypatch):
  from opendbc.car.landrover.radar_interface import ScanResult
  widget = markers.DefenderLeadMarkers()
  now = START
  event = Mock()
  monkeypatch.setattr(markers.cloudlog, 'event', event)
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: now)
  rows = [{'slot': i, 'reason': 'ELIGIBLE', 'stable': True, 'rank': i, 'distance_m': 10. + i,
           'selected': i == 0} for i in range(40)]
  widget._pending_audit = {
    'decision': {'decision_ns': START, 'selected_slot': 0, 'selection_reason': 'NEAREST_STABLE',
                 'pairing_reason': 'MULTIPLE_CANDIDATES'},
    'sample': {'audit_ns': START, 'selected_slot': 0, 'candidates': rows},
  }
  result = ScanResult('complete', None, 0, START, START, START, START, 'next_header')
  decoder = SimpleNamespace(snapshot=lambda: ((), {}, (('occupied', None),) * 40, result, result, (('complete', 1),)))
  for offset in range(0, 1_000_000_000, 10_000_000):
    now = START + offset
    widget._publish_receiver_state(decoder)
  assert event.call_count == 1
  values = event.call_args.kwargs
  assert values['diagnostic_version'] == 2
  assert len(values['sampled_audit']['candidates']) == 8
  assert values['sampled_audit']['candidate_rows_total'] == 40
  assert values['sample_matches_current_decision']
  assert values['last_scan_result'] == result._asdict()
  assert 'last_closed_scan' not in values


def test_diagnostic_history_is_bounded_and_reports_omitted_transitions(monkeypatch):
  widget = markers.DefenderLeadMarkers()
  diagnostics = widget._diagnostics
  diagnostics.record_sample({'audit_ns': START, 'selected_slot': 4, 'candidates': []})
  diagnostics.record_selection({'decision_ns': START + 1, 'selected_slot': 4,
                                 'selection_reason': 'NEAREST_STABLE'}, ())
  for i in range(40):
    diagnostics.record_display('RADAR_VISIBLE' if i % 2 == 0 else 'MODEL_STALE', 4 if i % 2 == 0 else None, START + i)
  old_snapshot = diagnostics.snapshot()
  assert len(old_snapshot['display_transitions']) == DISPLAY_TRANSITION_HISTORY
  assert old_snapshot['trace']['history_evictions_total'] == 40 - DISPLAY_TRANSITION_HISTORY
  diagnostics.record_display('RADAR_VISIBLE', 4, START + 40)
  assert old_snapshot['trace']['transition_sequence'] == 40
  assert old_snapshot['display_transitions'][-1]['seq'] == 40
  widget._pending_audit = diagnostics.snapshot()
  event = Mock()
  monkeypatch.setattr(markers.cloudlog, 'event', event)
  now = START + 100_000_000
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: now)
  decoder = SimpleNamespace(snapshot=lambda: ((), {}, (), None, None, ()))
  widget._publish_receiver_state(decoder)
  values = event.call_args.kwargs
  assert len(values['display_transitions']) == DISPLAY_TRANSITION_HISTORY
  assert values['transition_history_gap'] == 41 - DISPLAY_TRANSITION_HISTORY
  assert values['transition_history_gap_total'] == 41 - DISPLAY_TRANSITION_HISTORY
  assert values['decision']['decision_ns'] == START + 1
  assert values['sampled_audit']['audit_ns'] == START
  assert not values['sample_matches_current_decision'] and values['sample_age_ms'] == 100.
  now += 10_000_000_000
  widget._publish_receiver_state(decoder)
  assert event.call_args.kwargs['display_transitions'] == ()
  assert event.call_args.kwargs['transition_history_gap'] == 0
  assert event.call_args.kwargs['transition_history_gap_total'] == 41 - DISPLAY_TRANSITION_HISTORY


def test_audit_sampling_clock_and_selector_decision_are_independent():
  diagnostics = MarkerDiagnostics()
  assert diagnostics.audit_due(START)
  diagnostics.record_sample({'audit_ns': START})
  assert not diagnostics.audit_due(START + 99_999_999)
  assert diagnostics.audit_due(START + 100_000_000)
  assert diagnostics.audit_due(START - 1)
  target = Target(START, 20., 1., -1., slot=4)
  for audit in (None, {}):
    decision = {}
    assert select_radar_target((target,), None, [0., 100.], [-1., -1.], START,
                               audit=audit, decision=decision) == (target, False)
    assert decision == {'selected_slot': 4, 'selection_reason': 'NEAREST_STABLE', 'pairing_reason': 'NO_MODEL_LEAD', 'paired': False}


def test_metric_and_imperial_target_formats_preserve_internal_si_values():
  target = Target(START, 30.48, .5, -4.4704)
  assert markers.DefenderLeadMarkers._format_target(target) == '30  -4.5'
  assert markers.DefenderLeadMarkers._format_target(target, metric=False) == '100  -10.0'
  assert markers.DefenderLeadMarkers._format_target(None, metric=False) == '-'
  assert target.distance == 30.48 and target.speed == -4.4704
  assert markers.DefenderLeadMarkers._format_target(target._replace(speed=0), metric=False) == '100  +0.0'


def test_imperial_readout_shows_numbers_only_and_surrounding_keeps_slot(monkeypatch):
  widget = markers.DefenderLeadMarkers()
  target = Target(START, 30.48, 3., -4.4704, slot=7)
  draw_text = Mock()
  monkeypatch.setattr(rl, 'draw_rectangle_rounded', Mock())
  monkeypatch.setattr(rl, 'draw_text_ex', draw_text)
  monkeypatch.setattr(markers.gui_app, 'font', Mock())
  monkeypatch.setattr(markers, 'font_fallback', lambda font: font)
  monkeypatch.setattr(markers, 'measure_text_cached', lambda font, text, size: rl.Vector2(.3 * len(text) * size, size))
  monkeypatch.setattr(widget, '_draw_marker', Mock())
  bounds = widget._readout_bounds(rl.Rectangle(0., 0., 2100., 1040.))
  widget._draw_readout(bounds, target, target, metric=False)
  assert [call.args[1] for call in draw_text.call_args_list] == ['100.0', '-10.0', '84.2', '-10.0']
  draw_text.reset_mock()
  widget._surrounding = (target,)
  renderer = SimpleNamespace(project_defender_lead=lambda *args, **kwargs: (200., 200.))
  widget._draw_surrounding(START, rl.Rectangle(0., 0., 1200., 700.), renderer, [], None)
  assert [call.args[1] for call in draw_text.call_args_list] == ['07']
  assert draw_text.call_args.args[3] == markers.SURROUNDING_SLOT_SIZE
  widget._draw_marker.assert_called_once()  # Independent ordinary marker.


def test_lead_marker_slot_and_surrounding_slot_only_display(monkeypatch):
  from openpilot.selfdrive.ui.landrover.radar_motion import Motion
  widget = markers.DefenderLeadMarkers()
  widget._motion = Motion(time_ns=START, car_ns=START, speed=20., curvature_error=.0001, reason=None)
  widget._targets = (Target(START, 30., 0., 0., slot=4), Target(START, 40., 3., 0., slot=7),
                     Target(START, 50., -3., 0., slot=8))
  monkeypatch.setattr(widget, '_start', Mock())
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: START)
  monkeypatch.setattr(markers.gui_app, 'font', Mock())
  monkeypatch.setattr(markers, 'font_fallback', lambda font: font)
  monkeypatch.setattr(markers, 'measure_text_cached', lambda font, text, size: rl.Vector2(.42 * len(text) * size, size))
  triangles, texts, backgrounds = Mock(), Mock(), Mock()
  monkeypatch.setattr(rl, 'draw_triangle_fan', triangles)
  monkeypatch.setattr(rl, 'draw_text_ex', texts)
  monkeypatch.setattr(rl, 'draw_rectangle_rounded', backgrounds)
  model = SimpleNamespace(timestampEof=START, leadsV3=[SimpleNamespace(prob=.9, x=[31.52], y=[0.], v=[10.])],
                          velocity=SimpleNamespace(x=[10.]), position=SimpleNamespace(x=[0., 100.], y=[0., 0.]))

  class SM(dict):
    valid = {'modelV2': True, 'radarState': True}
    logMonoTime = {'modelV2': START, 'radarState': START}

  renderer = SimpleNamespace(project_defender_lead=lambda distance, lateral, **kwargs: (1000. + lateral * 100., 600. - distance * 2.))
  widget.draw(rl.Rectangle(0., 0., 2160., 1080.), renderer, SM(modelV2=model, radarState=SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=30., yRel=0., vRel=0.))), show_surrounding=True)
  assert not widget._markers[2]  # Numeric similarity cannot merge independent candidates.
  assert triangles.call_count == 8  # Green plus three ordinary slots, including a separately drawn shared tip.
  assert markers.LEAD_MARKER_SIZE == (56., 44.) and markers.MARKER_OUTLINE == 5.
  labels = [c.args for c in texts.call_args_list if c.args[1] in ('04', '07', '08')]
  assert [(c[1], c[3]) for c in labels] == [('04', 42.), ('07', 42.), ('08', 42.)]
  assert all(c[5] == markers.SURROUNDING_COLOR for c in labels)
  assert widget._emphasis.report['reason'] == 'UNKNOWN_SOURCE_OR_GENERATION'
  assert sum(c.args[3].a == 230 for c in backgrounds.call_args_list) >= 2  # Two ordinary labels.


@pytest.mark.parametrize('slot', (None, -1, 40))
def test_slot_label_does_not_invent_missing_or_invalid_indexes(slot, monkeypatch):
  text = Mock()
  monkeypatch.setattr(rl, 'draw_text_ex', text)
  result = markers.DefenderLeadMarkers._draw_slot_label(Target(START, 30., 0., 0., slot=slot),
    (500., 300.), rl.Rectangle(0., 0., 2160., 1080.), [], markers.RADAR_COLOR, markers.LEAD_SLOT_SIZE, lead=True)
  assert result is None
  text.assert_not_called()


def test_surrounding_labels_yield_to_reserved_overlays_and_hide_stale_targets(monkeypatch):
  widget = markers.DefenderLeadMarkers()
  widget._surrounding = (Target(START, 30., 0., 0., slot=7),)
  text = Mock()
  monkeypatch.setattr(rl, 'draw_text_ex', text)
  monkeypatch.setattr(markers.gui_app, 'font', Mock())
  monkeypatch.setattr(markers, 'font_fallback', lambda font: font)
  monkeypatch.setattr(markers, 'measure_text_cached', lambda font, text, size: rl.Vector2(70., size))
  renderer = SimpleNamespace(project_defender_lead=lambda *args, **kwargs: (500., 300.))
  rect = rl.Rectangle(0., 0., 2160., 1080.)
  widget._draw_surrounding(START, rect, renderer, [rl.Rectangle(400., 200., 200., 200.)], None)
  widget._draw_surrounding(START + SCAN_TIMEOUT_NS + 1, rect, renderer, [], None)
  text.assert_not_called()


# Execution deferred until the requested FPGA integration verification.
@pytest.mark.parametrize('slot,label', [(0,'00'), (9,'09'), (10,'10'), (39,'39'),
                                       (None,''), (-1,''), (40,''), (True,''), ('7','')])
def test_slot_number_preserves_zero_and_rejects_missing_or_invalid_indexes(slot, label):
  target = Target(START, 0., 0., 0., slot=slot)
  assert markers.DefenderLeadMarkers._slot_label(target) == label
  expected = '0  +0.0' if slot is None else '-'
  assert markers.DefenderLeadMarkers._format_target(target) == expected
  assert markers.DefenderLeadMarkers._format_target(target, include_slot=False) == expected


def test_slot_number_is_attached_to_original_target_after_distance_sorting():
  targets = (Target(START, 40., 0., 1., slot=0), Target(START, 15., 0., -1., slot=39))
  assert [markers.DefenderLeadMarkers._format_target(t).split()[0]
          for t in sorted(targets, key=lambda target: target.distance)] == ['39', '00']


@pytest.mark.parametrize('width,height', [(2160., 1080.), (1530., 1020.), (1280., 640.)])
@pytest.mark.parametrize('bottom_debug,right_debug', [(False, False), (True, False), (False, True), (True, True)])
@pytest.mark.parametrize('alert_height', [0., 271.])
def test_numbers_panel_stays_above_gear_and_status_stack(width, height, bottom_debug, right_debug, alert_height):
  rect = rl.Rectangle(30., 30., width, height)
  scale = .5 if height < 700 else 1.
  # Compact alerts reserve the same fraction of the screen.
  alert_height *= scale
  panel = markers.DefenderLeadMarkers._readout_bounds(rect, bottom_debug=bottom_debug,
    right_debug=right_debug, alert_height=alert_height)
  gear = markers.gear_readout_rect(rect, 280. * scale, bottom_debug=bottom_debug,
    right_debug=right_debug, alert_height=alert_height)
  assert panel is not None and gear is not None
  assert panel.x == gear.x
  assert panel.y + panel.height + 12. * scale == gear.y
  assert panel.y >= rect.y + 24. * scale
  assert panel.x + panel.width <= rect.x + rect.width
  assert not rl.check_collision_recs(panel, gear)


def test_numbers_panel_hides_when_stack_does_not_fit():
  assert markers.DefenderLeadMarkers._readout_bounds(rl.Rectangle(0., 0., 180., 150.)) is None
