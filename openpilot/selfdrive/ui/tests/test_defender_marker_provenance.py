import json
from types import SimpleNamespace
from unittest.mock import Mock

import raylib_nb as rl
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.ui.landrover.marker_diagnostics import (
  ALL_SLOT_BYTES, NORMAL_BYTES, Element, Item, RenderDiagnostics, Source, render_payload,
)
from openpilot.selfdrive.ui.onroad import augmented_road_view as road, defender_lead_markers as markers
from openpilot.selfdrive.ui.onroad.defender_radar import SlotObservation, SlotLifecycle, Target
from openpilot.selfdrive.ui.landrover.radar_motion import Motion
from opendbc.car.landrover.radar_interface import ScanResult, SlotReceipt
from opendbc.car.landrover.values import CAR

NOW = 10_000_000_000


def snapshot(targets, *, stamp=NOW, observations=None, counter=7):
  pub = ScanResult('complete', None, counter & 15, stamp - 10, stamp - 2, stamp, stamp, 'next_header')
  receipts = {t.slot: SlotReceipt(t.time_ns, stamp - 5, stamp - 2, stamp) for t in targets}
  lifecycles = tuple(SlotLifecycle(t.slot, 1, None, t.slot+1, 7, False, True, counter & 255) for t in targets)
  return (targets, receipts, (('occupied', None),) * 40, pub, pub, (('complete', 1),), observations or (),
          lifecycles, {}, ('render_fixture', 1, 0))


def prime_emphasis(widget, snap, now_ns=NOW):
  # Rendering-only tests start one genuinely distinct accepted scan before the
  # displayed snapshot. Temporal behavior itself is tested without priming.
  if snap is None or len(snap) <= 9 or not snap[0]:
    return
  target = snap[0][0]
  counter = snap[7][0].publication_counter_u8
  previous = snapshot((target._replace(time_ns=target.time_ns-110_000_000),),
                      stamp=snap[3].closed_ns-110_000_000, counter=counter-1)
  previous = (*previous[:7], tuple(r._replace(publication_counter_u8=(counter-1) & 255) for r in snap[7]), previous[8], snap[9])
  widget._emphasis.clear()
  widget._emphasis.update(previous[0][0], previous, now_ns-110_000_000)
  widget._last_receiver_epoch = snap[9]



def payload(widget):
  instance, report = widget._render_pending
  return render_payload(report, instance, 0, 0)


@pytest.fixture
def scene(monkeypatch):
  widget = markers.DefenderLeadMarkers()
  monkeypatch.setattr(widget, '_start', lambda: None)
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: NOW)
  monkeypatch.setattr(markers.gui_app, 'font', Mock())
  monkeypatch.setattr(markers, 'font_fallback', lambda font: font)
  monkeypatch.setattr(markers, 'measure_text_cached', lambda font, text, size: rl.Vector2(.42 * len(text) * size, size))
  calls = {name: Mock() for name in ('draw_triangle_fan', 'draw_text_ex', 'draw_rectangle_rounded', 'draw_line_ex')}
  for name, call in calls.items():
    monkeypatch.setattr(rl, name, call)
  target = Target(NOW - 20, 30., 0., -1., slot=4, valid_until_ns=NOW + 400_000_000)
  widget._snapshot = snapshot((target,))
  prime_emphasis(widget, widget._snapshot)
  widget._motion = Motion(time_ns=NOW, car_ns=NOW, speed=20., curvature_error=.0001, reason=None)
  model = SimpleNamespace(timestampEof=NOW, leadsV3=[SimpleNamespace(prob=.9, x=[30. + RADAR_TO_CAMERA], y=[0.], v=[9.])],
                          velocity=SimpleNamespace(x=[10.]), position=SimpleNamespace(x=[0., 100.], y=[0., 0.]))

  class SM(dict):
    valid = {'modelV2': True, 'radarState': True}
    logMonoTime = {'modelV2': NOW - 100, 'radarState': NOW}
  sm = SM(modelV2=model, radarState=SimpleNamespace(mdMonoTime=NOW-100,
    leadOne=SimpleNamespace(present=True, dRel=30., yRel=0., vRel=-1., radar=False)))
  renderer = SimpleNamespace(project_defender_lead=lambda distance, lateral, **kwargs: (1000. + lateral * 150., 600. - distance * 2.))
  rect = rl.Rectangle(0., 0., 2160., 1080.)
  return SimpleNamespace(widget=widget, target=target, model=model, sm=sm, renderer=renderer, rect=rect, calls=calls)


def draw(scene, **kwargs):
  scene.widget.draw(scene.rect, scene.renderer, scene.sm, **kwargs)
  return payload(scene.widget)


def test_report_is_final_draw_result_with_original_receipts_and_exact_strings(scene):
  p = draw(scene)
  model, radar = p['latest']['items']
  assert p['version'] == 1 and p['semantics'] == 'draw_calls_not_present'
  assert p['latest']['model_ns'] == NOW and p['latest']['model_event_ns'] == NOW - 100
  assert radar['label'][:3] == [True, None, '04']
  assert radar['numbers'][:3] == [True, None, '25.2']
  assert radar['triangle'][0] and model['triangle'][0] and not p['latest']['merged']
  assert radar['target']['slot'] == 4 and radar['target']['distance'] == 30.
  assert radar['source'][1][0] == scene.target.time_ns
  assert p['publications'][radar['source'][0]]['closed_ns'] == NOW
  assert radar['numbers'][2] in [c.args[1] for c in scene.calls['draw_text_ex'].call_args_list]
  old = scene.widget._render_pending
  draw(scene)
  assert old[1][0][0] == 1 and scene.widget._render_pending[1][0][0] == 2


def test_ui_draw_only_hands_off_bounded_objects_without_serializing_or_writing(scene, monkeypatch):
  from openpilot.selfdrive.ui.landrover import marker_diagnostics
  def forbidden(*args, **kwargs):
    raise AssertionError('Serialization must not run from draw')
  monkeypatch.setattr(marker_diagnostics.json, 'dumps', forbidden)
  scene.widget.draw(scene.rect, scene.renderer, scene.sm)
  assert scene.widget._journal_pending is not None
  assert len(scene.widget._journal_pending[1][0][8]) <= 41
  assert scene.widget._journal_pending[2]['camera'] is None
  assert scene.widget._journal_pending[2]['colors_rgba']['radar'] == (0, 220, 255, 255)
  assert scene.widget._journal is None


def test_stop_does_not_relabel_a_previous_camera_frame_as_current(scene):
  scene.widget.camera_context = {'frame_id': 7}
  scene.widget.model_clock_context = {'timestamp_eof_ns': NOW - 10}
  scene.widget.stop('OPTION_OFF')
  assert scene.widget._journal_pending[2]['camera'] is None
  assert scene.widget._journal_pending[2]['model_clock'] is None
  assert payload(scene.widget)['latest']['gate'] == 'OPTION_OFF'


def test_worker_latest_is_separate_from_draw_source(scene, monkeypatch):
  original = scene.widget._draw_leads
  other = snapshot((scene.target._replace(time_ns=NOW + 1),), stamp=NOW + 20)
  def concurrent(*args, **kwargs):
    scene.widget._snapshot = other
    return original(*args, **kwargs)
  monkeypatch.setattr(scene.widget, '_draw_leads', concurrent)
  p = draw(scene)
  assert p['publications'][p['latest']['draw_publication']]['closed_ns'] == NOW
  event = Mock()
  monkeypatch.setattr(markers.cloudlog, 'event', event)
  scene.widget._publish_receiver_state(SimpleNamespace(snapshot=lambda: other))
  values = event.call_args.kwargs
  assert values['diagnostic_version'] == 2
  assert values['radar_bus'] == 1 and values['radar_dbc'] == markers.RADAR_DBC_NAME
  assert values['receipt_time_semantics'] == 'Event.logMonoTime'
  assert values['accepted_publication']['closed_ns'] == NOW + 20
  rendered = values['render_diagnostic']
  assert rendered['publications'][rendered['latest']['items'][1]['source'][0]]['closed_ns'] == NOW


def test_cached_surrounding_keeps_source_a_when_receiver_b_changes(scene, monkeypatch):
  surrounding = scene.target._replace(slot=7, lateral=3., distance=40.)
  scene.widget._snapshot = snapshot((scene.target, surrounding))
  draw(scene, show_surrounding=True)
  original_targets = scene.widget._snapshot[0]
  scene.widget._snapshot = snapshot(original_targets, stamp=NOW + 100, counter=8)
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: NOW+100)
  p = draw(scene, show_surrounding=True)
  item = next(i for i in p['latest']['items'] if i['role'] == 'surrounding')
  assert p['publications'][p['latest']['draw_publication']]['closed_ns'] == NOW + 100
  assert p['publications'][item['source'][0]]['closed_ns'] == NOW
  assert item['source'][1][1] == NOW - 5


def test_triangle_success_does_not_imply_label_success(scene, monkeypatch):
  original = scene.widget._draw_slot_label
  def collision(target, point, rect, reserved, *args, **kwargs):
    return original(target, point, rect, [rect], *args, **kwargs)
  monkeypatch.setattr(scene.widget, '_draw_slot_label', collision)
  radar = draw(scene)['latest']['items'][1]
  assert radar['triangle'][0] and radar['numbers'][0]
  assert radar['label'][:3] == [False, 'LABEL_COLLISION', '04']


def test_panel_absence_and_placeholder_are_distinct(scene, monkeypatch):
  scene.sm['radarState'].leadOne.present = False
  p = draw(scene)
  model = p['latest']['items'][0]
  assert model['numbers'][:3] == [True, 'NO_PROCESSED_LEAD', '-'] and model['target'] is None
  monkeypatch.setattr(scene.widget, '_readout_bounds', lambda *args, **kwargs: None)
  radar = draw(scene)['latest']['items'][1]
  assert radar['triangle'][0] and radar['numbers'][:2] == [False, 'NO_READOUT_SPACE']


def test_imperial_numbers_log_the_actual_string_and_keep_si(scene):
  radar = draw(scene, metric=False)['latest']['items'][1]
  assert radar['numbers'][2] == '82.6'
  assert radar['target']['distance'] == 30. and radar['target']['speed'] == -1.
  assert payload(scene.widget)['latest']['distance_unit'] == 'ft'


def install_all_slots(scene, *, changed=0):
  targets = tuple(scene.target if slot == 4 else scene.target._replace(
    slot=slot, distance=15. + slot * 3. + changed, lateral=-4. + slot / 5., stable=False) for slot in range(40))
  observations = tuple(SlotObservation(t.slot, 'occupied', None if t.distance <= 100 else 'RANGE_FILTER',
                                       t, SlotReceipt(t.time_ns, NOW - 5, NOW - 2, NOW)) for t in targets)
  # Ordinary selector input remains unchanged; full mode sees the extra observations.
  scene.widget._snapshot = snapshot((scene.target,), observations=observations)
  return observations


def test_all_slots_attempts_40_without_duplicating_lead_and_preserves_normal_selection(scene):
  observations = install_all_slots(scene)
  p = draw(scene, all_slots=True)
  assert scene.widget._markers[1] is scene.target
  assert len(p['latest']['slots']) == 40
  assert len(p['latest']['items']) == 41  # Model + selected radar + other 39 slots.
  surrounding = [i for i in p['latest']['items'] if i['role'] == 'surrounding']
  assert {i['target']['slot'] for i in surrounding} == set(range(40)) - {4}
  assert any(i['target']['distance'] > 100 for i in surrounding)
  assert p['latest']['items'][1]['label'][0]
  assert observations[0].target.stable is False
  lead_bounds = p['latest']['items'][1]['label'][4]
  for item in surrounding:
    if item['label'][0]:
      assert not rl.check_collision_recs(rl.Rectangle(*lead_bounds), rl.Rectangle(*item['label'][4]))
  assert len(json.dumps(p).encode()) <= ALL_SLOT_BYTES
  assert not p['latest_omitted']


def test_all_slot_state_retains_empty_invalid_stale_but_does_not_draw_them(scene):
  observations = list(install_all_slots(scene))
  for slot, state in enumerate(('observed-empty', 'invalid', 'stale')):
    observations[slot] = observations[slot]._replace(state=state)
  scene.widget._snapshot = (*scene.widget._snapshot[:6], tuple(observations))
  p = draw(scene, all_slots=True)
  attempted = {i['target']['slot'] for i in p['latest']['items'] if i['target'] is not None}
  assert not attempted.intersection({0, 1, 2})
  assert [row[1] for row in p['latest']['slots'][:3]] == ['observed-empty', 'invalid', 'stale']


def test_all_cache_updates_when_normal_targets_and_model_do_not_change(scene):
  install_all_slots(scene)
  draw(scene, all_slots=True)
  install_all_slots(scene, changed=1)
  p = draw(scene, all_slots=True)
  target = next(i for i in p['latest']['items'] if i['target'] and i['target']['slot'] == 0)
  assert target['target']['distance'] == 16.
  draw(scene, all_slots=False)
  assert scene.widget._surrounding == ()
  assert len(draw(scene, all_slots=True)['latest']['items']) == 41


@pytest.mark.parametrize('reason', ['OPTION_OFF', 'CALIBRATION_UNAVAILABLE', 'ALERT_PRIORITY', 'LANE_EDITOR', 'MODEL_NOT_STARTED'])
def test_suppression_is_current_empty_draw_without_starting_receiver(scene, reason):
  draw(scene)
  scene.widget.suppress(reason)
  p = payload(scene.widget)
  assert p['latest']['gate'] == reason and p['latest']['items'] == []
  assert scene.widget._thread is None


def test_same_slot_new_publication_updates_latest_without_unbounded_transitions(scene, monkeypatch):
  first = draw(scene)
  other = scene.target._replace(time_ns=NOW - 1, distance=31.)
  scene.widget._snapshot = snapshot((other,), stamp=NOW + 1, counter=8)
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: NOW+1)
  p = draw(scene)
  assert p['latest']['items'][1]['target']['distance'] == 31.
  assert p['publications'][p['latest']['items'][1]['source'][0]]['closed_ns'] == NOW + 1
  assert p['transition_sequence'] == first['transition_sequence']
  assert p['latest']['draw_sequence'] == first['latest']['draw_sequence'] + 1


def test_history_gap_and_payload_cap_are_explicit():
  d = RenderDiagnostics()
  for index in range(100):
    d.record(NOW + index, None, None, None, True, False, None, (), gate='A' if index % 2 else 'B')
  p = render_payload(d.snapshot(), d.instance, 0, 0)
  assert p['history_evictions_total'] == 84 and p['transition_gap'] == 84
  assert len(p['transitions']) == 16
  assert len(json.dumps(p).encode()) <= NORMAL_BYTES
  target = Target(NOW, float('nan'), 0., 0., slot=0)
  d.record(NOW, None, None, None, True, False, None, (Item('radar', target, Source(), label=Element(text='x' * 20_000)),))
  p = render_payload(d.snapshot(), d.instance, 0, 0)
  assert p['latest_omitted'] and p['latest'] is None
  json.dumps(p, allow_nan=False)
  assert len(json.dumps(p).encode()) <= NORMAL_BYTES
  assert RenderDiagnostics().instance != d.instance


def test_diagnostic_failure_does_not_stop_draw_or_receiver(scene, monkeypatch):
  monkeypatch.setattr(scene.widget._render_diagnostics, 'record', Mock(side_effect=ValueError('injected')))
  scene.widget.draw(scene.rect, scene.renderer, scene.sm)
  assert scene.calls['draw_triangle_fan'].called and scene.widget._render_pending is None
  assert scene.widget._render_diagnostics.failures == 1
  monkeypatch.setattr(markers.cloudlog, 'event', Mock(side_effect=OSError('injected')))
  scene.widget._publish_receiver_state(SimpleNamespace(snapshot=lambda: scene.widget._snapshot))
  assert scene.widget._targets == (scene.target,)
  assert scene.widget._render_diagnostics.failures == 2


@pytest.mark.parametrize('condition,reason', [('disabled','OPTION_OFF'), ('calibration','CALIBRATION_UNAVAILABLE'),
                                           ('model','MODEL_NOT_STARTED'), ('alert','ALERT_PRIORITY'), ('editor','LANE_EDITOR')])
def test_actual_outer_gate_records_suppression(condition, reason, monkeypatch):
  class SM(dict):
    valid = {'carParams': True, 'extrinsicsCalibration': condition != 'calibration'}
    recv_frame = {'carParams': 10, 'extrinsicsCalibration': 10, 'modelV2': 9 if condition == 'model' else 10}
  sm = SM(carParams=SimpleNamespace(carFingerprint=CAR.LANDROVER_DEFENDER_2023),
          extrinsicsCalibration=SimpleNamespace(calStatus=road.CALIBRATED,rpyCalib=[0,0,0],height=[1.4]),
          selfdriveState=SimpleNamespace(alertSize=log.SelfdriveState.AlertSize.mid if condition == 'alert' else log.SelfdriveState.AlertSize.none))
  monkeypatch.setattr(road, 'ui_state', SimpleNamespace(sm=sm,started_frame=10,defender_lead_markers=condition!='disabled',
                                                     defender_surrounding_radar_markers=False,is_metric=True))
  monkeypatch.setattr(road.gui_app, 'sunnypilot_ui', lambda: False)
  widget = markers.DefenderLeadMarkers()
  view = SimpleNamespace(_lead_markers=widget,stream_type=None,_lane_preference=SimpleNamespace(is_open=condition=='editor'),
                         _content_rect=None,model_renderer=None)
  monkeypatch.setattr(widget, '_start', lambda: None)
  draw_call = Mock()
  monkeypatch.setattr(widget, 'draw', draw_call)
  road.AugmentedRoadView._render_defender_leads(view)
  if condition in ('calibration', 'model'):
    assert widget.projection_gate_reason == reason and draw_call.called
    assert widget._render_pending is None  # Selection/numbers continue inside draw.
  else:
    assert payload(widget)['latest']['gate'] == reason
    assert not draw_call.called
  assert widget._thread is None


@pytest.mark.parametrize('match', [True, False])
def test_camera_context_is_observed_not_inferred_when_metadata_does_not_match(monkeypatch, match):
  class SM(dict):
    valid = {'carParams': True, 'extrinsicsCalibration': False}
    recv_frame = {'carParams': 1}
  sm = SM(carParams=SimpleNamespace(carFingerprint=CAR.LANDROVER_DEFENDER_2023), extrinsicsCalibration=None,
          selfdriveState=SimpleNamespace(alertSize=log.SelfdriveState.AlertSize.none))
  monkeypatch.setattr(road, 'ui_state', SimpleNamespace(sm=sm, started_frame=1, defender_lead_markers=True,
                                                     defender_surrounding_radar_markers=False,is_metric=True))
  monkeypatch.setattr(road.gui_app, 'sunnypilot_ui', lambda: False)
  widget = markers.DefenderLeadMarkers()
  monkeypatch.setattr(widget, '_start', lambda: None)
  monkeypatch.setattr(widget, 'draw', Mock())
  view = SimpleNamespace(_lead_markers=widget, stream_type=road.NARROW_ROAD_CAM,_lane_preference=None,
                         _content_rect=None,model_renderer=None,
                         _camera_metadata=road.CameraFrameMetadata(clock=lambda: NOW),
                         frame=SimpleNamespace(frame_id=7, idx=0),
                         client=SimpleNamespace(valid=False, frame_id=7 if match else 8, timestamp_sof=900, timestamp_eof=1000,
                                                is_connected=lambda: True))
  for event in ('received', 'draw_begin', 'draw_end'):
    view._camera_metadata.observe(event, view.frame, view.client, view.stream_type)
  road.AugmentedRoadView._render_defender_leads(view)
  assert widget.camera_context['stream'] == 'narrowRoad'
  assert widget.camera_context['frame_id'] == (7 if match else None)
  assert widget.camera_context['timestamp_eof_ns'] == (1000 if match else None)
  assert widget.camera_context['unknown_reason'] == (None if match else 'RECEIVE_ID_MISMATCH')


def test_retained_transition_has_its_own_value_and_receipt_not_latest(scene, monkeypatch):
  draw(scene)
  original = scene.target
  other = scene.target._replace(slot=9, time_ns=NOW - 1, distance=31.)
  scene.widget._snapshot = snapshot((other,), stamp=NOW + 1, counter=8)
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: NOW+1)
  p = draw(scene)
  original_event = p['transitions'][0]
  radar = next(item for item in original_event[5] if item[0] == 'radar')
  assert radar[1][5] == original.slot and radar[1][1] == original.distance
  assert radar[3][0] == original.time_ns
  assert p['latest']['items'][1]['target'] is None
  assert scene.widget._calculated_candidate.slot == 9
  assert scene.widget._emphasis.report['state'] == 'waiting'


def test_decoder_preserves_40_slot_observations_outside_normal_range_and_expires():
  from openpilot.selfdrive.ui.tests.test_defender_radar_lifecycle import scan_frames, START, PERIOD
  from openpilot.selfdrive.ui.onroad.defender_radar import RadarMarkerScans
  from opendbc.car.can_definitions import CanData
  from opendbc.car.landrover.tests.radar_test_messages import seal_frames
  scans = RadarMarkerScans()
  member2 = scans.decoder.layout.slots[4][2]
  for counter in range(3):
    frames = []
    for address, data, source in scan_frames(scans, counter):
      word = int.from_bytes(data, 'little')
      if address == member2:
        word = (word & ~(2047 << 28)) | 1500 << 28
      frames.append(CanData(address, word.to_bytes(len(data), 'little'), source))
    scans.update(START + counter * PERIOD, [CanData(*f) for f in seal_frames(frames, counter)])
  assert len(scans.targets) == 1 and len(scans.snapshot()[6]) == 40
  observed = scans.observations[4]
  assert observed.state == 'occupied' and observed.reason is None
  assert observed.target.distance == 150.
  scans.expire(scans.deadline_ns + 1)
  assert len(scans.observations) == 40
  assert all(slot.state == 'stale' and slot.target is None for slot in scans.observations)


def test_expired_radar_is_not_retained_by_the_new_diagnostics(scene, monkeypatch):
  draw(scene, all_slots=False)
  old_report = scene.widget._render_pending
  now = scene.target.valid_until_ns + 1
  scene.model.timestampEof = now
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: now)
  p = draw(scene)
  assert scene.widget._markers[1] is None
  assert p['latest']['items'][1]['target'] is None
  assert not p['latest']['items'][1]['triangle'][0]
  assert old_report[1][0][8][1].target is scene.target


def test_option_off_terminal_record_is_best_effort_and_never_starts_receiver(scene, monkeypatch):
  draw(scene)
  scene.widget.stop('OPTION_OFF')
  assert scene.widget._thread is None and scene.widget._stop.is_set()
  event = Mock()
  monkeypatch.setattr(markers.cloudlog, 'event', event)
  scene.widget._publish_receiver_state(SimpleNamespace(snapshot=lambda: scene.widget._snapshot or snapshot(())))
  assert event.call_args.kwargs['render_diagnostic']['latest']['gate'] == 'OPTION_OFF'
  # Steady state is rate limited; stop does not force unbounded synchronous logs.
  scene.widget._publish_receiver_state(SimpleNamespace(snapshot=lambda: snapshot(())))
  assert event.call_count == 1


def test_legacy_report_without_render_field_is_not_invented(scene, monkeypatch):
  event = Mock()
  monkeypatch.setattr(markers.cloudlog, 'event', event)
  scene.widget._publish_receiver_state(SimpleNamespace(snapshot=lambda: scene.widget._snapshot))
  assert event.call_args.kwargs['diagnostic_version'] == 2
  assert event.call_args.kwargs['render_diagnostic'] is None
  assert scene.widget._render_pending is None


def test_all_labels_avoid_gear_status_and_debug_regions(scene):
  install_all_slots(scene)
  protected = scene.widget._full_mode_reserved(scene.rect, True, True, 271.)
  p = draw(scene, all_slots=True, bottom_debug=True, right_debug=True, alert_height=271.)
  for item in p['latest']['items']:
    if item['role'] == 'surrounding' and item['label'][0]:
      bounds = rl.Rectangle(*item['label'][4])
      assert all(not rl.check_collision_recs(bounds, region) for region in protected)


def test_receiver_failure_cleanup_does_not_restore_old_live_targets(scene, monkeypatch):
  class FailedObserver:
    restarts=1
    retry_at=0
    def poll(self, stop):
      stop.set()
      raise RuntimeError('injected child failure')
    def close(self): pass
  monkeypatch.setattr(markers, 'MarkerProcess', FailedObserver)
  monkeypatch.setattr(markers, 'drop_realtime', lambda: None)
  monkeypatch.setattr(markers, 'MarkerJournal', lambda: SimpleNamespace(start=lambda:None,close=lambda:None))
  monkeypatch.setattr(markers.cloudlog, 'exception', Mock())
  scene.widget._run()
  assert scene.widget._targets == () and scene.widget._snapshot is None
  assert scene.widget._motion.reason=='RECEIVER_UNAVAILABLE'


def test_model_numeric_similarity_does_not_merge_independently_selected_radar(scene):
  scene.sm['radarState'].leadOne.dRel += 1.
  p = draw(scene)
  radar = p['latest']['items'][1]
  model = p['latest']['items'][0]
  assert not p['latest']['merged']
  assert radar['triangle'][3] != model['triangle'][3]
  assert radar['projected_anchor'] == radar['triangle'][3]
