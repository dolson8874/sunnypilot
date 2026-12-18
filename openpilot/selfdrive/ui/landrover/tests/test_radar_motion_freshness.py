
import pytest

from openpilot.selfdrive.ui.landrover.radar_motion import MotionEstimator, MOTION_AGE_NS
from openpilot.selfdrive.ui.landrover.tests.test_radar_motion import inputs, NOW
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene

scene = marker_scene


@pytest.mark.parametrize('case,state', [('old', 'OLD'), ('future', 'FUTURE'), ('invalid', 'INVALID')])
def test_invalid_measurements_keep_input_clock_evidence(case, state):
  sm = inputs()
  sm.logMonoTime = sm.logMonoTime.copy()
  sm.valid = sm.valid.copy()
  if case == 'old': sm.logMonoTime['carState'] = NOW-MOTION_AGE_NS-1
  if case == 'future': sm.logMonoTime['carState'] = NOW+1
  if case == 'invalid': sm.valid['carState'] = False
  result = MotionEstimator().update(sm, NOW).record()
  assert result['inputs']['carState']['state'] == state
  assert result['inputs']['carState']['event_ns'] == sm.logMonoTime['carState']
  assert result['inputs']['carState']['received_ns'] is None
  assert result['checked_ns'] == NOW and result['speed'] is None


def test_receiver_compares_clocks_after_submaster_receive(scene, monkeypatch):
  from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
  clock = [NOW]
  sm = inputs()
  sm.logMonoTime = sm.logMonoTime.copy()
  def update(timeout):
    assert timeout == 0
    sm.logMonoTime.update(dict.fromkeys(sm.valid, NOW+1_000_000))
    clock[0] = NOW+2_000_000
  sm.update = update
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: clock[0])
  from openpilot.selfdrive.ui.landrover.marker_receiver import poll_motion
  value, report = poll_motion(sm, MotionEstimator(), {})
  assert value.reason is None and value.checked_ns == NOW+2_000_000
  assert report['finished_ns'] == NOW+2_000_000
  assert value.record()['inputs']['carState']['state'] == 'FRESH'


def test_draw_captures_motion_before_sampling_draw_clock(scene, monkeypatch):
  from dataclasses import replace
  from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
  original = scene.widget._motion
  def clock():
    # Emulate a receiver update while the UI is sampling its clock.
    scene.widget._motion = replace(original, time_ns=NOW+1, car_ns=NOW+1)
    return NOW
  monkeypatch.setattr(markers.time, 'monotonic_ns', clock)
  scene.widget.draw(scene.rect, scene.renderer, scene.sm)
  assert scene.widget._markers[1] is scene.target
  assert scene.widget._diagnostics.snapshot()['decision']['motion']['time_ns'] == NOW
