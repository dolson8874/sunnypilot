from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import raylib_nb as rl

from openpilot.cereal import log
from openpilot.selfdrive.ui.sunnypilot.onroad import developer_ui as dev
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui.cpu_usage import CpuUsageSummary, CPU_MAX_AGE_NS, MAX_CPU_CORES


def test_summary_is_current_maximum_not_history_average_and_keeps_idle_zero():
  summary = CpuUsageSummary()
  assert summary.update([32, 62, 62, 92], 1) == 'CPU 92'
  assert summary.update([100, 100, 100, 100, 100, 100, 8, 0], 2) == 'CPU 100'
  assert summary.update([0] * 8, 3) == 'CPU 0'  # Falls immediately; never retains a historical maximum.
  assert summary.update([100] * MAX_CPU_CORES, 4) == 'CPU 100'


@pytest.mark.parametrize('values', [[], [-1, 62], [101], [True], [float('nan')], [float('inf')], [1] * (MAX_CPU_CORES + 1)])
def test_invalid_report_is_unknown_and_does_not_keep_previous_values(values):
  summary = CpuUsageSummary()
  summary.update([62, 92], 1)
  assert summary.update(values, 2) == 'CPU --'
  assert summary.stamp is None
  assert summary.update([62, 62], 3) == 'CPU 62'


def test_same_report_is_cached_but_reset_allows_recovery():
  summary = CpuUsageSummary()
  assert summary.update([62, 92], 1) == 'CPU 92'
  # Cached formatting does not repeatedly traverse the per-core array.
  assert summary.update(None, 1) == 'CPU 92'
  assert summary.reset() == 'CPU --'
  assert summary.update([0], 1) == 'CPU 0'
  assert summary.update([100], 0) == 'CPU --'


@pytest.fixture
def scene(monkeypatch):
  class Streams(dict):
    valid = {'deviceState': True}
    logMonoTime = {'deviceState': 9_500_000_000}

  sm = Streams(deviceState=SimpleNamespace(cpuUsagePercent=[32, 62, 62, 92]),
               selfdriveState=SimpleNamespace(alertSize=log.SelfdriveState.AlertSize.none))
  state = SimpleNamespace(sm=sm, started=True, car_fresh=False, device_fresh=True)
  state.received_since_started = lambda service: state.device_fresh if service == 'deviceState' else state.car_fresh
  monkeypatch.setattr(dev, 'ui_state', state)
  monkeypatch.setattr(dev.time, 'monotonic_ns', lambda: 10_000_000_000)
  monkeypatch.setattr(dev, 'measure_text_cached', lambda font, text, size: rl.Vector2(len(text) * size * .6, size))
  calls = {name: Mock() for name in ('draw_text_ex', 'draw_rectangle')}
  for name, call in calls.items():
    monkeypatch.setattr(rl, name, call)
  renderer = object.__new__(dev.DeveloperUiRenderer)
  renderer.dev_ui_mode = dev.DeveloperUiState.RIGHT
  renderer.cpu_usage = CpuUsageSummary()
  renderer._font_bold = object()
  renderer._draw_right_dev_ui = Mock()
  renderer._draw_bottom_dev_ui = Mock()
  return SimpleNamespace(renderer=renderer, state=state, sm=sm, calls=calls, rect=rl.Rectangle(10, 20, 2160, 1080))


def test_device_cpu_is_visible_without_vehicle_can_and_fits_reserved_column(scene):
  scene.renderer._render(scene.rect)
  call = scene.calls['draw_text_ex'].call_args.args
  assert call[1] == '92'
  assert scene.calls['draw_text_ex'].call_args_list[0].args[1] == 'CPU '
  assert '\n' not in call[1] and '%' not in call[1]
  assert scene.rect.x + scene.rect.width - 392 <= call[2].x
  assert call[2].x + len(call[1]) * call[3] * .6 <= scene.rect.x + scene.rect.width
  assert call[2].y == scene.rect.y + 180
  assert call[3] == 64
  scene.renderer._draw_right_dev_ui.assert_not_called()


@pytest.mark.parametrize('mode,expected', [(0, 0), (1, 0), (2, 1), (3, 1)])
def test_existing_modes_keep_their_vehicle_metrics_and_gate_cpu(scene, mode, expected):
  scene.state.car_fresh = True
  scene.renderer.dev_ui_mode = mode
  scene.renderer._render(scene.rect)
  assert scene.calls['draw_text_ex'].call_count == expected * 2
  assert scene.renderer._draw_right_dev_ui.call_count == int(mode in (2, 3))
  assert scene.renderer._draw_bottom_dev_ui.call_count == int(mode in (1, 3))


@pytest.mark.parametrize('size', [log.SelfdriveState.AlertSize.mid, log.SelfdriveState.AlertSize.full])
def test_alerts_take_priority_over_cpu(scene, size):
  scene.sm['selfdriveState'].alertSize = size
  scene.renderer._render(scene.rect)
  scene.calls['draw_text_ex'].assert_not_called()


@pytest.mark.parametrize('kind', ['invalid', 'expired', 'future', 'not_started', 'old_trip'])
def test_invalid_or_old_device_state_cannot_display_cached_usage(scene, kind):
  scene.renderer._render(scene.rect)
  scene.calls['draw_text_ex'].reset_mock()
  if kind == 'invalid':
    scene.sm.valid['deviceState'] = False
  elif kind == 'expired':
    scene.sm.logMonoTime['deviceState'] = 10_000_000_000 - CPU_MAX_AGE_NS
  elif kind == 'future':
    scene.sm.logMonoTime['deviceState'] = 10_000_000_001
  elif kind == 'old_trip':
    scene.state.device_fresh = False
  else:
    scene.state.started = False
  scene.renderer._render(scene.rect)
  if kind == 'not_started':
    scene.calls['draw_text_ex'].assert_not_called()
  else:
    assert scene.calls['draw_text_ex'].call_args.args[1] == '--'


def test_longest_text_stays_inside_the_existing_marker_reservation(scene):
  scene.sm['deviceState'].cpuUsagePercent = [100] * 8
  scene.renderer._render(scene.rect)
  assert scene.calls['draw_text_ex'].call_args.args[1] == '100'
  x, _, width, _, _ = scene.calls['draw_rectangle'].call_args.args
  assert x >= scene.rect.x + scene.rect.width - 392
  assert x + width <= scene.rect.x + scene.rect.width
  # Larger digits and their backdrop stay above the first Rel Dist label.
  _, y, _, height, _ = scene.calls['draw_rectangle'].call_args.args
  assert y + height < scene.rect.y + 260
  label, number = scene.calls['draw_text_ex'].call_args_list
  assert label.args[3] == 52 and number.args[3] == 64
