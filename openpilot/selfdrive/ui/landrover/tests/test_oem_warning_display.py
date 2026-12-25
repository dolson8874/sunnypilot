from types import SimpleNamespace
from unittest.mock import Mock

import raylib_nb as rl
import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.landrover import oem_warning as module


def status(**changes):
  message = messaging.new_message('flexrayStatus')
  value = {'version': 1, 'sourceEpoch': 9_000_000_000, 'observedMonoTime': 10_000_000_000,
           'valid': True, 'requested': True, 'source': 6}
  value.update(changes)
  message.flexrayStatus.oemSteeringWarning = value
  return message.flexrayStatus


@pytest.mark.parametrize('change', [{'version': 0}, {'source': 5}, {'valid': False}, {'requested': False},
                                   {'sourceEpoch': 0}, {'sourceEpoch': 10_000_000_001},
                                   {'observedMonoTime': 10_100_000_001}, {'observedMonoTime': 9_900_000_000}])
def test_old_unknown_expired_or_inconsistent_status_never_shows(change):
  assert not module.warning_active(status(**change), 10_100_000_000, 10_100_000_000)


def test_freshness_checks_both_event_and_original_observation():
  assert module.warning_active(status(), 10_100_000_000, 10_100_000_000)
  assert not module.warning_active(status(), 10_200_000_000, 10_200_000_000)
  assert not module.warning_active(status(), 10_100_000_000, 10_100_000_001)
  assert not module.warning_active(status(), 10_100_000_000, 9_900_000_000)
  assert not module.warning_active(SimpleNamespace(), 10_100_000_000, 10_100_000_000)
  assert not module.warning_active(messaging.new_message('flexrayStatus').flexrayStatus, 10, 10)


def test_candidate_banner_respects_vehicle_current_trip_and_alert_priority(monkeypatch):
  from opendbc.car.landrover.values import CAR
  class SM(dict):
    pass
  sm = SM(flexrayStatus=status(), carParams=SimpleNamespace(carFingerprint=CAR.LANDROVER_DEFENDER_2023))
  sm.valid = {'flexrayStatus': True, 'carParams': True}
  sm.recv_frame = {'flexrayStatus': 2, 'carParams': 2}
  sm.logMonoTime = {'flexrayStatus': 10_100_000_000}
  state = SimpleNamespace(started=True, started_frame=1, sm=sm)
  monkeypatch.setattr(module, 'ui_state', state)
  monkeypatch.setattr(module.time, 'monotonic_ns', lambda: 10_100_000_000)
  labels = Mock()
  monkeypatch.setattr(module, 'gui_label', labels)
  monkeypatch.setattr(module.rl, 'draw_rectangle_rounded', Mock())
  monkeypatch.setattr(module.rl, 'draw_rectangle_rounded_lines_ex', Mock())
  renderer = module.OemWarningRenderer()
  renderer.render(rl.Rectangle(0, 0, 2160, 1080), allowed=False)
  labels.assert_not_called()
  renderer.render(rl.Rectangle(0, 0, 2160, 1080))
  assert [c.args[1] for c in labels.call_args_list] == ['Keep your hands on the wheel', 'Vehicle warning candidate']
  for call in labels.call_args_list:
    box = call.args[0]
    assert 0 <= box.x < box.x + box.width <= 2160 and 0 <= box.y < box.y + box.height <= 1080
  labels.reset_mock()
  sm.recv_frame['flexrayStatus'] = 0
  renderer.render(rl.Rectangle(0, 0, 2160, 1080))
  labels.assert_not_called()
  sm.recv_frame['flexrayStatus'] = 2
  sm['carParams'].carFingerprint = CAR.RANGEROVER_VOGUE_2017
  renderer.render(rl.Rectangle(0, 0, 2160, 1080))
  labels.assert_not_called()
