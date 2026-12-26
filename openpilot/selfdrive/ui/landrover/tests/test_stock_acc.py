from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.landrover import stock_acc as module
from opendbc.car.landrover.stock_acc_observation import StockAccObservation
from opendbc.car.landrover.tests.test_stock_acc_observation import EPOCH, feed, scenario


def status(data):
  return SimpleNamespace(**dict(data, enabled=True))


def test_current_state_does_not_depend_on_launch_permission_or_whole_history(monkeypatch):
  monkeypatch.setattr(module, 'tr', lambda s: s)
  c = StockAccObservation(epoch=EPOCH)
  s = feed(c, 0)
  first, second = module.display_lines(status(s), EPOCH, EPOCH)
  assert first == 'ACC active / Stopped' and second == 'Partial stop history'


def test_recorded_res_is_labelled_as_past_not_current_activation(monkeypatch):
  monkeypatch.setattr(module, 'tr', lambda s: s)
  _, s = scenario('res')
  t = s['snapshotMonoTime']
  assert module.display_lines(status(s), t, t) == ('ACC active / Moving', 'Last restart: RES history')


@pytest.mark.parametrize('change', [{'version': 0}, {'enabled': False}, {'sourceEpoch': 0}, {'snapshotMonoTime': EPOCH + 1}])
def test_old_or_future_records_are_not_shown_as_current(change):
  s = feed(StockAccObservation(epoch=EPOCH), 0)
  assert module.display_lines(SimpleNamespace(**(s | {'enabled': True} | change)), EPOCH, EPOCH) is None


def test_channel_expiry_keeps_other_independent_observations(monkeypatch):
  monkeypatch.setattr(module, 'tr', lambda s: s)
  s = feed(StockAccObservation(epoch=EPOCH), 0)
  s['inputMonoTimes'][0] -= 200_000_000
  assert module.display_lines(status(s), EPOCH, EPOCH)[0] == 'ACC unconfirmed / Stopped'


def test_warning_and_vehicle_gates_prevent_draw_calls(monkeypatch):
  monkeypatch.setattr(module.gui_app, 'sunnypilot_ui', lambda: True)
  monkeypatch.setattr(module, 'ui_state', SimpleNamespace(started=True, developer_ui=0))
  calls = []
  monkeypatch.setattr(module.rl, 'draw_rectangle_rounded', lambda *a: calls.append(a))
  r = module.StockAccRenderer()
  r.render(SimpleNamespace(), allowed=False)
  r.render(SimpleNamespace(), allowed=True)
  assert not calls


def test_prompt_bits_remain_independent_and_do_not_become_a_launch_permission(monkeypatch):
  monkeypatch.setattr(module, 'tr', lambda s: s)
  c = StockAccObservation(epoch=EPOCH)
  s = feed(c, 0)
  s['restartPromptRaw'] = [1, 1]
  assert module.display_lines(status(s), EPOCH, EPOCH)[1] == 'Restart prompt candidate (1/1)'
  s['restartPromptRaw'] = [0, 1]
  assert module.display_lines(status(s), EPOCH, EPOCH)[1] == 'Partial stop history'
  s['gasBinary'] = 1
  assert module.display_lines(status(s), EPOCH, EPOCH)[1] == 'Pedal observed'
