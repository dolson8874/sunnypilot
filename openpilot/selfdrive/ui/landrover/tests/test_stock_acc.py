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


def test_current_pedal_and_prompt_do_not_overwrite_the_history_line(monkeypatch):
  monkeypatch.setattr(module, 'tr', lambda s: s)
  c = StockAccObservation(epoch=EPOCH)
  s = feed(c, 0)
  s['restartPromptRaw'] = [1, 1]
  assert module.display_lines(status(s), EPOCH, EPOCH)[1] == 'Partial stop history'
  s['restartPromptRaw'] = [0, 1]
  assert module.display_lines(status(s), EPOCH, EPOCH)[1] == 'Partial stop history'
  s['gasBinary'] = 1
  s['brakeBinary'] = True
  assert module.display_lines(status(s), EPOCH, EPOCH)[1] == 'Partial stop history'


def test_display_option_changes_only_drawing_and_larger_text_keeps_warning_expiry(monkeypatch):
  from opendbc.car.landrover.values import CAR
  from openpilot.selfdrive.car.landrover.tests.test_warning_test import Store
  values = Store({module.DISPLAY_PARAM: False})
  now = [1.]
  c = StockAccObservation(epoch=EPOCH)
  data = feed(c, 0)
  snapshot = status(data)
  class SM(dict):
    valid = {'carParams': True, 'flexrayStatus': True}
    recv_frame = {'carParams': 10, 'flexrayStatus': 10}
    logMonoTime = {'flexrayStatus': EPOCH}
  sm = SM(carParams=SimpleNamespace(carFingerprint=CAR.LANDROVER_DEFENDER_2023),
          flexrayStatus=SimpleNamespace(stockAccObservation=snapshot))
  monkeypatch.setattr(module, 'ui_state', SimpleNamespace(started=True, developer_ui=1, started_frame=0, sm=sm))
  monkeypatch.setattr(module.gui_app, 'sunnypilot_ui', lambda: True)
  monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])
  monkeypatch.setattr(module.time, 'monotonic_ns', lambda: EPOCH)
  boxes, labels = [], []
  monkeypatch.setattr(module.rl, 'draw_rectangle_rounded', lambda rect, *args: boxes.append(rect))
  monkeypatch.setattr(module, 'gui_label', lambda rect, text, size, *a, **k: labels.append((rect, text, size)))
  r = module.StockAccRenderer(values)
  rect = module.rl.Rectangle(0, 0, 1000, 540)
  r.render(rect)
  assert not labels and not boxes
  values[module.DISPLAY_PARAM] = True
  now[0] += .6
  r.render(rect)
  assert len(labels) == 2 and [item[2] for item in labels] == [26, 26]
  assert boxes[0].height == 71 and boxes[0].width <= rect.width
  assert labels[0][0].y + labels[0][0].height <= labels[1][0].y
  assert labels[1][0].y + labels[1][0].height <= boxes[0].y + boxes[0].height
  labels.clear()
  r.render(rect, allowed=False)
  assert not labels
  sm['carParams'].carFingerprint = CAR.RANGEROVER_VOGUE_2017
  r.render(rect)
  assert not labels
  sm['carParams'].carFingerprint = CAR.LANDROVER_DEFENDER_2023
  monkeypatch.setattr(module.time, 'monotonic_ns', lambda: EPOCH + 300_000_000)
  r.render(rect)
  assert not labels
  assert c.snapshot(EPOCH) == data  # Renderer did not advance observation/control state.


def test_only_labelled_past_departure_gets_reading_time_and_repeated_draws_do_not_extend_it(monkeypatch):
  monkeypatch.setattr(module, 'tr', lambda s: s)
  _, data = scenario('res')
  now = data['snapshotMonoTime']
  text = module.StockAccText()

  def current(offset=0, **changes):
    stamp = now + offset
    sample = dict(data, snapshotMonoTime=stamp,
                  inputMonoTimes=[stamp if data['validMask'] & (1 << i) else 0
                                  for i in range(len(data['inputMonoTimes']))])
    sample.update(changes)
    return status(sample), stamp

  sample, stamp = current()
  assert text.update(sample, stamp, stamp)[1] == 'Last restart: RES history'
  deadline = text.until
  for offset in range(100_000_000, 2_000_000_000, 100_000_000):
    sample, stamp = current(offset, historyState='tracking', historyInputMask=0, historyComplete=True)
    assert text.update(sample, stamp, stamp)[1] == 'Last restart: RES history'
    assert text.until == deadline
  sample, stamp = current(2_000_000_000, historyState='tracking', historyInputMask=0, historyComplete=True)
  assert text.update(sample, stamp, stamp)[1] == 'Recording stop inputs'


@pytest.mark.parametrize('change', ['expiry', 'channel', 'invalid_history', 'epoch', 'clock'])
def test_readability_never_hides_expiry_invalidated_history_epoch_or_clock_change(monkeypatch, change):
  monkeypatch.setattr(module, 'tr', lambda s: s)
  _, data = scenario('res')
  now = data['snapshotMonoTime']
  text = module.StockAccText()
  assert text.update(status(data), now, now)[1] == 'Last restart: RES history'
  sample = dict(data)
  if change == 'expiry':
    assert text.update(status(sample), now + 300_000_000, now) is None
  elif change == 'channel':
    sample['validMask'] &= ~(1 << module.HUD)
    assert text.update(status(sample), now, now)[1] == 'Waiting for current ACC data'
  elif change == 'invalid_history':
    sample['departureKind'] = 'unknown'
    assert text.update(status(sample), now, now)[1] == 'Restart history unconfirmed'
  else:
    sample.update(historyState='tracking', historyInputMask=0, historyComplete=True)
    if change == 'epoch':
      sample['sourceEpoch'] += 1
    else:
      now -= 1
      sample['snapshotMonoTime'] = now
      sample['inputMonoTimes'] = [now if sample['validMask'] & (1 << i) else 0
                                 for i in range(len(sample['inputMonoTimes']))]
    assert text.update(status(sample), now, now)[1] == 'Recording stop inputs'
