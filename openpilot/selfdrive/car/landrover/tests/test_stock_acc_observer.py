import threading
import time
from types import SimpleNamespace

import pytest

from openpilot.common.prefix import OpenpilotPrefix
from openpilot.cereal import messaging
from openpilot.selfdrive.car.landrover.stock_acc_observer import StockAccReceiver, stock_acc_supported, QUEUE_SIZE
from opendbc.car.structs import car
from opendbc.car.landrover.values import CAR
from opendbc.car.landrover.stock_acc_observation import StockAccObservation
from opendbc.car.landrover.tests.test_stock_acc_observation import packet


def params(fingerprint=CAR.LANDROVER_DEFENDER_2023):
  cp = car.CarParams.new_message(carFingerprint=fingerprint)
  return SimpleNamespace(get=lambda key: cp.to_bytes() if key == 'CarParams' else None)


def wait_for(predicate, timeout=3.):
  until = time.monotonic() + timeout
  while not predicate() and time.monotonic() < until:
    time.sleep(.01)
  assert predicate()


@pytest.mark.parametrize('raw', [None, b'', 1, -1, b'broken'])
def test_current_vehicle_guard_rejects_absent_or_damaged_data(raw):
  assert not stock_acc_supported(SimpleNamespace(get=lambda key: raw))


def test_guard_never_uses_selected_or_persistent_history():
  assert stock_acc_supported(params())
  assert not stock_acc_supported(params('unknown'))
  calls = []
  p = params()
  assert not stock_acc_supported(SimpleNamespace(get=lambda key: calls.append(key) or (None if key == 'CarParams' else p.get('CarParams'))))
  assert calls == ['CarParams']


def test_native_queue_is_bounded_and_old_capture_generation_cannot_resume(monkeypatch):
  monkeypatch.setattr(threading.Thread, 'start', lambda self: None)
  receiver = StockAccReceiver()
  receiver._native_addresses = StockAccObservation().native_addresses
  frames = [{'address': 50, 'src': 4, 'dat': bytes(31)}]
  for _ in range(QUEUE_SIZE + 1):
    receiver.submit_flexray(frames, 1)
  assert receiver._queue.qsize() == QUEUE_SIZE and receiver._drops == 1 and receiver._reset.is_set()
  assert all(receiver._queue.get_nowait()[3] != receiver._generation for _ in range(QUEUE_SIZE))
  receiver.submit_flexray(frames, 2)
  assert receiver._queue.get_nowait()[3] == receiver._generation


def test_snapshot_never_backdates_a_future_worker_snapshot(monkeypatch):
  monkeypatch.setattr(threading.Thread, 'start', lambda self: None)
  r = StockAccReceiver()
  r._previous = {'version': 1, 'enabled': True, 'snapshotMonoTime': 100, 'validMask': 7}
  r._latest = {'version': 1, 'enabled': True, 'snapshotMonoTime': 200, 'validMask': 255}
  assert r.snapshot(150)['snapshotMonoTime'] == 100 and r.snapshot(150)['validMask'] == 7
  assert r.snapshot(200)['snapshotMonoTime'] == 200
  assert r.snapshot(300_000_200)['validMask'] == 0


def test_real_private_ipc_and_native_queue_share_only_read_only_observations():
  with OpenpilotPrefix():
    pm = messaging.PubMaster(['can'])
    r = StockAccReceiver(params())
    core = StockAccObservation()
    try:
      wait_for(lambda: r.snapshot(time.monotonic_ns()).get('enabled'))
      # Actual IPC is private to this test prefix. No Panda/USB/vehicle sender.
      for i in range(45):
        moving = i < 6 or i >= 35
        values = [(1, 0, 1, 0, 3), (100, 100) if moving else (0, 0), (100, 100) if moving else (0, 0),
                  (0,), (0,), (0,), (0,), (4 if 12 <= i < 16 else 0,), (1, 0, 1, 1), (0, 0)]
        frames = [packet(core, role, i, v) for role, v in enumerate(values)]
        native = [{'address': a, 'dat': d, 'src': s} for a, d, s in frames if s in (4, 6)]
        data = [f for f in frames if f[2] not in (4, 6)]
        event = messaging.new_message('can', len(data))
        event.valid = True
        event.can = [{'address': a, 'dat': d, 'src': s} for a, d, s in data]
        pm.send('can', event)
        r.submit_flexray(native, time.monotonic_ns())
        time.sleep(.02)
      wait_for(lambda: r.snapshot(time.monotonic_ns()).get('departureKind') == 'resHistory')
      s = r.snapshot(time.monotonic_ns())
      assert s['departureHistoryComplete'] and s['queueDrops'] == 0 and not s['receiverError']
      assert s['accState'] == 'active' and s['motionState'] == 'moving'
    finally:
      r.close()
    assert not r._thread.is_alive() and not r.snapshot(time.monotonic_ns())['enabled']


def test_optional_worker_failure_is_reported_and_stops_cleanly(monkeypatch):
  import opendbc.car.landrover.stock_acc_observation as module
  monkeypatch.setattr(module, 'StockAccObservation', lambda **kw: (_ for _ in ()).throw(ValueError('injected')))
  with OpenpilotPrefix():
    r = StockAccReceiver(params())
    wait_for(lambda: r.snapshot(time.monotonic_ns()).get('receiverError') == 'OBSERVER_ERROR')
    assert not r.snapshot(time.monotonic_ns())['enabled']
    r.close()
    assert not r._thread.is_alive()


def test_physical_can_cannot_impersonate_native_sources_and_backlog_is_explicit():
  from opendbc.car.landrover.stock_acc_observation import BUTTON
  with OpenpilotPrefix():
    pm = messaging.PubMaster(['can'])
    r = StockAccReceiver(params())
    core = StockAccObservation()
    try:
      wait_for(lambda: r.snapshot(time.monotonic_ns()).get('enabled'))
      time.sleep(.05)
      address, data, source = packet(core, BUTTON, 0, (4,))
      event = messaging.new_message('can', 1)
      event.valid = True
      event.can = [{'address': address, 'dat': data, 'src': source}]
      pm.send('can', event)
      time.sleep(.05)
      assert not r.snapshot(time.monotonic_ns())['validMask'] & (1 << BUTTON)
      # Delayed physical input is excluded with an explicit observer drop;
      # this does not change the original 'can' stream or SPI collection.
      delayed = messaging.new_message('can', 1)
      delayed.valid = True
      delayed.can = [{'address': address, 'dat': data, 'src': source}]
      delayed.logMonoTime = time.monotonic_ns() - 300_000_000
      pm.send('can', delayed)
      wait_for(lambda: r.snapshot(time.monotonic_ns()).get('queueDrops', 0) == 1)
      assert r.snapshot(time.monotonic_ns())['validMask'] == 0
    finally:
      r.close()
