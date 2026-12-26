from types import SimpleNamespace

from openpilot.cereal import messaging
from openpilot.system.flexray_logd.status import CaptureStatus
from opendbc.car.landrover.stock_acc_observation import StockAccObservation
from opendbc.car.landrover.tests.test_stock_acc_observation import feed, EPOCH


def test_existing_publisher_records_one_frozen_snapshot_with_a_bounded_heartbeat():
  clock = [EPOCH / 1e9]
  sent, resets, native = [], [], []
  core = StockAccObservation(epoch=EPOCH)
  data = feed(core, 0) | {'enabled': True}
  observer = SimpleNamespace(snapshot=lambda now: data, invalidate_native=resets.append,
                             submit_flexray=lambda frames, stamp: native.append((frames, stamp)))
  tracker = CaptureStatus(SimpleNamespace(send=lambda name, m: sent.append((name, m.to_bytes()))),
                          clock=lambda: clock[0], stock_acc=observer)
  tracker.starting(7)
  tracker.observe_frames([])
  assert resets == ['CAPTURE_STARTING'] and len(native) == 1
  for _ in range(30):
    clock[0] += .01
    tracker.publish()
  assert 2 <= len(sent) <= 4
  with messaging.log.Event.from_bytes(sent[-1][1]) as event:
    s = event.flexrayStatus.stockAccObservation
    assert s.accState == 'active' and s.motionState == 'stopped'
    assert s.sourceEpoch == EPOCH and list(s.wheelRaw) == [0] * 4
    assert list(s.inputMonoTimes) == data['inputMonoTimes']
  tracker.retrying('injected')
  assert resets[-1] == 'CAPTURE_RETRYING'
  assert {name for name, _ in sent} == {'flexrayStatus'}


def test_failed_optional_receiver_does_not_change_capture_counts_or_warning():
  observer = SimpleNamespace(snapshot=lambda now: {'version': 1, 'enabled': False, 'receiverError': 'OBSERVER_ERROR'},
                             invalidate_native=lambda reason: None, submit_flexray=lambda *a: None)
  sent = []
  t = CaptureStatus(SimpleNamespace(send=lambda name, m: sent.append(m.to_bytes())), stock_acc=observer)
  t.starting(7)
  frames = [{'src': 6}]
  t.received(frames)
  t.publish(force=True)
  assert t.snapshot()['src6Frames'] == 1 and t.snapshot()['state'] == 'receiving'
  with messaging.log.Event.from_bytes(sent[-1]) as event:
    assert not event.flexrayStatus.stockAccObservation.enabled
    assert event.flexrayStatus.stockAccObservation.receiverError == 'OBSERVER_ERROR'
