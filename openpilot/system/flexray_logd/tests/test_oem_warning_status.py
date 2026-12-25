from types import SimpleNamespace
from unittest.mock import Mock

from openpilot.cereal import messaging
from openpilot.system.flexray_logd.status import CaptureStatus
from opendbc.car.landrover.tests.test_oem_warning import frame


def setup():
  clock = [10.]
  sent = []
  tracker = CaptureStatus(SimpleNamespace(send=lambda service, message: sent.append((service, message.to_bytes()))),
                          clock=lambda: clock[0])
  tracker.starting(123)
  return tracker, clock, sent


def test_observation_publish_roundtrip_expiry_and_no_new_publisher():
  t, clock, sent = setup()
  frames = [{'address': t.warning.address, 'src': 6, 'dat': frame()}]
  t.observe_frames(frames)
  t.received(frames)
  clock[0] += .11
  t.publish()
  with messaging.log.Event.from_bytes(sent[-1][1]) as event:
    w = event.flexrayStatus.oemSteeringWarning
    assert event.which() == 'flexrayStatus' and w.version == 1 and w.valid and w.requested
    assert w.observedMonoTime == 10_000_000_000 and w.sourceEpoch == 10_000_000_000
  clock[0] += .11
  t.publish()
  with messaging.log.Event.from_bytes(sent[-1][1]) as event:
    assert not event.flexrayStatus.oemSteeringWarning.valid
  assert all(name == 'flexrayStatus' for name, _ in sent)


def test_stopping_and_restarting_never_reuse_old_warning():
  t, clock, sent = setup()
  frames = [{'address': t.warning.address, 'src': 6, 'dat': frame()}]
  t.observe_frames(frames)
  t.received(frames)
  assert t.snapshot()['oemSteeringWarning']['valid']
  t.retrying('disconnect')
  assert not t.snapshot()['oemSteeringWarning']['valid']
  clock[0] += 1
  t.starting(124)
  assert t.snapshot()['oemSteeringWarning']['sourceEpoch'] == 11_000_000_000
  assert not t.snapshot()['oemSteeringWarning']['valid']


def test_optional_observer_error_preserves_capture_and_raw_counts():
  t, clock, sent = setup()
  t.warning.receive = Mock(side_effect=RuntimeError('injected'))
  frames = [{'address': t.warning.address, 'src': 6, 'dat': frame()}]
  t.observe_frames(frames)
  t.received(frames)
  snapshot = t.snapshot()
  assert snapshot['src6Frames'] == 1 and snapshot['state'] == 'receiving'
  assert not snapshot['oemSteeringWarning']['valid'] and snapshot['oemSteeringWarning']['reason'] == 'OBSERVER_ERROR'
  t.publish(force=True)


def test_missing_optional_submodule_never_stops_capture_or_ui_import():
  import os
  import subprocess
  import sys
  script = """
import sys
from types import SimpleNamespace
sys.modules['opendbc.car.landrover.oem_warning'] = None
from openpilot.system.flexray_logd.status import CaptureStatus
from openpilot.selfdrive.ui.landrover.oem_warning import warning_active
tracker = CaptureStatus(SimpleNamespace(send=lambda *a: None), clock=lambda: 10.)
tracker.starting(123)
tracker.received([{'src': 6}])
result = tracker.snapshot()
assert result['state'] == 'receiving' and result['src6Frames'] == 1
assert result['oemSteeringWarning']['reason'] == 'DBC_UNAVAILABLE'
assert not warning_active(None, 10, 10)
tracker.publish(force=True)
"""
  result = subprocess.run([sys.executable, '-c', script], capture_output=True, text=True, env=os.environ, timeout=15)
  assert result.returncode == 0, result.stderr
