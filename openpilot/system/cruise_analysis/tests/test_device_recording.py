"""CAN and optional FlexRay recording after retiring the live cruise observer."""
import signal
import subprocess

from openpilot.cereal import messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.system.manager.process_config import managed_processes
from openpilot.tools.lib.logreader import LogReader


def test_live_cruise_observer_is_unregistered():
  assert 'cruise_analysis' not in managed_processes
  assert 'cruiseAnalysis' not in SERVICE_LIST


def test_mandatory_process_monitoring_remains_active():
  from openpilot.selfdrive.selfdrived.selfdrived import driving_processes_missing

  required = {'pandad', 'controlsd', 'card', 'selfdrived', 'modeld', 'loggerd'}
  assert driving_processes_missing({'mapd'}) == set()
  assert driving_processes_missing(required | {'mapd'}) == required


def test_logger_preserves_raw_events(tmp_path, monkeypatch):
  log_root = tmp_path / 'logs'
  monkeypatch.setenv('PARAMS_ROOT', str(tmp_path / 'params'))
  monkeypatch.setenv('LOG_ROOT', str(log_root))
  monkeypatch.setenv('LOGGERD_TEST', '1')
  monkeypatch.setenv('LOGGERD_SEGMENT_LENGTH', '60')

  transports = {'can': [(1, 0x190, bytes(8))]}
  if 'flexray' in SERVICE_LIST:
    transports['flexray'] = [(src, 0x1f, b'\x04\x01' + bytes(29)) for src in (4, 5, 6)]

  with OpenpilotPrefix():
    pub = messaging.PubMaster(list(transports))
    logger = subprocess.Popen(['openpilot/system/loggerd/loggerd'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
      for transport, frames in transports.items():
        assert pub.wait_for_readers_to_update(transport, timeout=10)
        event = messaging.new_message('can', len(frames))
        event.valid = True
        for index, (src, address, data) in enumerate(frames):
          event.can[index] = {'src': src, 'address': address, 'dat': data}
        pub.send(transport, event)
        assert pub.wait_for_readers_to_update(transport, timeout=5)
    finally:
      logger.send_signal(signal.SIGINT)
      logger.wait(timeout=10)

    assert logger.returncode == 0
    logs = list(log_root.glob('*/rlog.zst'))
    assert logs
    events = [event for log in logs for event in LogReader(str(log))]
    assert all(event.which() != 'cruiseAnalysis' for event in events)
    recorded = [(frame.src, frame.address, bytes(frame.dat))
                for event in events if event.which() == 'can' for frame in event.can]
    assert sorted(recorded) == sorted(frame for batch in transports.values() for frame in batch)
