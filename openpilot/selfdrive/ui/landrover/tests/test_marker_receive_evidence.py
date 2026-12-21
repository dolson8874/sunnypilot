"""Receive diagnostics are bounded witnesses, never target authorization."""
from unittest.mock import patch

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.landrover.marker_receiver import OrderedReceiver, poll_motion
from openpilot.selfdrive.ui.landrover.marker_scan_diagnostics import ReceiveLineage, panda_receive_health
from opendbc.car.landrover.radar_interface import SCAN_TIMEOUT_NS
from openpilot.selfdrive.ui.landrover.radar_motion import MotionEstimator
from openpilot.selfdrive.ui.landrover.tests.test_marker_scan_diagnostics import update
from openpilot.selfdrive.ui.landrover.tests.test_radar_motion import inputs, NOW
from openpilot.selfdrive.ui.tests.test_defender_radar_lifecycle import START, SLOT


def test_current_generation_retains_its_exact_loss_after_short_history_rotates():
  core = OrderedReceiver(epoch=(7, START))
  missing = core.decoder.decoder.layout.slots[29][4]
  for i in range(10):
    now = update(core, i, omit=missing if i == 4 else None)
    if i == 9:
      snap = core.snapshot(now)
      report = core.receive_lineage.report(snap, (SLOT, SLOT, None))
      assert len(report['generations']) == len(report['losses']) == 1
      assert report['generations'][0][1] == snap[7][SLOT].generation
      loss = report['losses'][0]
      assert loss['reason'] == 'MISSING_MEMBERS'
      assert loss['missing'] == (('RadarSlot_29_M4', 29, 4),)
      assert loss['sequence'] not in [row['sequence'] for row in core.decoder.decoder.results]
  assert len(core.receive_lineage.origins) <= 40
  assert core.qualification()['count'] == 2
  # A different current generation cannot borrow the earlier loss witness.
  changed = list(core.snapshot(now))
  changed[7] = tuple(l._replace(generation=l.generation+1) if l.slot == SLOT else l for l in changed[7])
  assert not core.receive_lineage.report(changed, (SLOT,))['generations']


def test_optional_panda_health_uses_only_the_reported_bus_and_no_device_identity():
  message = messaging.new_message('pandaStates', 1)
  p = message.pandaStates[0]
  p.rxBufferOverflow, p.spiErrorCount = 3, 4
  p.canState1.totalRxLostCnt, p.canState1.totalRxCnt, p.canState1.totalErrorCnt = 5, 60, 7
  p.canState0.totalRxLostCnt = 999
  class SM(dict):
    logMonoTime = {'pandaStates': NOW}
    valid = {'pandaStates': True}
    alive = {'pandaStates': True}
  sm = SM(pandaStates=message.pandaStates)
  report = panda_receive_health(sm, NOW+1)
  assert report['state'] == 'OBSERVED' and report['panda_index'] == 0 and report['bus'] == 1
  assert (report['rx_overflow'],report['spi_errors'],report['rx_lost'],report['rx_count'],report['errors']) == (3,4,5,60,7)
  assert 'serial' not in str(report)
  sm.alive = {'pandaStates': False}
  assert panda_receive_health(sm,NOW+1)['state'] == 'FUTURE_OR_NOT_ALIVE'
  assert 'rx_lost' not in panda_receive_health(sm,NOW+1)
  sm.valid = {'pandaStates': False}
  assert panda_receive_health(sm,NOW+1)['state'] == 'INVALID_OR_MISSING'


def test_missing_or_broken_optional_health_cannot_invalidate_motion():
  sm = inputs()
  sm.update = lambda _: None
  with patch('openpilot.selfdrive.ui.landrover.marker_receiver.time.monotonic_ns',return_value=NOW):
    motion, report = poll_motion(sm, MotionEstimator(), {})
  assert motion.reason is None and report['source_health']['state'] == 'UNKNOWN'
  with patch('openpilot.selfdrive.ui.landrover.marker_receiver.time.monotonic_ns',return_value=NOW), \
       patch('openpilot.selfdrive.ui.landrover.marker_receiver.panda_receive_health',side_effect=ValueError('mock')):
    next_motion, report = poll_motion(sm, MotionEstimator(), {})
  assert next_motion == motion and report['source_health']['state'] == 'HEALTH_OBSERVER_ERROR'


def test_generation_diagnostic_cannot_associate_an_old_or_future_fault():
  core = OrderedReceiver(epoch=(7,START))
  missing = core.decoder.decoder.layout.slots[29][4]
  for i in range(7):
    now = update(core,i,omit=missing if i==4 else None)
  snap=list(core.snapshot(now))
  snap[7]=tuple(l._replace(boundary_reason='PUBLICATION_CONTINUITY_LOST') for l in snap[7])
  for stamp in (snap[3].start_ns-SCAN_TIMEOUT_NS-1,snap[3].start_ns+1):
    lineage=ReceiveLineage()
    lineage.observe(snap,{**core.decoder.decoder.last_loss,'observed_ns':stamp})
    assert not lineage.origins


def test_runtime_header_fingerprints_the_reused_observation_and_paint_helpers():
  import hashlib
  from pathlib import Path
  from openpilot.selfdrive.ui.landrover.marker_journal import source_metadata
  root=Path(__file__).resolve().parents[5]
  metadata=source_metadata()
  for name in ('marker_observation.py','marker_paint.py'):
    path='openpilot/selfdrive/ui/landrover/'+name
    assert metadata['runtime_file_sha256'][path] == hashlib.sha256((root/path).read_bytes()).hexdigest()
