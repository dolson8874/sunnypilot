"""Expired low-speed notice admission; actual host code, memory-only inputs."""
from types import SimpleNamespace as NS

import pytest

from opendbc.car.landrover.adas_hold import HoldInputs
from opendbc.car.landrover.warning_runtime_can import BUILD13, BUILD15
from openpilot.selfdrive.car.landrover.tests.test_vehicle_warning import ready as ready, request
from openpilot.selfdrive.car.landrover.tests.test_vehicle_adas_hold import tick, inputs
from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW
from openpilot.selfdrive.car.landrover.vehicle_warning import STATUS


def finished(f, *, identity=BUILD13, held=False):
  for ms in (0, 200, 410):
    assert tick(f, ms, identity=identity) is None
  assert tick(f, 500, warning=True, identity=identity).kind == 0x30
  assert tick(f, 980, warning=True, identity=identity).kind == 0x30
  assert tick(f, 1000, warning=True, down=held, identity=identity).kind == 0x30
  assert tick(f, 2490, warning=True, down=held, identity=identity).kind == 0x30
  for ms in (2500, 2600, 2700, 2910):
    assert tick(f, ms, warning=True, down=held, identity=identity) is None


@pytest.mark.parametrize('identity', [BUILD13, BUILD15])
@pytest.mark.parametrize('lateral', [False, True])
def test_completed_notice_allows_a_fresh_press_without_changing_lkas(ready, identity, lateral):
  ready[2]['carControl'].latActive = lateral
  ready[2]['pandaStates'][0].controlsAllowedLateral = lateral
  finished(ready, identity=identity)
  assert ready[3][STATUS]['adasReason'] == 'ADAS_WAIT_RELEASE_PRESS'
  command = tick(ready, 2950, down=True, warning=True, identity=identity)
  assert command.kind == 0x40 and command.hold
  assert ready[3][STATUS]['adasButtonPressCount'] == 1
  assert ready[3][STATUS]['adasAcceptedPressNs'] == NOW + 2_950_000_000
  assert ready[3][STATUS]['adasButtonPressNs'] == ready[3][STATUS]['adasAcceptedPressNs']
  for ms in range(2990, 5800, 40):
    assert tick(ready, ms, warning=True, identity=identity) == command
  assert ready[2]['carControl'].latActive == lateral
  assert ready[2]['pandaStates'][0].controlsAllowedLateral == lateral


@pytest.mark.parametrize('identity', [BUILD13, BUILD15])
def test_press_during_warning_is_recorded_but_never_queued_for_later(ready, identity):
  finished(ready, identity=identity, held=True)
  assert ready[3][STATUS]['adasButtonPressCount'] == 1
  assert ready[3][STATUS]['adasAcceptedPressNs'] is None
  for ms in (2950, 2990):
    assert tick(ready, ms, down=True, warning=True, identity=identity) is None
  assert tick(ready, 3030, warning=True, identity=identity) is None
  assert tick(ready, 3070, down=True, warning=True, identity=identity).kind == 0x40
  assert ready[3][STATUS]['adasButtonPressCount'] == 2
  assert ready[3][STATUS]['adasAcceptedPressNs'] == NOW + 3_070_000_000


@pytest.mark.parametrize('alert', ['fcw/permanent', 'driverUnresponsive2/permanent', 'steerUnavailable/immediateDisable',
                                 'resumeRequired/warning'])
def test_other_selected_alerts_still_preempt(ready, alert):
  finished(ready)
  assert tick(ready, 2950, down=True, warning=True, alert=alert) is None
  status = ready[3][STATUS]
  assert not status['adasArmed'] and not status['adasEligible']
  assert status['adasReason'] == 'WARNING_OR_SOURCE_PREEMPTED'
  assert status['adasInputReason'] == 'READY'


@pytest.mark.parametrize('flag', ['warning', 'noEntry', 'userDisable', 'softDisable', 'immediateDisable', 'known_fcw'])
def test_unselected_warning_or_disable_event_cannot_hide_behind_low_notice(ready, flag):
  finished(ready)
  extra = NS(name='fcw') if flag == 'known_fcw' else NS(name='otherEvent', **{flag: True})
  events = [NS(name='belowSteerSpeed'), extra]
  assert tick(ready, 2950, down=True, warning=True, events=events) is None
  assert ready[3][STATUS]['adasReason'] == 'WARNING_OR_SOURCE_PREEMPTED'
  assert ready[3][STATUS]['adasInputReason'] == 'READY'


@pytest.mark.parametrize('flag', ['noEntry', 'userDisable', 'softDisable', 'immediateDisable'])
def test_low_notice_name_never_overrides_a_disable_flag(ready, flag):
  finished(ready)
  events = [NS(name='belowSteerSpeed', **{flag: True})]
  assert tick(ready, 2950, down=True, warning=True, events=events) is None
  assert not ready[3][STATUS]['adasArmed']


@pytest.mark.parametrize('loss', ['source', 'brake', 'gas', 'moving', 'acc_off', 'long', 'rx', 'heartbeat'])
def test_low_notice_exception_keeps_input_and_permission_withdrawal(ready, loss):
  finished(ready)
  command = tick(ready, 2950, down=True, warning=True)
  assert command.kind == 0x40
  frames = None
  if loss == 'source':
    ready[4].valid = False
  elif loss == 'brake':
    frames = inputs(True, brake=1)
  elif loss == 'gas':
    frames = inputs(True, gas=1)
  elif loss == 'moving':
    frames = inputs(True, wheel=1)
  elif loss == 'acc_off':
    ready[1].cruiseState.enabled = False
  elif loss == 'long':
    ready[2]['carControl'].longActive = True
  elif loss == 'rx':
    ready[2]['pandaStates'][0].safetyRxChecksInvalid = True
  elif loss == 'heartbeat':
    ready[2]['pandaStates'][0].heartbeatLost = True
  # tick establishes current stock ACC; use raw state after its setup for OFF.
  if loss == 'acc_off':
    from opendbc.car.structs import car
    ready[1].cruiseState.enabled = False
    ready[1].gearShifter = car.CarState.GearShifter.drive
    now = NOW + 3_000_000_000
    ready[2].logMonoTime = {'pandaStates': now, 'carControl': now, 'onroadEvents': now}
    ready[2]['onroadEvents'] = [NS(name='belowSteerSpeed')]
    ready[4].logMonoTime = {'selfdriveState': now}
    ready[-1].observe([(now, inputs(True))], now)
    result = ready[-1].update(ready[0], ready[1], ready[2], now, identity=BUILD13, identity_stamp=now, controller_ready=True)
  else:
    result = tick(ready, 3000, down=True, warning=True, frames=frames)
  assert result is None
  assert not ready[3][STATUS]['adasArmed'] and not ready[3][STATUS]['adasEligible']


@pytest.mark.parametrize('loss', ['startup', 'source_recovery', 'identity_recovery'])
def test_suppressed_old_low_notice_is_not_claimed_as_a_completed_pulse(ready, loss):
  if loss != 'startup':
    finished(ready)
    if loss == 'source_recovery':
      ready[4].valid = False
      assert tick(ready, 2950, warning=True) is None
      ready[4].valid = True
    else:
      ready[-1].profile = None
  for ms in (3000, 3400, 3800):
    assert tick(ready, ms, warning=True) is None
  assert tick(ready, 3850, down=True, warning=True) is None
  assert not ready[3][STATUS]['adasArmed']


def test_manual_trials_do_not_inherit_the_low_notice_exception(ready):
  finished(ready)
  request(ready, 2_950_000_000)
  assert tick(ready, 2950, warning=True, menu=True) is None
  assert ready[-1].manual is None


def test_read_only_button_history_has_no_executable_edge_when_not_armed():
  h = HoldInputs(NOW)
  for ms, down in [(0, False), (40, True), (80, True)]:
    now = NOW + ms * 1_000_000
    for addr, data, bus in inputs(down):
      h.observe(addr, bus, data, now, now)
  assert h.button_press_count == 1 and h.button_press_ns == NOW + 40_000_000
  assert h.take_edge(NOW + 80_000_000) is None and h.arm_after is None
  h.cancel()
  assert h.button_press_count == 1  # History is not queued permission.


@pytest.mark.parametrize('bad', ['crc', 'length', 'gap', 'future', 'old', 'same_stamp', 'initial_held'])
def test_history_does_not_invent_a_press_from_invalid_or_discontinuous_input(bad):
  h = HoldInputs(NOW)
  addr, data, bus = inputs(False)[-1]
  if bad != 'initial_held':
    h.observe(addr, bus, data, NOW, NOW)
  addr, data, bus = inputs(True)[-1]
  stamp, now = NOW + 40_000_000, NOW + 40_000_000
  if bad == 'crc':
    data = bytes([data[0] ^ 1]) + data[1:]
  elif bad == 'length':
    data = data[:-1]
  elif bad == 'gap':
    stamp = now = NOW + 200_000_000
  elif bad == 'future':
    stamp += 1
  elif bad == 'old':
    now += 200_000_000
  elif bad == 'same_stamp':
    stamp = NOW
  h.observe(addr, bus, data, stamp, now)
  assert h.button_press_count == 0 and h.button_press_ns is None
  assert h.take_edge(now) is None


def test_button_provenance_coalesces_at_the_existing_five_second_rate():
  from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningStateDiagnostics
  reports = []
  d = WarningStateDiagnostics(logger=lambda name, **fields: reports.append(fields))
  status = {'reason': 'IDLE', 'eligibilityReason': 'READY', 'pandaFaults': [], 'warningReason': 'CONSUMED_UNTIL_CLEAR',
            'kind': None, 'token': None, 'eligible': False, 'adasReason': 'WARNING_OR_SOURCE_PREEMPTED', 'adasInputReason': 'READY',
            'adasButtonPressNs': None, 'adasButtonPressCount': 0, 'adasAcceptedPressNs': None}
  d.observe(status, NOW)
  for index in range(1, 1001):
    status.update(adasButtonPressNs=NOW + index, adasButtonPressCount=index)
    d.observe(status, NOW + index)
  assert len(reports) == 1 and d.transitions == 1001
  d.observe(status, NOW + d.INTERVAL_NS)
  assert len(reports) == 2 and reports[-1]['coalesced'] == 999
  first, last = reports[-1]['first'], reports[-1]['latest']
  assert first['adasButtonPressCount'] == 1 and last['adasButtonPressCount'] == 1000
  assert last['adasButtonPressNs'] == NOW + 1000 and last['adasAcceptedPressNs'] is None
  assert last['adasReason'] == 'WARNING_OR_SOURCE_PREEMPTED' and last['adasInputReason'] == 'READY'
  assert reports[-1]['completion'] == 'HOST_STATE_NOT_ECU_ACK'
