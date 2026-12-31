"""006e timing/episode regressions using real bridge code and simulated I/O."""
import pytest

from openpilot.selfdrive.car.landrover.tests.test_vehicle_warning import ready as ready, initialize, step
from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW
from openpilot.selfdrive.car.landrover.tests.test_warning_audio import receipt
from openpilot.selfdrive.car.landrover.vehicle_warning import STATUS
from openpilot.selfdrive.car.landrover.warning_audio import ROUTE, LEASE_NS
from openpilot.selfdrive.ui.landrover.warning_audio import VehicleWarningAudio


@pytest.mark.parametrize('during_poll_ns', (2_247_160, 2_915_502, 3_042_628, 2_287_059, 2_545_693))
def test_alert_produced_during_poll_uses_the_clock_after_poll(ready, during_poll_ns):
  f = ready
  initialize(f)
  before = NOW + 300_000_000
  f[-1].clock = lambda: before + during_poll_ns + 1
  def poll(_):
    f[4].logMonoTime['selfdriveState'] = before + during_poll_ns
  f[4].update = poll
  command = step(f, 300_000_000, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning')
  assert command is not None and command.kind == 0x30 and command.audio == 1
  assert f[3][STATUS]['warningReason'] == 'PROPOSAL_ONLY'


def test_real_future_is_still_rejected_and_recovery_does_not_replay_it(ready):
  f = ready
  initialize(f)
  def poll(_):
    f[4].logMonoTime['selfdriveState'] += 3_000_000
  f[4].update = poll
  f[-1].clock = lambda: NOW + 301_000_000
  assert step(f, 300_000_000, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning') is None
  assert f[3][STATUS]['warningReason'] == 'INVALID_OR_STALE'
  f[4].update = lambda _: None
  f[-1].clock = lambda: f[2].logMonoTime['carControl']
  assert step(f, 400_000_000, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning') is None
  assert f[3][STATUS]['warningReason'] == 'CONSUMED_UNTIL_CLEAR'
  step(f, 500_000_000)
  assert step(f, 600_000_000, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning')


def notified(f):
  initialize(f)
  receipt(f)
  # End of the one-shot. An existing sender's neutral guard is preserved.
  for offset in range(350_000_000, 2_550_000_001, 50_000_000):
    command = step(f, offset, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning')
    current_output(f, command, offset)
  assert command is None
  return NOW + 2_550_000_000


def current_output(f, command, offset):
  from opendbc.can.packer import CANPacker
  from opendbc.car.landrover.landrovercan import create_hud_command_defender
  frame = create_hud_command_defender(CANPacker('landrover_defender_2023'), False, False,
                                     (offset // 40_000_000) % 256, 0, 0,
                                     warning_test=command, warning_test_supported=True)
  now = NOW + offset
  f[-1].report_output(command, [frame], now)
  a, data, bus = frame
  f[-1].observe([(now, [(a, data, bus + 128)])], now)
  f[-1].report_output(command, [], now)


def test_confirmed_one_shot_and_currently_playing_are_distinct_receipts(ready):
  now = notified(ready)
  r = ready[3][ROUTE]['receipt']
  assert r['basis'] == 'NOTIFIED_EVENT_ACTIVE_NO_ECU_ACK'
  assert r['txEchoNs'] < now - LEASE_NS
  audio = VehicleWarningAudio(ready[3])
  audio.update('belowSteerSpeed/warning', now, now)
  assert audio.muted(now)
  assert not audio.muted(now + LEASE_NS)
  # An urgent or different alert is never delayed/suppressed by this episode.
  audio.update('fcw/permanent', now + 1, now + 1)
  assert not audio.muted(now + 1)


@pytest.mark.parametrize('loss', ('clear', 'invalid', 'disabled', 'offroad', 'epoch'))
def test_notification_history_cannot_cross_a_clear_or_invalid_context(ready, loss):
  now = notified(ready)
  offset = now - NOW + 150_000_000
  if loss == 'clear':
    step(ready, offset)
  else:
    if loss == 'invalid':
      ready[4].valid = False
    elif loss == 'disabled':
      ready[3]['DefenderVehicleHandsWarningEnabled'] = False
    elif loss == 'offroad':
      ready[3]['IsOffroad'] = True
    elif loss == 'epoch':
      ready[-1].profile = None
    step(ready, offset, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning')
  assert ready[-1].notified_low is None
  ready[-1].report_output(None, [], NOW + offset)
  audio = VehicleWarningAudio(ready[3])
  audio.update('belowSteerSpeed/warning', NOW + offset, now + LEASE_NS)
  assert not audio.muted(now + LEASE_NS)


def test_higher_alert_does_not_rearm_the_continuous_low_speed_one_shot(ready):
  now = notified(ready)
  step(ready, now - NOW + 150_000_000, events=('belowSteerSpeed',), alert='steerUnavailable/immediateDisable')
  assert ready[-1].audio_context is None
  offset = now - NOW + 300_000_000
  step(ready, offset, events=('belowSteerSpeed',), alert='steerUnavailable/immediateDisable')
  current_output(ready, None, offset)
  offset = now - NOW + 400_000_000
  assert step(ready, offset, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning') is None
  ready[-1].report_output(None, [], NOW + offset)
  audio = VehicleWarningAudio(ready[3])
  audio.update('belowSteerSpeed/warning', NOW + offset, NOW + offset)
  assert audio.muted(NOW + offset)


def test_already_active_warning_at_controller_start_has_no_notification_receipt(ready):
  # Recovery suppression is not proof that the vehicle already notified anyone.
  for offset in (0, 300_000_000, 2_550_000_000):
    assert step(ready, offset, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning') is None
    ready[-1].report_output(None, [], NOW + offset)
  assert ready[-1].notified_low is None and ROUTE not in ready[3]


def test_audio_decision_diagnostics_coalesce_without_touching_callback_io():
  from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningAudioDiagnostics
  rows = []
  d = WarningAudioDiagnostics(logger=lambda name, **kw: rows.append((name, kw)))
  for index in range(1000):
    d.observe('FALLBACK' if index % 2 else 'NOTIFIED', 'belowSteerSpeed/warning', NOW + index)
  assert len(rows) == 1 and d.changes == 1000
  assert d.first is not None and d.latest is not None
  d.observe('FALLBACK', 'OTHER', NOW + 5_000_000_000)
  assert len(rows) == 2 and d.first is None and d.latest is None
  assert rows[-1][1]['basis'] == 'PUBLISHED_SOUND_FIELD_NOT_SPEAKER_ACK'
