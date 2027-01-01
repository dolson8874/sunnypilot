"""Vehicle-primary routing before the first PCM buffer; no hardware I/O."""
from copy import deepcopy
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np
import pytest

from opendbc.can.packer import CANPacker
from opendbc.car.landrover.landrovercan import create_hud_command_defender
from opendbc.car.landrover.warning_runtime_can import BUILD13, BUILD15
from openpilot.cereal import log
from openpilot.selfdrive.car.landrover.tests.test_vehicle_warning import ready as ready, step
from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW, Store
from openpilot.selfdrive.car.landrover.warning_audio import AudioRoutePublisher, ROUTE, ENABLED
from openpilot.selfdrive.car.landrover.published_warning_audio import DefenderPublishedAudio
from opendbc.car.landrover.values import CAR
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningAudioDiagnostics
from openpilot.selfdrive.ui.landrover.warning_audio import VehicleWarningAudio
from openpilot.selfdrive.ui.soundd import Soundd
from openpilot.selfdrive.car.landrover.tests.live_audio import LiveAudio

LOW = 'belowSteerSpeed/warning'
PACKER = CANPacker('landrover_defender_2023')


def cycle(f, ms, *, alert='', identity=BUILD15, echo=True, frame=True):
  offset = ms * 1_000_000
  output = step(f, offset, identity=identity, events=(alert.split('/')[0],) if alert else (), alert=alert)
  command = getattr(output, 'hud', output)
  now = NOW + offset
  frames = [create_hud_command_defender(PACKER, False, False, (ms // 40) % 256, 0, 0,
                                      warning_test=command, warning_test_supported=True)] if frame else []
  f[-1].report_output(command, frames, now)
  if echo:
    f[-1].observe([(now, [(a, b, bus + 128) for a, b, bus in frames])], now)
    f[-1].report_output(command, [], now)
  return command, frames


def standby(f, identity=BUILD15):
  for ms in (0, 200, 300):
    cycle(f, ms, identity=identity)
  grant = f[3][ROUTE]['routing']
  assert LOW in grant['allowed'] and f[3][ROUTE]['receipt'] is None


def sound(params, alert, now, audible=log.SelfdriveState.AudibleAlert.prompt):
  s = Soundd.__new__(Soundd)
  s.clock = NS(ns=now)
  s.published_audio = DefenderPublishedAudio(NS(brand='landrover', carFingerprint=CAR.LANDROVER_DEFENDER_2023, passive=False), params,
                                           clock=lambda: s.clock.ns)
  s.published_audio.routing.diagnostics = WarningAudioDiagnostics(logger=lambda *a, **kw: None)
  s.enabled, s.pending_stop, s.selfdrive_timeout_alert = False, False, False
  s.current_alert = log.SelfdriveState.AudibleAlert.none
  s.current_sound_frame, s.current_volume = 0, 1.
  s.loaded_sounds = {audible: np.ones(48_000, dtype=np.float32)}
  events = Events()
  events.add(getattr(log.OnroadEvent.EventName, alert.split('/')[0]))
  published_sound = s.published_audio.select(NS(alert_type=alert, audible_alert=audible), events, LiveAudio(params, now))
  from openpilot.cereal import messaging
  message = messaging.new_message('selfdriveState')
  message.selfdriveState.alertType = alert
  message.selfdriveState.alertSound = published_sound
  class SM(dict):
    updated = {'selfdriveState': True}
    logMonoTime = {'selfdriveState': now}

    def all_checks(self, _):
      return True
  sm = SM(selfdriveState=message.as_reader().selfdriveState)
  with patch('openpilot.selfdrive.ui.soundd.time.monotonic_ns', return_value=now):
    s.get_audible_alert(sm)
    first = s.get_sound_data(4096)
  assert not hasattr(s, 'vehicle_warning_audio')  # No callback mute can hide a failure.
  return s, first


@pytest.mark.parametrize('identity,alert,audible', [
  (BUILD13, LOW, log.SelfdriveState.AudibleAlert.prompt),
  (BUILD15, LOW, log.SelfdriveState.AudibleAlert.prompt),
  (BUILD15, 'driverDistracted3/permanent', log.SelfdriveState.AudibleAlert.warningImmediateUser),
  (BUILD15, 'fcw/permanent', log.SelfdriveState.AudibleAlert.warningSoft),
])
def test_first_callback_is_silent_before_the_new_warning_is_sent(ready, identity, alert, audible):
  standby(ready, identity)
  assert ready[-1].runtime_command is None
  assert ready[-1].audio_receipt is None  # No warning/transport receipt yet.
  s, output = sound(ready[3], alert, NOW + 350_000_000, audible)
  assert not output.any() and s.published_audio.routing.reason == 'VEHICLE_PRIMARY'
  command, _ = cycle(ready, 360, alert=alert, identity=identity)
  assert command is not None  # Same existing single sender; no new vehicle request path.
  assert not ready[2]['carControl'].latActive and not ready[2]['carControl'].longActive


@pytest.mark.parametrize('case', ['off', 'offroad', 'expired', 'invalid', 'unknown', 'format', 'epoch', 'future', 'profile'])
def test_missing_authority_cannot_silence_a_warning(ready, case):
  standby(ready)
  params = Store(deepcopy(ready[3]))
  now = NOW + 350_000_000
  alert = LOW
  if case == 'off':
    params[ENABLED] = False
  elif case == 'offroad':
    params['IsOffroad'] = True
  elif case == 'expired':
    now = NOW + 501_000_000
  elif case == 'invalid':
    params[ROUTE]['routing'] = None
  elif case == 'unknown':
    alert = 'steerUnavailable/immediateDisable'
  elif case == 'format':
    params[ROUTE]['version'] = True
  elif case == 'epoch':
    params[ROUTE]['controllerStartNs'] = True
  elif case == 'future':
    params[ROUTE]['publishedNs'] = now + 1
  elif case == 'profile':
    params[ROUTE]['routing']['firmwareIdentity'][-1] = 99
  s, output = sound(params, alert, now)
  assert output.any() and not s.published_audio.routing.vehicle_primary(now)


def test_new_producer_epoch_cannot_be_replaced_by_a_late_old_envelope(ready):
  standby(ready)
  params = Store(deepcopy(ready[3]))
  audio = VehicleWarningAudio(params)
  now = NOW + 350_000_000
  audio.update(LOW, now, now)
  assert audio.muted(now)
  params[ROUTE]['controllerStartNs'] -= 1
  audio.poll_at = 0
  audio.update(LOW, now + 50_000_000, now + 50_000_000)
  assert not audio.muted(now + 50_000_000) and audio.reason == 'FALLBACK_ROUTING_EPOCH'


def test_event_selection_never_reads_files_or_applies_a_callback_mask(ready):
  standby(ready)
  s, _ = sound(ready[3], LOW, NOW + 350_000_000)
  live = LiveAudio(ready[3], NOW + 350_000_000)
  ready[3].get = lambda *a, **kw: pytest.fail('100Hz selection must use a memory snapshot')
  events = Events()
  events.add(log.OnroadEvent.EventName.belowSteerSpeed)
  for ns in range(20):
    s.clock.ns = NOW + 350_000_000 + ns
    assert s.published_audio.select(NS(alert_type=LOW, audible_alert=log.SelfdriveState.AudibleAlert.prompt), events, live) == 0
    assert not s.get_sound_data(128).any()
  assert not hasattr(s, 'vehicle_warning_audio')


def test_a_new_valid_publication_is_read_before_the_cached_deadline(ready):
  standby(ready)
  params = Store(deepcopy(ready[3]))
  a = VehicleWarningAudio(params)
  a.update(LOW, NOW + 350_000_000, NOW + 350_000_000)
  old_until = a.mute_until
  cycle(ready, 400)
  params[ROUTE] = deepcopy(ready[3][ROUTE])
  a.update(LOW, NOW + 440_000_000, NOW + 440_000_000)
  assert a.mute_until > old_until
  assert a.muted(old_until + 1)
  assert not a.muted(a.mute_until)  # Callback expiry is still strict.


@pytest.mark.parametrize('loss', ['invalid_source', 'brake_does_not_block_warning', 'option', 'identity', 'rx', 'no_output', 'reject'])
def test_producer_rechecks_authority_and_does_not_change_vehicle_controls(ready, loss):
  standby(ready)
  if loss == 'invalid_source':
    ready[4].valid = False
  elif loss == 'brake_does_not_block_warning':
    ready[1].brakePressed = True
  elif loss == 'option':
    ready[3][ENABLED] = False
  elif loss == 'rx':
    ready[2]['pandaStates'][0].safetyRxChecksInvalid = True
  elif loss == 'reject':
    a, b, bus = create_hud_command_defender(PACKER, False, False, 7, 0, 0)
    ready[-1].observe([(NOW + 350_000_000, [(a, b, bus + 192)])], NOW + 350_000_000)
  cycle(ready, 400, identity=(2, 0, 0, 99) if loss == 'identity' else BUILD15,
        frame=loss != 'no_output', echo=loss not in ('no_output', 'reject'))
  if loss == 'reject':
    # Reject exactly the previously recorded normal HUD, not an arbitrary frame.
    b, _sent = ready[-1].hud_sent[-1]
    ready[-1].observe([(NOW + 410_000_000, [(ready[-1].hud_message.address, b, 193)])], NOW + 410_000_000)
    cycle(ready, 500, frame=False, echo=False)
  if loss == 'no_output':
    cycle(ready, 600, frame=False, echo=False)
  grant = ready[3][ROUTE]['routing']
  assert (grant is not None) == (loss == 'brake_does_not_block_warning')
  assert not ready[2]['carControl'].latActive and not ready[2]['carControl'].longActive


def test_startup_and_recovery_never_claim_the_old_low_warning_was_sent(ready):
  for ms in (0, 200, 300):
    cycle(ready, ms, alert=LOW)
  assert LOW not in ready[3][ROUTE]['routing']['allowed']
  _s, output = sound(ready[3], LOW, NOW + 350_000_000)
  assert output.any()
  cycle(ready, 400)
  cycle(ready, 500)
  assert LOW in ready[3][ROUTE]['routing']['allowed']
  ready[4].valid = False
  cycle(ready, 600, alert=LOW)
  ready[4].valid = True
  cycle(ready, 700, alert=LOW)
  assert LOW not in ready[3][ROUTE]['routing']['allowed']


def test_high_priority_neutral_never_grants_a_lower_guarded_warning(ready):
  standby(ready)
  cycle(ready, 400, alert='fcw/permanent')
  assert LOW not in ready[3][ROUTE]['routing']['allowed']
  cycle(ready, 500, alert=LOW)
  assert LOW not in ready[3][ROUTE]['routing']['allowed']
  cycle(ready, 600, alert=LOW)
  assert LOW not in ready[3][ROUTE]['routing']['allowed']
  cycle(ready, 700, alert=LOW)
  assert LOW in ready[3][ROUTE]['routing']['allowed']


def test_one_pending_publication_and_no_writes_in_callback(ready):
  standby(ready)
  queued = []
  original = ready[3].put
  def put(key, value, **kwargs):
    if key == ROUTE:
      assert not kwargs.get('block', False)
      queued.append(value)
    else:
      original(key, value, **kwargs)
  ready[3].put = put
  for ms in range(400, 1800, 10):
    cycle(ready, ms)
  assert len(queued) == 1
  _a, output = sound(ready[3], LOW, NOW + 1_800_000_000)
  assert output.any()
  assert ready[-1].audio_route.pending == queued[0]['publishedNs']


def test_idle_revocation_is_published_once_then_stops():
  params = Store()
  publisher = AudioRoutePublisher(params, NOW)
  publisher.publish({'observedNs': NOW}, None, NOW)
  publisher.publish(None, None, NOW + 100_000_000)
  revoked = params[ROUTE]
  for i in range(2, 10):
    publisher.publish(None, None, NOW + i * 100_000_000)
  assert params[ROUTE] is revoked and publisher.pending is None


def test_rejected_warning_stays_with_comma_despite_normal_hud_echo_recovery(ready):
  standby(ready)
  command, frames = cycle(ready, 400, alert=LOW)
  a, data, _ = frames[0]
  ready[-1].observe([(NOW + 410_000_000, [(a, data, 193)])], NOW + 410_000_000)
  cycle(ready, 500, alert=LOW)
  assert ready[3][ROUTE]['routing'] is None or LOW not in ready[3][ROUTE]['routing']['allowed']
  cycle(ready, 600)
  cycle(ready, 700)
  cycle(ready, 800)
  assert LOW in ready[3][ROUTE]['routing']['allowed']
  assert cycle(ready, 850, alert=LOW)[0].token != command.token


def test_failed_event_token_reservation_cannot_turn_into_silent_ownership(ready):
  from openpilot.selfdrive.car.landrover.vehicle_warning import TOKEN
  standby(ready)
  put = ready[3].put
  ready[3].put = lambda key, value, **kw: -1 if key == TOKEN else put(key, value, **kw)
  assert cycle(ready, 400, alert=LOW)[0] is None
  ready[3].put = put
  cycle(ready, 500, alert=LOW)
  assert LOW not in ready[3][ROUTE]['routing']['allowed']
