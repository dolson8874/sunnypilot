"""Local host/soundd receipts only; no real PubMaster, USB, CAN or sound device."""
from types import SimpleNamespace as NS

import pytest

from opendbc.can.packer import CANPacker
from opendbc.car.landrover.landrovercan import create_hud_command_defender
from opendbc.car.landrover.warning_runtime_can import BUILD13
from openpilot.selfdrive.car.landrover.tests.test_vehicle_warning import ready as ready, initialize, step, request
from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW, Store
from openpilot.selfdrive.car.landrover.vehicle_warning import STATUS
from openpilot.selfdrive.car.landrover.warning_audio import ENABLED, ROUTE, LEASE_NS, automatic_enabled, replacement_supported
from openpilot.selfdrive.ui.landrover.warning_audio import VehicleWarningAudio


def receipt(f, offset=300_000_000, event='belowSteerSpeed', kind='warning'):
  command = step(f, offset, events=(event,), alert=event + '/' + kind)
  frames = [create_hud_command_defender(CANPacker('landrover_defender_2023'), False, False, 10, 0, 0,
                                       warning_test=command, warning_test_supported=True)]
  f[-1].report_output(command, frames, NOW + offset)
  f[-1].observe([(NOW + offset, [(a, data, bus + 128) for a, data, bus in frames])], NOW + offset)
  f[-1].report_output(command, [], NOW + offset)
  return command, frames


def test_missing_default_and_explicit_off_preserved():
  assert automatic_enabled(Store())
  assert automatic_enabled(Store({ENABLED: True}))
  assert not automatic_enabled(Store({ENABLED: False}))
  for value in (0, 1, '1', [], {}):
    assert not automatic_enabled(Store({ENABLED: value}))


def test_off_cancels_auto_only_does_not_arm_again_from_held_warning(ready):
  f = ready
  initialize(f)
  assert step(f, 300_000_000, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning')
  f[3][ENABLED] = False
  assert step(f, 400_000_000, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning') is None
  assert f[3][STATUS]['automaticEnabled'] is False
  f[3][ENABLED] = True
  assert step(f, 500_000_000, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning') is None
  step(f, 600_000_000)
  assert step(f, 700_000_000, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning')
  f[3][ENABLED] = False
  step(f, 800_000_000)
  request(f, 900_000_000)
  assert step(f, 900_000_000).kind == 0x21  # Manual remains a separate action.


def test_receipt_requires_actual_hud_output_and_preserves_ordinary_payload(ready):
  f = ready
  initialize(f)
  command = step(f, 300_000_000, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning')
  assert ROUTE not in f[3]
  f[-1].report_output(command, [], NOW + 300_000_000)
  assert ROUTE not in f[3]
  command, frames = receipt(f, 310_000_000)
  r = f[3][ROUTE]
  assert r['token'] == command.token and r['validUntilNs'] - r['outputNs'] <= LEASE_NS
  assert r['basis'] == 'PANDA_TX_ECHO_NO_ECU_ACK'
  before = dict(r)
  f[-1].report_output(command, frames, NOW + 320_000_000)
  assert f[3][ROUTE] == before  # bounded writes
  step(f, 400_000_000)
  f[-1].report_output(None, [], NOW + 400_000_000)
  assert f[3][ROUTE] == before  # No renewal; the receipt has its fixed expiry.


@pytest.mark.parametrize('event,kind', [('fcw', 'permanent'), ('steerSaturated', 'warning'), ('driverDistracted3', 'permanent')])
def test_unconfirmed_long_or_collision_profile_never_mutes_comma(ready, event, kind):
  f = ready
  initialize(f)
  receipt(f, event=event, kind=kind)
  assert not f[3].get(ROUTE)
  assert not replacement_supported(BUILD13, event + '/' + kind)
  assert f[3][STATUS]['profileReason'] == 'FPGA_PROFILE_PENDING_KEEP_COMMA_AUDIO'
  assert f[3][STATUS]['requestedProfileSupported'] is False


def test_sleep_warning_reuses_current_single_a_only(ready):
  initialize(ready)
  command, _ = receipt(ready, event='sleepWarning', kind='permanent')
  assert command.kind == 0x30 and command.audio == 1
  assert ready[3][STATUS]['requestedWarningProfile'] == 'a_once'


@pytest.mark.parametrize('fault', ['off', 'offroad', 'age', 'future', 'event', 'firmware', 'type', 'write', 'source', 'lease'])
def test_soundd_failures_restore_standard_audio(ready, fault):
  initialize(ready)
  receipt(ready)
  params = ready[3]
  audio = VehicleWarningAudio(params)
  now = NOW + 300_000_000
  selected, stamp = 'belowSteerSpeed/warning', now
  if fault == 'off':
    params[ENABLED] = False
  elif fault == 'offroad':
    params['IsOffroad'] = True
  elif fault == 'age':
    now += LEASE_NS
  elif fault == 'future':
    params[ROUTE]['outputNs'] += 1
  elif fault == 'event':
    selected = 'steerUnavailable/immediateDisable'
  elif fault == 'firmware':
    params[ROUTE]['firmwareIdentity'][-1] = 999
  elif fault == 'type':
    params[ROUTE]['token'] = True
  elif fault == 'write':
    params[ROUTE] = {}
  elif fault == 'source':
    stamp -= 1
  elif fault == 'lease':
    params[ROUTE]['validUntilNs'] += 1_000_000_000
  audio.update(selected, stamp, now)
  assert not audio.muted(now)


def test_soundd_route_expires_in_callback_without_any_io(ready):
  initialize(ready)
  receipt(ready)
  params = ready[3]
  audio = VehicleWarningAudio(params)
  now = NOW + 300_000_000
  audio.update('belowSteerSpeed/warning', now, now)
  assert audio.muted(now)
  params.get = lambda *a, **kw: pytest.fail('No callback I/O')
  assert not audio.muted(now + LEASE_NS)


def test_receipt_io_failure_isolated_and_stale_receipt_expires(ready):
  initialize(ready)
  receipt(ready)
  params = ready[3]
  old = dict(params[ROUTE])
  original = params.put
  def broken(key, value, **kw):
    if key == ROUTE:
      raise OSError('simulated storage failure')
    return original(key, value, **kw)
  params.put = broken
  receipt(ready, 450_000_000)
  assert params[ROUTE] == old
  audio = VehicleWarningAudio(params)
  now = NOW + 500_000_000
  audio.update('belowSteerSpeed/warning', now, now)
  assert not audio.muted(now)


def test_soundd_replacement_leaves_selected_alert_and_timeout_policy_unchanged(ready):
  from openpilot.cereal import log
  from openpilot.selfdrive.ui.soundd import Soundd
  initialize(ready)
  receipt(ready)
  s = Soundd.__new__(Soundd)
  s.vehicle_warning_audio = VehicleWarningAudio(ready[3])
  s.selfdrive_timeout_alert = False
  seen = []
  s.update_alert = seen.append
  now = NOW + 300_000_000
  state = NS(alertType='belowSteerSpeed/warning', alertSound=NS(raw=log.SelfdriveState.AudibleAlert.prompt))
  class SM(dict):
    updated = {'selfdriveState': True}
    logMonoTime = {'selfdriveState': now}
    def all_checks(self, keys):
      return True
  sm = SM(selfdriveState=state)
  from unittest.mock import patch
  with patch('openpilot.selfdrive.ui.soundd.time.monotonic_ns', return_value=now):
    s.get_audible_alert(sm)
  assert seen == [log.SelfdriveState.AudibleAlert.prompt]
  assert s.vehicle_warning_audio.muted(now)
  assert state.alertType == 'belowSteerSpeed/warning'  # Never edits selfdrived state.


def test_native_default_and_backup_types_without_overwriting_existing_setting(tmp_path):
  from openpilot.common.params import Params, ParamKeyFlag
  params = Params(str(tmp_path))
  assert params.get(ENABLED) is None
  assert params.get(ENABLED, return_default=True) is True
  assert automatic_enabled(params)
  assert ENABLED.encode() in params.all_keys(ParamKeyFlag.BACKUP)
  params.put_bool(ENABLED, False, block=True)
  assert not automatic_enabled(Params(str(tmp_path)))
  assert params.get(ROUTE) is None


def test_slow_storage_keeps_at_most_one_new_async_route_write(ready):
  f = ready
  initialize(f)
  queued = []
  original = f[3].put
  def stalled(key, value, **kw):
    if key == ROUTE:
      assert not kw.get('block', False)
      queued.append(value)
    else:
      original(key, value, **kw)
  f[3].put = stalled
  for offset in range(300_000_000, 1_900_000_000, 10_000_000):
    receipt(f, offset)
  assert len(queued) == 1
  assert ROUTE not in f[3]
  audio = VehicleWarningAudio(f[3])
  now = NOW + 1_900_000_000
  audio.update('belowSteerSpeed/warning', now, now)
  assert not audio.muted(now)


@pytest.mark.parametrize('bad', ['bus', 'id', 'length', 'token', 'audio'])
def test_mismatched_hud_does_not_establish_audio_replacement(ready, bad):
  f = ready
  initialize(f)
  command = step(f, 300_000_000, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning')
  from dataclasses import replace
  sent = replace(command, token=command.token + 1) if bad == 'token' else replace(command, audio=0) if bad == 'audio' else command
  a, data, bus = create_hud_command_defender(CANPacker('landrover_defender_2023'), False, False, 10, 0, 0,
                                           warning_test=sent, warning_test_supported=True)
  if bad == 'bus':
    bus = 0
  elif bad == 'id':
    a = 0
  elif bad == 'length':
    data = data[:-1]
  f[-1].report_output(command, [(a, data, bus)], NOW + 300_000_000)
  assert ROUTE not in f[3]


def test_muted_one_shot_advances_time_so_expiry_does_not_play_it_late(ready):
  import numpy as np
  from openpilot.cereal import log
  from openpilot.selfdrive.ui.soundd import Soundd
  from unittest.mock import patch
  initialize(ready)
  receipt(ready)
  s = Soundd.__new__(Soundd)
  s.vehicle_warning_audio = VehicleWarningAudio(ready[3])
  s.current_sound_frame, s.current_volume, s.pending_stop = 0, 1., False
  s.current_alert = log.SelfdriveState.AudibleAlert.prompt
  s.loaded_sounds = {s.current_alert: np.ones(20, dtype=np.float32)}
  s.should_play_sound = lambda _: True
  now = NOW + 300_000_000
  s.vehicle_warning_audio.update('belowSteerSpeed/warning', now, now)
  with patch('openpilot.selfdrive.ui.soundd.time.monotonic_ns', return_value=now):
    assert not s.get_sound_data(25).any()
  assert s.current_sound_frame == 25
  with patch('openpilot.selfdrive.ui.soundd.time.monotonic_ns', return_value=now + LEASE_NS):
    assert not s.get_sound_data(25).any()


def test_invalid_current_selfdrive_state_restores_comma_immediately(ready):
  initialize(ready)
  receipt(ready)
  audio = VehicleWarningAudio(ready[3])
  now = NOW + 300_000_000
  audio.update('belowSteerSpeed/warning', now, now)
  assert audio.muted(now)
  audio.update('belowSteerSpeed/warning', now, now + 1, valid=False)
  assert not audio.muted(now + 1)


def test_new_alert_bypasses_receipt_cache_without_making_old_route_match_it(ready):
  initialize(ready)
  receipt(ready)
  audio = VehicleWarningAudio(ready[3])
  now = NOW + 300_000_000
  audio.update('belowSteerSpeed/warning', now, now)
  assert audio.muted(now)
  audio.update('fcw/permanent', now + 1, now + 1)
  assert not audio.muted(now + 1)


def test_standard_quiet_mode_and_unmapped_urgent_sounds_are_preserved():
  from openpilot.cereal import log
  from openpilot.selfdrive.ui.soundd import Soundd
  s = Soundd.__new__(Soundd)
  alert = log.SelfdriveState.AudibleAlert
  s.enabled = False
  assert s.should_play_sound(alert.prompt)
  assert s.should_play_sound(alert.warningImmediateSystem)
  s.enabled = True
  assert not s.should_play_sound(alert.prompt)
  assert s.should_play_sound(alert.warningImmediateSystem)
  assert s.should_play_sound(alert.warningImmediateUser)
  assert s.should_play_sound(alert.warningSoft)


def test_panda_echo_required_and_explicit_tx_rejection_stops_renewal(ready):
  f = ready
  initialize(f)
  now = NOW + 300_000_000
  command = step(f, 300_000_000, events=('belowSteerSpeed',), alert='belowSteerSpeed/warning')
  frame = create_hud_command_defender(CANPacker('landrover_defender_2023'), False, False, 3, 0, 0,
                                     warning_test=command, warning_test_supported=True)
  a, data, _bus = frame
  f[-1].report_output(command, [frame], now)
  assert ROUTE not in f[3]  # A host send alone cannot replace comma audio.
  f[-1].observe([(now, [(a, data, 129)])], now)
  f[-1].report_output(command, [], now)
  assert f[3][ROUTE]['txEchoNs'] == now
  previous = dict(f[3][ROUTE])
  f[-1].observe([(now + 100_000_000, [(a, data, 193)])], now + 100_000_000)
  f[-1].report_output(command, [], now + 100_000_000)
  assert f[3][ROUTE] == previous  # No receipt renewal after rejection.
  sound = VehicleWarningAudio(f[3])
  sound.update('belowSteerSpeed/warning', now + LEASE_NS, now + LEASE_NS)
  assert not sound.muted(now + LEASE_NS)
