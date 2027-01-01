"""Build15 host contract; real packer/native safety, no physical sender."""
from dataclasses import replace
import pytest

from opendbc.can.packer import CANPacker
from opendbc.can.dbc import DBC
from opendbc.car.landrover.warning_runtime import WarningIntent, Sound
from opendbc.car.landrover.warning_runtime_can import BUILD13, BUILD14, BUILD15, warning_command
from opendbc.car.landrover.landrovercan import create_hud_command_defender
from openpilot.selfdrive.car.landrover.tests.test_vehicle_warning import ready as ready, step
from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW
from openpilot.selfdrive.car.landrover.warning_audio import ROUTE, replacement_supported
from openpilot.selfdrive.ui.landrover.warning_audio import VehicleWarningAudio


def step15(f, offset=0, **kwargs):
  from opendbc.car.landrover.warning_byte_can import VehicleTrialCommands
  result = step(f, offset, identity=BUILD15, **kwargs)
  return result.hud if isinstance(result, VehicleTrialCommands) else result


def initialize15(f):
  assert step15(f) is None
  assert step15(f, 200_000_000) is None


@pytest.mark.parametrize('sound,display,kind,audio', [
  (Sound.NONE, 'M70', 0x30, 0), (Sound.A_ONCE, 'M70', 0x30, 1), (Sound.A_LONG, 'M70', 0x30, 2),
  (Sound.B_SHORT, 'M120', 0x31, 1), (Sound.B_LONG, 'M120', 0x31, 2),
])
def test_five_profiles_use_the_confirmed_kind_audio_combination(sound, display, kind, audio):
  intent = WarningIntent('test', 1, 1, sound, display, 100, 100, True)
  command = warning_command(intent, 12, BUILD15, start_sound=True)
  assert (command.kind, command.audio) == (kind, audio)
  packer = CANPacker('landrover_defender_2023')
  a, data, bus = create_hud_command_defender(packer, False, False, 42, 1, 2,
                                            warning_test=command, warning_test_supported=True)
  message = DBC('landrover_defender_2023').name_to_msg['HUD_OP_TO_FLEXRAY']
  assert a == message.address and bus == 1
  assert message.sigs['WARNING_TEST_COMMAND'].get_raw_value(data) == kind
  assert message.sigs['WARNING_RUNTIME_AUDIO'].get_raw_value(data) == audio
  from opendbc.safety.tests.libsafety import libsafety_py
  from opendbc.safety.tests.test_landrover_adas_hold import context
  from opendbc.car.structs import car
  native = libsafety_py.libsafety
  assert native.set_safety_hooks(car.CarParams.SafetyModel.landrover, 7) == 0
  native.init_tests()
  native.set_timer(100)
  context(native, build=15)
  assert native.safety_tx_hook(libsafety_py.make_CANPacket(a, bus, data))
  assert warning_command(intent, 13, BUILD15, start_sound=False).audio == 0
  for identity in (BUILD13, BUILD14):
    if sound in (Sound.A_LONG, Sound.B_SHORT, Sound.B_LONG):
      with pytest.raises(ValueError):
        warning_command(intent, 12, identity, start_sound=True)


@pytest.mark.parametrize('event,kind,sound_kind,audio', [
  ('driverDistracted2', 'permanent', 0x30, 2), ('driverDistracted3', 'permanent', 0x30, 2),
  ('driverUnresponsive2', 'permanent', 0x30, 2), ('driverUnresponsive3', 'permanent', 0x30, 2),
  ('steerSaturated', 'warning', 0x30, 2), ('fcw', 'permanent', 0x31, 2),
])
def test_live_bridge_repeats_new_tokens_only_every_two_seconds_and_replaces_comma_audio(ready, event, kind, sound_kind, audio):
  initialize15(ready)
  args = {'events': (event,), 'alert': event + '/' + kind}
  first = step15(ready, 300_000_000, **args)
  assert first.kind == sound_kind and first.audio == audio
  for offset in (310_000_000, 1_000_000_000, 2_299_999_999):
    assert step15(ready, offset, **args) == first
  second = step15(ready, 2_300_000_000, **args)
  assert second.kind == first.kind and second.audio == 2 and second.token == (first.token + 1) % 256
  frame = create_hud_command_defender(CANPacker('landrover_defender_2023'), False, False, 3, 0, 0,
                                     warning_test=second, warning_test_supported=True)
  now = NOW + 2_300_000_000
  ready[-1].report_output(second, [frame], now)
  a, data, bus = frame
  ready[-1].observe([(now, [(a, data, bus + 128)])], now)
  ready[-1].report_output(second, [], now)
  assert ready[3][ROUTE]['receipt']['token'] == second.token
  sound = VehicleWarningAudio(ready[3])
  sound.update(args['alert'], now, now)
  assert sound.muted(now) and replacement_supported(BUILD15, args['alert'])


def test_high_b_preempts_a_but_downgrade_first_sends_canonical_cancel(ready):
  initialize15(ready)
  a = step15(ready, 300_000_000, events=('driverDistracted2',), alert='driverDistracted2/permanent')
  b = step15(ready, 400_000_000, events=('fcw',), alert='fcw/permanent')
  assert a.kind == 0x30 and b.kind == 0x31
  assert step15(ready, 500_000_000, events=('driverDistracted2',), alert='driverDistracted2/permanent') is None
  assert step15(ready, 600_000_000, events=('driverDistracted2',), alert='driverDistracted2/permanent') is None
  lower = step15(ready, 700_000_000, events=('driverDistracted2',), alert='driverDistracted2/permanent')
  assert lower.kind == 0x30 and lower.audio == 2 and lower.token != b.token


def test_clear_and_firmware_switch_do_not_resume_a_consumed_b_warning(ready):
  initialize15(ready)
  args = {'events': ('fcw',), 'alert': 'fcw/permanent'}
  assert step15(ready, 300_000_000, **args).kind == 0x31
  assert step(ready, 400_000_000, identity=BUILD14, **args).hud is None
  assert step15(ready, 500_000_000, **args) is None
  assert step15(ready, 800_000_000, **args) is None
  step15(ready, 900_000_000)
  assert step15(ready, 1_000_000_000, **args).kind == 0x31


def test_bad_profile_cannot_be_relabelled_as_an_a_warning():
  intent = WarningIntent('test', 1, 1, Sound.B_LONG, 'M120', 100, 100, True)
  with pytest.raises(ValueError):
    warning_command(replace(intent, display='M70'), 1, BUILD15, start_sound=True)
  with pytest.raises(ValueError):
    warning_command(replace(intent, display='TYPO'), 1, BUILD15, start_sound=True)


@pytest.mark.parametrize('event', ['fcw', 'driverDistracted3', 'driverUnresponsive3'])
def test_urgent_comma_audio_is_replaced_and_recovers_when_routing_expires(ready, event):
  import numpy as np
  from openpilot.cereal import log
  from openpilot.selfdrive.ui.soundd import Soundd
  initialize15(ready)
  now = NOW + 300_000_000
  command = step15(ready, 300_000_000, events=(event,), alert=event + '/permanent')
  frame = create_hud_command_defender(CANPacker('landrover_defender_2023'), False, False, 3, 0, 0,
                                     warning_test=command, warning_test_supported=True)
  ready[-1].report_output(command, [frame], now)
  a, data, bus = frame
  ready[-1].observe([(now, [(a, data, bus + 128)])], now)
  ready[-1].report_output(command, [], now)
  from openpilot.selfdrive.car.landrover.published_warning_audio import DefenderPublishedAudio
  from openpilot.selfdrive.car.landrover.tests.live_audio import LiveAudio
  from openpilot.selfdrive.selfdrived.events import Events
  from types import SimpleNamespace as NS
  clock = NS(ns=now)
  selected = DefenderPublishedAudio(ready[0], ready[3], clock=lambda: clock.ns)
  events = Events()
  events.add(getattr(log.OnroadEvent.EventName, event))
  audible = (log.SelfdriveState.AudibleAlert.warningSoft if event == 'fcw'
             else log.SelfdriveState.AudibleAlert.warningImmediateUser)
  alert = NS(alert_type=event + '/permanent', audible_alert=audible)
  sound = Soundd.__new__(Soundd)
  sound.current_alert = log.SelfdriveState.AudibleAlert.none
  sound.current_sound_frame, sound.current_volume, sound.pending_stop, sound.enabled = 0, 1., False, False
  sound.loaded_sounds = {audible: np.ones(32, dtype=np.float32)}
  sound.update_alert(selected.select(alert, events, LiveAudio(ready[3], clock.ns)))
  assert not sound.get_sound_data(16).any()
  clock.ns += 200_000_000
  sound.update_alert(selected.select(alert, events, LiveAudio(ready[3], clock.ns)))
  assert sound.get_sound_data(16).all()
  assert not hasattr(sound, 'vehicle_warning_audio')
