"""Live card-to-selfdrived authority, independent of Params write latency."""
from copy import deepcopy
import subprocess
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import custom, log
from openpilot.selfdrive.car.landrover.vehicle_warning import VehicleWarningBridge
from openpilot.selfdrive.car.landrover.warning_test import WarningTestBridge
from openpilot.selfdrive.car.landrover.warning_audio import ROUTE, AudioRoutePublisher
from openpilot.selfdrive.car.landrover.warning_audio_transport import AudioRouteMemory, read_audio_state
from openpilot.selfdrive.car.landrover.published_warning_audio import DefenderPublishedAudio
from openpilot.selfdrive.car.landrover.tests.test_vehicle_warning import ready as ready
from openpilot.selfdrive.car.landrover.tests.test_warning_audio_routing import cycle, LOW
from openpilot.selfdrive.car.landrover.tests.test_published_warning_audio import low_event
from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW


class CurrentState(dict):
  def __init__(self, state, stamp, valid=True):
    super().__init__(carStateSP=state.as_reader())
    self.logMonoTime = {'carStateSP': stamp}
    self.valid = valid

  def all_checks(self, keys):
    assert keys == ['carStateSP']
    return self.valid


def frame(f, now, *, stamp=None, valid=True):
  # Exercise the real card extension, not a test-only envelope decoder.
  bridge = WarningTestBridge.__new__(WarningTestBridge)
  bridge.vehicle_warning = f[-1]
  state = custom.CarStateSP.new_message()
  bridge.publish_state(state, now)
  return CurrentState(state, now if stamp is None else stamp, valid)


@pytest.fixture
def live(ready):
  cp, cs, sm, params, alerts, _ = ready
  bridge = VehicleWarningBridge(params, started_ns=NOW, alert_source=alerts, clock=lambda: sm.logMonoTime['carControl'])
  f = cp, cs, sm, params, alerts, bridge
  old_get, old_put = params.get, params.put

  def get(key, *a, **kw):
    assert key != ROUTE, 'Production must not read persisted routing authority'
    return old_get(key, *a, **kw)

  def put(key, *a, **kw):
    assert key != ROUTE, 'Production must not persist routing authority'
    return old_put(key, *a, **kw)
  params.get, params.put = get, put
  for ms in (0, 200, 300):
    cycle(f, ms)
  assert isinstance(bridge.audio_store, AudioRouteMemory)
  return f


def test_default_runtime_first_pcm_is_silent_without_reading_or_writing_routing_params(live):
  f = live
  now = NOW + 350_000_000
  alert, events = low_event(f)
  assert f[-1].audio_receipt is None
  selector = DefenderPublishedAudio(f[0], f[3], clock=lambda: now)
  value = selector.select(alert, events, frame(f, now))
  assert value == log.SelfdriveState.AudibleAlert.none
  from openpilot.selfdrive.ui.soundd import Soundd
  sound = Soundd.__new__(Soundd)
  sound.current_alert, sound.current_sound_frame, sound.current_volume = value, 0, 1.
  sound.pending_stop, sound.enabled, sound.selfdrive_timeout_alert = False, False, False
  sound.loaded_sounds = {log.SelfdriveState.AudibleAlert.prompt: np.ones(48000, dtype=np.float32)}
  assert not sound.get_sound_data(4096).any()
  assert not hasattr(sound, 'vehicle_warning_audio')
  # Existing sender still generates the mapped warning after event publication.
  assert cycle(f, 360, alert=LOW)[0].kind == 0x30


@pytest.mark.parametrize('case', ['missing', 'expired_event', 'future_event', 'invalid', 'old_schema',
                                 'expired_grant', 'new_controller', 'old_controller', 'unsupported', 'no_grant'])
def test_invalid_live_authority_falls_back_and_never_uses_saved_params(live, case):
  f = live
  clock = NS(ns=NOW + 350_000_000)
  alert, events = low_event(f)
  selector = DefenderPublishedAudio(f[0], f[3], clock=lambda: clock.ns)
  assert selector.select(alert, events, frame(f, clock.ns)) == log.SelfdriveState.AudibleAlert.none
  sm = frame(f, clock.ns)
  state = sm['carStateSP'].as_builder()
  if case == 'missing':
    sm = None
  elif case == 'expired_event':
    sm.logMonoTime['carStateSP'] = clock.ns - 200_000_000
  elif case == 'future_event':
    sm.logMonoTime['carStateSP'] = clock.ns + 1
  elif case == 'invalid':
    sm.valid = False
  elif case == 'old_schema':
    state = custom.CarStateSP.new_message()
  elif case == 'expired_grant':
    state.defenderWarningAudio.validUntilMonoTime = clock.ns
  elif case == 'new_controller':
    state.defenderWarningAudio.controllerStartMonoTime = clock.ns + 1
  elif case == 'old_controller':
    state.defenderWarningAudio.controllerStartMonoTime = NOW - 1
  elif case == 'unsupported':
    state.defenderWarningAudio.firmwareIdentity = [2, 0, 0, 999]
  elif case == 'no_grant':
    state.defenderWarningAudio.valid = False
  if case not in ('missing', 'expired_event', 'future_event', 'invalid'):
    sm = CurrentState(state, clock.ns)
  assert selector.select(alert, events, sm) == alert.audible_alert


def test_live_updates_ignore_delayed_persistent_file_and_keep_original_short_deadline(live):
  f = live
  alert, events = low_event(f)
  clock = NS(ns=NOW + 350_000_000)
  selector = DefenderPublishedAudio(f[0], f[3], clock=lambda: clock.ns)
  grant = deepcopy(f[-1].audio_store.get(ROUTE)['routing'])
  writer = AudioRoutePublisher(f[-1].audio_store, NOW)
  for ms in range(350, 2350, 10):
    clock.ns = NOW + ms * 1_000_000
    grant.update(observedNs=clock.ns, validUntilNs=clock.ns + 150_000_000)
    writer.publish(dict(grant), None, clock.ns)
    assert selector.select(alert, events, frame(f, clock.ns)) == log.SelfdriveState.AudibleAlert.none
    assert selector.routing.mute_until <= grant['validUntilNs']
  assert ROUTE not in f[3]


def test_missing_live_message_cannot_adopt_a_persisted_old_lease(live):
  f = live
  f[3][ROUTE] = deepcopy(f[-1].audio_store.get(ROUTE))
  alert, events = low_event(f)
  selector = DefenderPublishedAudio(f[0], f[3], clock=lambda: NOW + 350_000_000)
  assert selector.select(alert, events) == alert.audible_alert


def test_transport_evidence_does_not_become_a_grant(live):
  now = NOW + 350_000_000
  state = frame(live, now)['carStateSP'].as_builder()
  state.defenderWarningAudio.valid = False
  state.defenderWarningAudio.hasReceipt = True
  state.defenderWarningAudio.txPublishedMonoTime = now - 1
  state.defenderWarningAudio.txEchoMonoTime = now
  assert read_audio_state(CurrentState(state, now), now)['routing'] is None


def test_old_car_state_sp_bytes_preserve_fields_and_default_to_no_authority(tmp_path):
  # Generate old wire bytes in another process so Cap'n Proto never loads two
  # definitions with the same historical type ID in the current process.
  schema = tmp_path / 'old.capnp'
  schema.write_text('''@0xce24f04f1a392127;
struct CarStateSP @0xb86e6369214c01c8 {
  speedLimit @0 :Float32;
  stockCruiseGap @1 :UInt8;
  stockCruiseSetSpeedKph @2 :Float32;
  stockCruiseStandby @3 :Bool;
}
''')
  code = '''import capnp, sys
s = capnp.load(sys.argv[1])
state = s.CarStateSP.new_message(speedLimit=72, stockCruiseGap=3, stockCruiseSetSpeedKph=85, stockCruiseStandby=True)
sys.stdout.buffer.write(state.to_bytes())
'''
  run = subprocess.run([sys.executable, '-c', code, str(schema)],
                       capture_output=True, check=True)
  with custom.CarStateSP.from_bytes(run.stdout) as state:
    assert (state.speedLimit, state.stockCruiseGap, state.stockCruiseSetSpeedKph, state.stockCruiseStandby) == (72, 3, 85, True)
    assert state.defenderHud.state == 'unknown' and not state.defenderHud.transportValid
    assert state.defenderWarningAudio.version == 0 and not state.defenderWarningAudio.valid


def test_optional_message_serialization_failure_does_not_interrupt_card_or_grant_audio(live):
  now = NOW + 350_000_000
  bridge = WarningTestBridge.__new__(WarningTestBridge)
  bridge.vehicle_warning = live[-1]
  route = deepcopy(live[-1].audio_store.value)
  route['routing']['firmwareIdentity'] = ['invalid']
  live[-1].audio_store.value = route
  state = custom.CarStateSP.new_message()
  bridge.publish_state(state, now)
  assert not state.defenderWarningAudio.valid
  assert live[-1].diagnostics.count > 0
