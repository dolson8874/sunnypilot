"""Selected-message sound replacement, with the unmodified soundd callback."""
from copy import deepcopy
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.selfdrive.car.landrover.tests.test_vehicle_warning import ready as ready
from openpilot.selfdrive.car.landrover.tests.test_warning_audio_routing import standby, cycle, LOW
from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW
from openpilot.selfdrive.car.landrover.published_warning_audio import DefenderPublishedAudio
from openpilot.selfdrive.car.landrover.warning_audio import ENABLED
from openpilot.selfdrive.selfdrived.events import Events, ET
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.selfdrive.car.landrover.tests.live_audio import LiveAudio


def low_event(f):
  events = Events()
  events.add(log.OnroadEvent.EventName.belowSteerSpeed)
  alert = events.create_alerts([ET.WARNING], [f[0], f[1], None, True, 0, 0])[0]
  return alert, events


def publish(f, alert, events, now):
  x = SelfdriveD.__new__(SelfdriveD)
  x.enabled, x.active, x.personality = False, False, 0
  x.state_machine = NS(state=log.SelfdriveState.OpenpilotState.disabled)
  x.events, x.events_sp = events, EventsSP()
  x.events_prev, x.events_sp_prev = [], []
  x.AM = NS(current_alert=alert)
  x.params = f[3]
  x.sm = LiveAudio(f[3], now)
  x.car_events_sp = CarSpecificEventsSP(f[0], NS())
  # Exercise the production extension and the actual publication function.
  selection = DefenderPublishedAudio(f[0], f[3], clock=lambda: now)
  x.car_events_sp._landrover_warning_audio = selection
  x.mads = NS(state_machine=NS(state=0), enabled=False, active=False, enabled_toggle=True)
  x.icbm = NS(state=0, cruise_button=0, v_target=0.)
  x.button_state_tracker = NS(publish=lambda msg: None)
  messages = {}
  x.pm = NS(send=lambda service, msg: messages.__setitem__(service, msg.to_dict()))
  x.publish_selfdriveState(f[1])
  return messages, selection


def test_actual_publication_changes_only_sound_not_shared_alert_or_events(ready):
  standby(ready)
  alert, events = low_event(ready)
  original, names = deepcopy(alert.__dict__), list(events.names)
  messages, _ = publish(ready, alert, events, NOW + 350_000_000)
  ss = messages['selfdriveState']['selfdriveState']
  assert ss['alertSound'] == 'none'
  assert ss['alertType'] == alert.alert_type == LOW
  assert ss['alertText1'] == alert.alert_text_1 and ss['alertText2'] == alert.alert_text_2
  assert car.CarControl.HUDControl.VisualAlert.schema.enumerants[ss['alertHudVisual']] == alert.visual_alert
  assert alert.__dict__ == original and events.names == names
  assert messages['onroadEvents']['onroadEvents']
  # This is the actual outgoing message, not a callback-mute assertion.
  from openpilot.selfdrive.ui.soundd import Soundd
  from openpilot.cereal import messaging
  msg = messaging.new_message('selfdriveState')
  msg.selfdriveState = ss
  s = Soundd.__new__(Soundd)
  s.current_alert, s.current_sound_frame, s.current_volume = log.SelfdriveState.AudibleAlert.none, 0, 1.
  s.pending_stop, s.enabled, s.selfdrive_timeout_alert = False, False, False
  s.loaded_sounds = {log.SelfdriveState.AudibleAlert.prompt: np.ones(48000, dtype=np.float32)}
  sm = {'selfdriveState': msg.as_reader().selfdriveState}
  sm = type('SM', (dict,), {'updated': {'selfdriveState': True}})(sm)
  s.get_audible_alert(sm)
  assert not s.get_sound_data(4096).any()
  assert not hasattr(s, 'vehicle_warning_audio')
  # Event publication never suppresses the vehicle warning intent/sender.
  assert cycle(ready, 360, alert=LOW)[0].kind == 0x30


@pytest.mark.parametrize('off,passive,brand', [(True, False, 'landrover'), (False, True, 'landrover'), (False, False, 'toyota')])
def test_disabled_and_other_vehicles_publish_the_original_sound(ready, off, passive, brand):
  standby(ready)
  alert, events = low_event(ready)
  ready[0].passive, ready[0].brand = passive, brand
  if off:
    ready[3][ENABLED] = False
  messages, _ = publish(ready, alert, events, NOW + 350_000_000)
  assert messages['selfdriveState']['selfdriveState']['alertSound'] == 'prompt'


def test_failover_is_stable_until_event_clear_and_fresh_event_can_delegate(ready):
  standby(ready)
  alert, events = low_event(ready)
  clock = NS(ns=NOW + 350_000_000)
  p = DefenderPublishedAudio(ready[0], ready[3], clock=lambda: clock.ns)
  assert p.select(alert, events, LiveAudio(ready[3], p.clock())) == log.SelfdriveState.AudibleAlert.none
  clock.ns = NOW + 510_000_000  # Real authority expiry, not a callback mask.
  assert p.select(alert, events, LiveAudio(ready[3], p.clock())) == alert.audible_alert
  cycle(ready, 520)
  cycle(ready, 630)
  clock.ns = NOW + 640_000_000
  p.read_params()
  assert p.select(alert, events, LiveAudio(ready[3], p.clock())) == alert.audible_alert  # Do not cut off failover mid-one-shot.
  empty = Events()
  p.select(NS(alert_type='', audible_alert=log.SelfdriveState.AudibleAlert.none), empty)
  assert p.select(alert, events, LiveAudio(ready[3], p.clock())) == log.SelfdriveState.AudibleAlert.none


def test_option_off_on_does_not_replay_or_cut_off_a_running_warning(ready):
  standby(ready)
  alert, events = low_event(ready)
  clock = NS(ns=NOW + 350_000_000)
  p = DefenderPublishedAudio(ready[0], ready[3], clock=lambda: clock.ns)
  assert p.select(alert, events, LiveAudio(ready[3], p.clock())) == log.SelfdriveState.AudibleAlert.none
  ready[3][ENABLED] = False
  clock.ns += 1
  p.routing.poll_at = 0
  p.routing.next_read = 0
  p.read_params()
  assert p.select(alert, events, LiveAudio(ready[3], p.clock())) == alert.audible_alert
  ready[3][ENABLED] = True
  clock.ns += 1
  p.routing.poll_at = 0
  p.routing.next_read = 0
  p.read_params()
  assert p.select(alert, events, LiveAudio(ready[3], p.clock())) == alert.audible_alert


def test_publication_has_no_soundd_muting_dependency():
  import inspect
  from openpilot.selfdrive.ui.soundd import Soundd
  assert 'vehicle_warning_audio' not in inspect.getsource(Soundd)
  assert 'get_sound_data' not in inspect.getsource(DefenderPublishedAudio)


def test_alert_manager_minimum_display_hold_does_not_start_a_late_prompt(ready):
  standby(ready)
  alert, events = low_event(ready)
  p = DefenderPublishedAudio(ready[0], ready[3], clock=lambda: NOW + 350_000_000)
  assert p.select(alert, events, LiveAudio(ready[3], p.clock())) == log.SelfdriveState.AudibleAlert.none
  # AlertManager can retain the same selected Alert after onroadEvents clears.
  assert p.select(alert, Events(), LiveAudio(ready[3], p.clock())) == log.SelfdriveState.AudibleAlert.none
  assert p.routing.reason == 'VEHICLE_PRIMARY'
  assert alert.audible_alert == log.SelfdriveState.AudibleAlert.prompt


def test_optional_selection_failure_preserves_the_original_sound_and_logs_bounded(ready):
  standby(ready)
  alert, _ = low_event(ready)
  p = DefenderPublishedAudio(ready[0], ready[3], clock=lambda: NOW + 350_000_000)
  rows = []
  p.diagnostics.logger = lambda *a, **kw: rows.append(kw)
  for _ in range(100):
    assert p.select(alert, NS()) == alert.audible_alert
  assert len(rows) == 1 and p.diagnostics.count == 100


def test_normal_low_pulse_end_neutral_never_restarts_comma_prompt(ready):
  standby(ready)
  alert, events = low_event(ready)
  clock = NS(ns=NOW + 350_000_000)
  p = DefenderPublishedAudio(ready[0], ready[3], clock=lambda: clock.ns)
  assert p.select(alert, events, LiveAudio(ready[3], p.clock())) == log.SelfdriveState.AudibleAlert.none
  for ms in range(400, 3000, 20):
    cycle(ready, ms, alert=LOW)
    clock.ns = NOW + ms * 1_000_000
    if ms % 100 in (0, 60):
      p.read_params()
    selected = p.select(alert, events, LiveAudio(ready[3], p.clock()))
    assert selected == log.SelfdriveState.AudibleAlert.none, (ms, p.routing.reason, ready[3].get('DefenderVehicleWarningAudioRoute'))
  assert not p.comma_events


def test_rr2017_never_reads_defender_routing_params(ready):
  from opendbc.car.landrover.values import CAR
  alert, events = low_event(ready)
  ready[0].carFingerprint = CAR.RANGEROVER_VOGUE_2017
  ready[3].get = lambda *a, **kw: pytest.fail('RR2017 must not read Defender audio routing')
  extension = CarSpecificEventsSP(ready[0], NS())
  assert not extension.read_alert_sound_params(ready[3])
  assert extension.alert_sound(alert, events) == alert.audible_alert


@pytest.mark.parametrize('fast', [False, True])
def test_existing_params_thread_reads_user_settings_at_normal_rate(fast):
  reads, waits, settings = [], [], []
  class Stop:
    done = False

    def is_set(self):
      return self.done

    def wait(self, seconds):
      waits.append(seconds)
      self.done = True
      return self.done
  x = SelfdriveD.__new__(SelfdriveD)
  x.car_events_sp = NS(read_alert_sound_params=lambda p: reads.append(1) or fast)
  x.params = NS(get_bool=lambda k: False, get=lambda k, **kw: 0)
  x.mads = NS(read_params=lambda: settings.append(1))
  x._personality_param = 0
  x.params_thread(Stop())
  assert len(reads) == 1 and len(settings) == 1
  assert sum(waits) == .1


def test_background_read_failure_restores_comma_without_main_thread_file_io(ready):
  standby(ready)
  alert, events = low_event(ready)
  p = DefenderPublishedAudio(ready[0], ready[3], clock=lambda: NOW + 350_000_000)
  assert p.select(alert, events, LiveAudio(ready[3], p.clock())) == log.SelfdriveState.AudibleAlert.none
  def broken(*a, **kw):
    raise OSError('injected background storage error')
  ready[3].get = broken
  p.read_params()
  assert p.select(alert, events, LiveAudio(ready[3], p.clock())) == alert.audible_alert


def test_background_snapshot_swap_never_exposes_partial_values(ready):
  standby(ready)
  alert, events = low_event(ready)
  p = DefenderPublishedAudio(ready[0], ready[3], clock=lambda: NOW + 350_000_000)
  assert p.select(alert, events, LiveAudio(ready[3], p.clock())) == log.SelfdriveState.AudibleAlert.none
  ready[3][ENABLED] = False
  original = ready[3].get
  checked = []
  def get(key, *args):
    checked.append(p.select(alert, events, LiveAudio(ready[3], p.clock())))
    return original(key, *args)
  ready[3].get = get
  p.read_params()
  assert all(x == log.SelfdriveState.AudibleAlert.none for x in checked)
  assert p.select(alert, events, LiveAudio(ready[3], p.clock())) == alert.audible_alert


@pytest.mark.parametrize('phase', [0, 10, 25, 49])
def test_background_phase_preserves_original_short_source_deadline(ready, phase):
  from openpilot.selfdrive.car.landrover.warning_audio import AudioRoutePublisher, ROUTE
  standby(ready)
  alert, events = low_event(ready)
  params = ready[3]
  grant = deepcopy(params[ROUTE]['routing'])
  clock = NS(ns=NOW + 350_000_000)
  p = DefenderPublishedAudio(ready[0], params, clock=lambda: clock.ns)
  writer = AudioRoutePublisher(params, NOW)
  reads = 0
  for ms in range(350, 2350):
    clock.ns = NOW + ms * 1_000_000
    if ms % 11 == 0:  # Producer jitter; source lease has only 150ms left.
      grant.update(observedNs=clock.ns, validUntilNs=clock.ns + 150_000_000)
      writer.publish(dict(grant), None, clock.ns)
    if ms % 50 == phase:
      p.read_params()
      reads += 1
    if ms >= 450:
      assert p.select(alert, events, LiveAudio(ready[3], p.clock())) == log.SelfdriveState.AudibleAlert.none
      assert p.routing.mute_until <= p.routing.route['routing']['validUntilNs']
  assert reads == 40
