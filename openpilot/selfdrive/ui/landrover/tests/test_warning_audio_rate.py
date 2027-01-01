"""Run soundd's actual control loop with simulated messages and no audio device."""
from contextlib import nullcontext
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.car.landrover.tests.test_warning_test import Store
from openpilot.selfdrive.car.landrover.tests.live_audio import LiveAudio
from openpilot.selfdrive.car.landrover.warning_audio import ENABLED, LEASE_NS, ROUTE
from openpilot.selfdrive.car.landrover.warning_test_diagnostics import WarningAudioDiagnostics
from openpilot.selfdrive.ui import soundd
from openpilot.selfdrive.car.landrover.published_warning_audio import DefenderPublishedAudio
from openpilot.selfdrive.selfdrived.events import Events
from opendbc.car.landrover.values import CAR


@pytest.mark.parametrize('case', ('healthy', 'invalid', 'stale', 'expired', 'different_alert', 'disabled'))
def test_twenty_hz_loop_plays_the_published_sound_without_callback_muting(monkeypatch, case):
  class EndLoop(Exception):
    pass

  clock = SimpleNamespace(ns=10_000_000_000, ticks=0)
  params = Store(IsOffroad=False)
  sound = soundd.Soundd.__new__(soundd.Soundd)
  sound.enabled = False  # Quiet Mode disabled, as for ordinary prompt playback.
  selector = DefenderPublishedAudio(SimpleNamespace(brand='landrover', carFingerprint=CAR.LANDROVER_DEFENDER_2023, passive=False),
                                     params, clock=lambda: clock.ns)
  selector.routing.diagnostics = WarningAudioDiagnostics(logger=lambda *args, **kwargs: None)
  sound.current_alert = soundd.AudibleAlert.none
  sound.current_sound_frame = 0
  sound.current_volume = 0.5
  sound.pending_stop = False
  sound.selfdrive_timeout_alert = False
  # Test amplitudes only; do not load or play a sound file.
  sound.loaded_sounds = {soundd.AudibleAlert.prompt: np.ones(soundd.SAMPLE_RATE, dtype=np.float32)}
  sound.load_param = lambda: None
  stream = SimpleNamespace(samplerate=48000, channels=1, dtype='float32', device='mock', blocksize=4096, active=True)
  sound.get_stream = lambda sd: nullcontext(stream)
  real_submaster = messaging.SubMaster
  observations = []

  def subscribers(services, **kwargs):
    sm = real_submaster(services, **kwargs)

    def update(timeout):
      now = clock.ns
      msg = messaging.new_message('selfdriveState')
      msg.logMonoTime = now - (300_000_000 if case == 'stale' else 0)
      msg.valid = case != 'invalid'
      msg.selfdriveState.alertType = 'fcw/permanent' if case == 'different_alert' else 'belowSteerSpeed/warning'
      params[ENABLED] = case != 'disabled'
      observed = now - (300_000_000 if case == 'stale' else 0)
      grant = {'observedNs': observed, 'firmwareIdentity': [2, 0, 0, 13], 'allowed': ['belowSteerSpeed/warning'],
               'validUntilNs': now - 1 if case == 'expired' else observed + LEASE_NS}
      params[ROUTE] = {'version': 2, 'controllerStartNs': 1_000_000_000, 'publishedNs': observed,
                       'routing': None if case == 'invalid' else grant, 'receipt': None,
                       'basis': 'HOST_ROUTING_NOT_SPEAKER_ACK'}
      events = Events()
      events.add(getattr(soundd.log.OnroadEvent.EventName, msg.selfdriveState.alertType.split('/')[0]))
      alert = SimpleNamespace(alert_type=msg.selfdriveState.alertType, audible_alert=soundd.AudibleAlert.prompt)
      selector.read_params()  # Simulated 20Hz background snapshot, outside publication.
      msg.selfdriveState.alertSound = selector.select(alert, events, LiveAudio(params, now, valid=case != "invalid", stamp=msg.logMonoTime))
      sm.update_msgs(now / 1e9, [msg.as_reader()])

    sm.update = update
    return sm

  def observe(sm):
    soundd.Soundd.get_audible_alert(sound, sm)
    output = sound.get_sound_data(64)
    observations.append((sm.all_checks(['selfdriveState']), sm['selfdriveState'].alertSound.raw == soundd.AudibleAlert.none, bool(np.any(output))))

  class Ratekeeper:
    def __init__(self, rate):
      self.period_ns = round(1e9 / rate)

    def keep_time(self):
      clock.ns += self.period_ns
      clock.ticks += 1
      if clock.ticks == 16:
        raise EndLoop

  monkeypatch.setitem(sys.modules, 'sounddevice', SimpleNamespace())
  monkeypatch.setattr(soundd.micd, 'patch_sounddevice', lambda sd: None)
  monkeypatch.setattr(soundd.messaging, 'SubMaster', subscribers)
  monkeypatch.setattr(soundd, 'Ratekeeper', Ratekeeper)
  monkeypatch.setattr(soundd.time, 'monotonic_ns', lambda: clock.ns)
  monkeypatch.setattr(soundd.cloudlog, 'info', lambda *args: None)
  sound.get_audible_alert = observe
  with pytest.raises(EndLoop):
    sound.soundd_thread()
  assert clock.ns == 10_800_000_000  # Preserve the existing 20Hz control loop.
  assert not hasattr(sound, 'vehicle_warning_audio')
  if case == 'healthy':
    assert all(not audible for _, _, audible in observations)  # First PCM buffer, too.
  for checks, muted, audible in observations[3:]:
    assert checks == (case != 'invalid')
    assert muted == (case == 'healthy')
    assert audible == (case != 'healthy')
