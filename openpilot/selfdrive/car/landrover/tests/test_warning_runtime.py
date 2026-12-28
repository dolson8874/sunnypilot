"""Existing typed alert/event inputs, independent freshness and PC priority."""
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from opendbc.car.landrover.warning_runtime import WarningProposal, Sound
from opendbc.car.landrover.tests.test_adas_restart_trial import fixture, receive, context
from openpilot.selfdrive.car.landrover.warning_runtime import WarningInputPreparation


class SM(dict):
  def all_checks(self, keys):
    return self.valid


def inputs(event='belowSteerSpeed', alert='belowSteerSpeed/warning', *, stamp=100):
  sm = SM(onroadEvents=[log.OnroadEvent(name=event)] if event else [], selfdriveState=log.SelfdriveState(alertType=alert))
  sm.logMonoTime = dict(onroadEvents=stamp, selfdriveState=stamp)
  sm.valid = True
  return sm


def preparation():
  return WarningInputPreparation(WarningProposal(low_pulse_ns=50, repeat_bound_ns=100),
                                 started_ns=1, event_max_age_ns=1500, alert_max_age_ns=200)


def test_one_hz_events_are_not_given_the_fast_alert_deadline():
  p, sm = preparation(), inputs()
  first = p.prepare(sm, 100, source_epoch=1, onroad=True).warning
  assert first.sound == Sound.A_ONCE
  # Event source remains at100; selected alert continues updating.
  sm.logMonoTime['selfdriveState'] = 500
  assert p.prepare(sm, 500, source_epoch=1, onroad=True).reason == 'CONSUMED_UNTIL_CLEAR'
  sm['onroadEvents'] = [];sm['selfdriveState'].alertType = ''
  sm.logMonoTime = dict(onroadEvents=501, selfdriveState=501)
  assert p.prepare(sm, 501, source_epoch=1, onroad=True).warning is None
  sm['onroadEvents'] = [log.OnroadEvent(name='belowSteerSpeed')];sm['selfdriveState'].alertType = 'belowSteerSpeed/warning'
  sm.logMonoTime = dict(onroadEvents=502, selfdriveState=502)
  assert p.prepare(sm, 502, source_epoch=1, onroad=True).warning.sound_event != first.sound_event


@pytest.mark.parametrize('which', ['events', 'alert', 'invalid', 'future', 'preboot', 'missing', 'offroad', 'too_many'])
def test_bad_source_preempts_pending_trial_without_delayed_resumption(which):
  p, sm = preparation(), inputs('', '')
  x = fixture();receive(x, 0, 101);assert receive(x, 1, 102)
  onroad = True;now = 103
  if which == 'events': sm.logMonoTime['onroadEvents'] = -1400
  elif which == 'alert': sm.logMonoTime['selfdriveState'] = -100
  elif which == 'invalid': sm.valid = False
  elif which == 'future': sm.logMonoTime['selfdriveState'] = 104
  elif which == 'preboot': sm.logMonoTime['onroadEvents'] = 0
  elif which == 'missing': del sm['selfdriveState']
  elif which == 'offroad': onroad = False
  else: sm['onroadEvents'] = [log.OnroadEvent(name='belowSteerSpeed')] * 65
  result = p.prepare(sm, now, source_epoch=1, onroad=onroad, adas=x, context=context())
  assert result.adas is None and not x.armed
  assert x.tick(104, context()) is None


@pytest.mark.parametrize('selected', ['belowSteerSpeed/warning', 'fcw/permanent', 'steerUnavailable/immediateDisable'])
def test_selected_warning_discards_trial_even_when_not_in_vehicle_mapping(selected):
  p, sm = preparation(), inputs(alert=selected)
  x = fixture();receive(x, 0, 101);assert receive(x, 1, 102)
  assert p.prepare(sm, 103, source_epoch=1, onroad=True, adas=x, context=context()).adas is None
  assert not x.armed


def test_empty_alerts_only_prepare_existing_trial_not_consume_or_transmit_it():
  p, sm = preparation(), inputs('', '')
  x = fixture();receive(x, 0, 101);first = receive(x, 1, 102)
  result = p.prepare(sm, 103, source_epoch=1, onroad=True, adas=x, context=context())
  assert result.adas == first and x.pending == first
  assert x.take_attempt(104, context()) == first
  assert x.take_attempt(105, context()) is None


def test_capnp_unknown_event_and_selected_visual_do_not_become_a_hands_warning():
  p, sm = preparation(), inputs('steerSaturated', 'steerSaturated/warning')
  assert p.prepare(sm, 100, source_epoch=1, onroad=True).warning is None
  sm['selfdriveState'] = NS(alertType=None)
  assert p.prepare(sm, 101, source_epoch=1, onroad=True).warning is None


def test_epoch_is_an_identity_not_an_input_timestamp():
  p, sm = preparation(), inputs()
  first = p.prepare(sm, 100, source_epoch=100_000, onroad=True).warning
  assert first is not None
  assert p.prepare(sm, 101, source_epoch=200_000, onroad=True).warning is None


def test_separate_service_update_with_same_maximum_time_is_not_a_conflict():
  p, sm = preparation(), inputs('', 'belowSteerSpeed/warning')
  sm.logMonoTime['selfdriveState'] = 200
  assert p.prepare(sm, 200, source_epoch=1, onroad=True).warning is None
  # Event150 arrives after selected alert200; max alone would still be200.
  sm['onroadEvents'] = [log.OnroadEvent(name='belowSteerSpeed')]
  sm.logMonoTime['onroadEvents'] = 150
  warning = p.prepare(sm, 201, source_epoch=1, onroad=True).warning
  assert warning is not None and warning.start_sound
  # A later fast alert must not hide rollback of the slow source.
  sm.logMonoTime = dict(onroadEvents=140, selfdriveState=210)
  assert p.prepare(sm, 210, source_epoch=1, onroad=True).reason == 'OLD_OBSERVATION'
