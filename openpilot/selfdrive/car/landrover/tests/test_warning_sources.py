"""Warning-source lifetime with card's disabled cyclic GC; no device access."""
import itertools
import json
import subprocess
import sys
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.car.landrover.vehicle_warning import VehicleWarningBridge


class Source(dict):
  def __init__(self, **data):
    super().__init__(data)
    self.logMonoTime = {}
    self.valid = self.alive = True
    self.polls = []

  def update(self, timeout):
    self.polls.append(timeout)

  def all_alive(self, keys):
    return self.alive

  def all_valid(self, keys):
    return self.valid

  def all_checks(self, keys):
    return self.valid and self.alive


def sources():
  events = Source(onroadEvents=[])
  events.logMonoTime = {'onroadEvents': 10}
  alerts = Source(selfdriveState=NS(alertType='belowSteerSpeed/warning'))
  alerts.logMonoTime = {'selfdriveState': 20}
  bridge = VehicleWarningBridge.__new__(VehicleWarningBridge)
  bridge.alert_source = alerts
  return bridge, events, alerts


@pytest.mark.parametrize('alive,valid,alert_valid', list(itertools.product((False, True), repeat=3)))
def test_source_validity_stays_live_with_separate_streams(alive, valid, alert_valid):
  bridge, events, alerts = sources()
  events.alive, events.valid, alerts.valid = alive, valid, alert_valid
  view = bridge._sources(events)
  assert view.all_checks(['onroadEvents', 'selfdriveState']) == (alive and valid and alert_valid)
  events.alive = events.valid = alerts.valid = True
  assert view.all_checks([])
  alerts.alive = False
  assert not view.all_checks([])


def test_each_view_preserves_source_timestamps_and_reads_current_payloads():
  bridge, events, alerts = sources()
  first = bridge._sources(events)
  events.logMonoTime['onroadEvents'] = 30
  alerts.logMonoTime['selfdriveState'] = 40
  events['onroadEvents'] = [NS(name='driverDistracted')]
  alerts['selfdriveState'] = NS(alertType='driverDistracted/warning')
  second = bridge._sources(events)
  assert first.logMonoTime == {'onroadEvents': 10, 'selfdriveState': 20}
  assert second.logMonoTime == {'onroadEvents': 30, 'selfdriveState': 40}
  assert first['onroadEvents'] is second['onroadEvents'] is events['onroadEvents']
  assert first['selfdriveState'] is second['selfdriveState'] is alerts['selfdriveState']
  assert alerts.polls == [0, 0]
  with pytest.raises(KeyError):
    second['missing']


def test_alert_subscription_is_created_once_and_polled_before_timestamps(monkeypatch):
  from openpilot.cereal import messaging
  bridge, events, alerts = sources()
  bridge.alert_source = None
  subscriptions = []

  def subscribe(keys):
    subscriptions.append(keys)
    return alerts

  def poll(timeout):
    assert timeout == 0
    alerts.logMonoTime['selfdriveState'] += 1

  alerts.update = poll
  monkeypatch.setattr(messaging, 'SubMaster', subscribe)
  first, second = bridge._sources(events), bridge._sources(events)
  assert subscriptions == [['selfdriveState']]
  assert first.logMonoTime['selfdriveState'] == 21 and second.logMonoTime['selfdriveState'] == 22


def test_repeated_views_release_sources_without_cyclic_gc():
  # A separate interpreter keeps GC policy changes out of pytest and other
  # tests. gc.collect is forbidden during the measured real-time-like calls.
  probe = '''
import gc,json,tracemalloc,weakref
from openpilot.selfdrive.car.landrover.vehicle_warning import VehicleWarningBridge
class Holder:
 def __init__(self,**values):self.__dict__.update(values)
bridge=VehicleWarningBridge.__new__(VehicleWarningBridge)
events=Holder(logMonoTime={'onroadEvents':1})
alerts=Holder(logMonoTime={'selfdriveState':2},update=lambda timeout:None)
bridge.alert_source=alerts
for _ in range(100):view=bridge._sources(events)
del view
gc.collect()
gc.disable()
def forbidden():raise AssertionError('No forced GC in the warning path')
gc.collect=forbidden
tracemalloc.start()
for i in range(50000):
 view=bridge._sources(events)
 if i==9999:early=tracemalloc.get_traced_memory()[0]
late=tracemalloc.get_traced_memory()[0]
assert not gc.isenabled()
print(json.dumps({'growth':late-early,'retained':late}))
event_ref,alert_ref=weakref.ref(events),weakref.ref(alerts)
del view,bridge,events,alerts
assert event_ref() is None and alert_ref() is None
'''
  result = subprocess.run([sys.executable, '-c', probe], text=True, capture_output=True, timeout=20)
  assert result.returncode == 0, result.stderr
  measured = json.loads(result.stdout)
  assert measured['growth'] < 256 * 1024, measured
  assert measured['retained'] < 512 * 1024, measured
