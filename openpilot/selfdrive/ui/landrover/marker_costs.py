"""Bounded CPU/wall accounting and immutable journal-context capture cadence."""
from functools import wraps
import time


class MarkerCosts:
  phases = ('surrounding', 'comparison', 'record')

  def __init__(self, phases=None):
    self.values = {name: [0, 0, 0] for name in (phases or self.phases)}

  def record(self, name, cpu_ns, wall_ns):
    row = self.values[name]
    row[0] += 1
    row[1] += cpu_ns
    row[2] += wall_ns

  def call(self, name, function, *args, **kwargs):
    cpu, wall = time.thread_time_ns(), time.perf_counter_ns()
    try:
      return function(*args, **kwargs)
    finally:
      self.record(name, time.thread_time_ns()-cpu, time.perf_counter_ns()-wall)

  def snapshot(self):
    return tuple((name, *row) for name, row in self.values.items())


def costed(name):
  def decorate(function):
    @wraps(function)
    def call(self, *args, **kwargs):
      cpu, wall = time.thread_time_ns(), time.perf_counter_ns()
      try:
        return function(self, *args, **kwargs)
      finally:
        self._phase_costs.record(name, time.thread_time_ns()-cpu, time.perf_counter_ns()-wall)
    return call
  return decorate


class CaptureCadence:
  period_ns = 100_000_000  # The existing downstream maximum handoff rate.

  def __init__(self):
    self.at = None
    self.captured = self.coalesced = 0

  def due(self, now_ns, *, force=False):
    if force or self.at is None or now_ns < self.at or now_ns-self.at >= self.period_ns:
      self.at = now_ns
      self.captured += 1
      return True
    self.coalesced += 1
    return False
