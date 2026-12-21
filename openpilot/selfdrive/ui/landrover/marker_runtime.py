"""Existing background policy for private marker workers; no UI/core changes."""
import os


def configure_background(cpus):
  os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
  os.sched_setaffinity(0, set(cpus))
  return {'pid': os.getpid(), 'affinity': sorted(os.sched_getaffinity(0)),
          'scheduler': os.sched_getscheduler(0), 'clock': 'CLOCK_MONOTONIC'}
