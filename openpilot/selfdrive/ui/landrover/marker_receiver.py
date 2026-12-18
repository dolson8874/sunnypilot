"""Private read-only radar observer. No UI imports, CAN publisher or control API.

The inherited socketpair is the only IPC endpoint. Pickle is used only between
our own parent/child, never on a named socket or for externally supplied data.
Raw CAN is ordered; only assembled observer snapshots may be coalesced/dropped.
"""

# Scheduler/affinity setup intentionally precedes native library imports.
from collections import Counter
from itertools import islice
import os
import pickle
import select
import socket
import sys
import time


def configure_background(cpus):
  # Restore the pre-renderer permitted mask, as the existing video worker does.
  # Do not assign control/model cores or change the UI's FIFO/core5 policy.
  os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
  os.sched_setaffinity(0, set(cpus))
  return {'pid': os.getpid(), 'affinity': sorted(os.sched_getaffinity(0)), 'scheduler': os.sched_getscheduler(0), 'clock': 'CLOCK_MONOTONIC'}


# Configure before importing numpy/DBC/messaging so native helper threads also
# inherit the background mask rather than the renderer's single core.
BOOT_STATUS = configure_background([int(cpu) for cpu in sys.argv[2].split(',')]) if __name__ == '__main__' else None

from capnp import KjException

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.onroad.defender_radar import RadarMarkerScans
from openpilot.selfdrive.ui.onroad.defender_radar import MAX_RECEIVE_GAP_NS
from openpilot.selfdrive.ui.landrover.radar_motion import Motion, MotionEstimator
from openpilot.selfdrive.ui.landrover.marker_pending import PendingDisplay
from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.radar_dbc import RADAR_BUS

CAN_FRAMES_PER_STEP = 64
PUBLISH_NS = 50_000_000
MOTION_POLL_S = 0.02
MAX_PACKET = 128 << 10
MAX_DRAIN = 16
IPC_VERSION = 3  # Pending display retirement: mixed parent/child policies fail closed.


def consume_can(decoder, msg, stopped=lambda: False):
  start = time.monotonic_ns()
  iterator = iter(msg.can) if msg.valid else iter(())
  first = True
  while not stopped():
    chunk = list(islice(iterator, CAN_FRAMES_PER_STEP))
    if not chunk and not first:
      break
    first = False
    decoder.receive_counts['can_frames'] += len(chunk)
    decoder.receive_counts['max_can_frames_per_step'] = max(decoder.receive_counts['max_can_frames_per_step'], len(chunk))
    frames = [CanData(m.address, m.dat, m.src) for m in chunk if m.src == RADAR_BUS and m.address in decoder.decoder.layout.messages]
    decoder.update(msg.logMonoTime, frames, processed_ns=time.monotonic_ns())
    decoder.receive_counts['invalid_events'] += int(not msg.valid)
    if len(chunk) < CAN_FRAMES_PER_STEP:
      break
    decoder.receive_counts['scheduling_yields'] += 1
    time.sleep(0)
  decoder.receive_counts['events'] += 1
  decoder.receive_counts['max_process_duration_ns'] = max(decoder.receive_counts['max_process_duration_ns'], time.monotonic_ns() - start)


def send_snapshot(channel, packet, counts):
  data = pickle.dumps(packet, protocol=5)
  if len(data) > MAX_PACKET:
    counts['oversize'] += 1
    return
  try:
    channel.send(data, socket.MSG_DONTWAIT)
    counts['sent'] += 1
    return True
  except BlockingIOError:
    counts['snapshot_drops'] += 1  # Never block CAN on a slow/hidden/dead UI.
  return False


def receive_latest(channel):
  latest = None
  for _ in range(MAX_DRAIN):
    try:
      data, _, flags, _ = channel.recvmsg(MAX_PACKET, 0, socket.MSG_DONTWAIT)
    except BlockingIOError:
      break
    if not data:
      raise EOFError('Marker receiver closed')
    if flags & socket.MSG_TRUNC:
      raise ValueError('Oversize marker IPC')
    packet = pickle.loads(data)
    if not isinstance(packet, tuple) or len(packet) != 6 or packet[0] != IPC_VERSION:
      raise ValueError('Unsupported marker IPC')
    latest = packet
    channel.send(b'1', socket.MSG_DONTWAIT)  # One snapshot credit, never raw CAN.
  return latest


def poll_motion(sm, estimator, previous):
  start = time.monotonic_ns()
  try:
    sm.update(0)
    value = estimator.update(sm, time.monotonic_ns())
  except (ValueError, TypeError, OverflowError, AttributeError, KeyError, RuntimeError, KjException):
    value = Motion(time_ns=time.monotonic_ns(), reason='MOTION_OBSERVER_ERROR')
  end = time.monotonic_ns()
  gap = start - previous['started_ns'] if previous else None
  return value, {
    'started_ns': start,
    'finished_ns': end,
    'duration_ns': end - start,
    'poll_gap_ns': gap,
    'max_poll_gap_ns': max(previous.get('max_poll_gap_ns', 0), gap or 0),
    'period_s': MOTION_POLL_S,
    'clock': 'CLOCK_MONOTONIC',
    'last_input_reason': value.reason,
  }


class OrderedReceiver:
  def __init__(self):
    self.decoder = RadarMarkerScans()
    self.pending_display = PendingDisplay()
    self.counts = Counter()
    self.catching_up = False

  def consume(self, msg, now_ns):
    self.counts['last_input_event_ns'] = msg.logMonoTime
    self.counts['last_input_age_ns'] = now_ns - msg.logMonoTime
    self.counts['max_input_age_ns'] = max(self.counts['max_input_age_ns'], now_ns - msg.logMonoTime)
    if now_ns - msg.logMonoTime > MAX_RECEIVE_GAP_NS:
      self.counts['expired_input_events'] += 1
      self.counts['expired_input_frames'] += len(msg.can)
      if not self.catching_up:
        previous = self.decoder
        self.decoder = RadarMarkerScans()
        self.decoder.decoder.result_counts.update(previous.decoder.result_counts)
        self.decoder.receive_counts.update(previous.receive_counts)
        self.counts['stream_epoch'] += 1
        self.counts['backlog_resets'] += 1
      self.catching_up = True
    else:
      self.catching_up = False
      consume_can(self.decoder, msg)

  def snapshot(self, now_ns):
    self.decoder.expire_display(now_ns)
    return self.pending_display.snapshot(self.decoder, now_ns)


def run(channel, cpus):
  status = BOOT_STATUS or configure_background(cpus)
  channel.setblocking(False)
  core, estimator = OrderedReceiver(), MotionEstimator()
  try:
    sm = messaging.SubMaster(['carState', 'deviceMotion', 'extrinsicsCalibration'])
  except (OSError, RuntimeError, KeyError, KjException):
    sm = None
  sock = messaging.sub_sock('can', timeout=5)
  counts = core.counts
  motion, poll = Motion(reason='MOTION_OBSERVER_UNAVAILABLE'), {}
  published = polled = 0
  credit = True
  cpu_start, wall_start = time.process_time_ns(), time.monotonic_ns()
  while True:
    # EOF also stops an orphan if UI crashes. No signal/manager state is changed.
    if select.select([channel], [], [], 0)[0]:
      try:
        reply = channel.recv(MAX_DRAIN)
      except ConnectionResetError:
        return
      if not reply:
        return
      credit = True
    now = time.monotonic_ns()
    if now - polled >= int(MOTION_POLL_S * 1e9):
      if sm is not None:
        motion, poll = poll_motion(sm, estimator, poll)
      polled = now
    # Poll motion and shutdown between every bounded Event, not after queue drain.
    msg = messaging.recv_one(sock)
    if msg is not None:
      begin = time.process_time_ns()
      # Drop only already un-displayable observer input, never latest-only CAN
      # conflation. Restart the assembler/history once, then require fresh scans.
      # Original pandad, loggerd and vehicle consumers are completely untouched.
      core.consume(msg, time.monotonic_ns())
      counts['decode_cpu_ns'] += time.process_time_ns() - begin
    now = time.monotonic_ns()
    if now - published >= PUBLISH_NS:
      begin = time.process_time_ns()
      snapshot = (*core.snapshot(now), (status['pid'], wall_start, counts['stream_epoch']))
      report = {
        'ipc_version': IPC_VERSION,
        **status,
        **counts,
        'started_ns': wall_start,
        'published_ns': now,
        'cpu_ns': time.process_time_ns() - cpu_start,
        'elapsed_ns': now - wall_start,
        'semantics': 'observer process CPU; snapshot drops are not raw CAN loss',
      }
      if credit:
        credit = not send_snapshot(channel, (IPC_VERSION, now, snapshot, motion, poll, report), counts)
      else:
        counts['snapshot_coalesced'] += 1
      counts['publish_cpu_ns'] += time.process_time_ns() - begin
      published = now


if __name__ == '__main__':
  with socket.socket(fileno=int(sys.argv[1])) as endpoint:
    try:
      run(endpoint, [int(cpu) for cpu in sys.argv[2].split(',')])
    except (BrokenPipeError, ConnectionResetError):
      pass
