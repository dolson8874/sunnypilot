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
from openpilot.selfdrive.ui.landrover.radar_motion import Motion, MotionEstimator, StationaryTrack, select_motion_target
from openpilot.selfdrive.ui.landrover.marker_pending import PendingDisplay, reject_pending_selection
from openpilot.selfdrive.ui.landrover.marker_stability import EmphasisTracker
from openpilot.selfdrive.ui.landrover.marker_scan_diagnostics import AcceptanceRecovery
from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.radar_dbc import RADAR_BUS

CAN_FRAMES_PER_STEP = 64
PUBLISH_NS = 50_000_000
MOTION_POLL_S = 0.02
MAX_PACKET = 128 << 10
MAX_DRAIN = 16
IPC_VERSION = 5  # Axis-aware assignment policy; mixed policies fail closed.


def consume_can(decoder, msg, stopped=lambda: False, after_step=None):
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
    if after_step is not None:
      after_step()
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
    try:
      packet = pickle.loads(data)
    except (pickle.PickleError, EOFError, ImportError, AttributeError, TypeError) as error:
      raise ValueError('Invalid marker IPC payload') from error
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
  def __init__(self, epoch=None):
    self.decoder = RadarMarkerScans()
    self.pending_display = PendingDisplay()
    self.counts = Counter()
    self.catching_up = False
    self.epoch = epoch
    self.motion = Motion()
    self.qualifier = EmphasisTracker()
    self.stationary = StationaryTrack()
    self.qualified_publication = None
    self.recovery = AcceptanceRecovery()

  def set_motion(self, motion):
    self.motion = motion
    if motion.reason not in (None, 'STOPPED_WITHOUT_RECENT_HEADING'):
      self.qualifier.clear(motion.reason)
      self.stationary.clear(motion.reason)

  def observe_accepted(self, now_ns):
    self.recovery.observe_result(self.decoder.decoder.last_result)
    publication = self.decoder.publication
    if publication is None or publication == self.qualified_publication:
      return
    self.qualified_publication = publication
    start = time.process_time_ns()
    snapshot = (*self.snapshot(now_ns), (*self.epoch, self.counts['stream_epoch']))
    decision = {}
    candidate, _ = select_motion_target(snapshot[0], self.motion, now_ns, decision=decision,
      stationary=self.stationary, lifecycles=snapshot[7], receipts=snapshot[1], continuity=snapshot[8].get('continuity', ()))
    candidate = reject_pending_selection(candidate, snapshot, decision, stationary=self.stationary)
    self.qualifier.update(candidate, snapshot, now_ns)
    self.recovery.observe_acceptance(publication, self.qualifier.report, now_ns, decision)
    self.counts['qualified_scans'] += 1
    self.counts['qualification_cpu_ns'] += time.process_time_ns()-start

  def qualification(self):
    # No target/coordinate cache crosses this boundary. UI must select and
    # validate its current candidate against this exact accepted publication.
    fields = ('key', 'publication', 'count', 'first_eligible_ns', 'first_eligible_closed_ns',
              'first_emphasized_ns', 'confirmation_delay_ns', 'candidate_slot', 'reason')
    return {'revision': 2, 'source': 'normal_accepted_receiver_scans',
            **{key: self.qualifier.report.get(key) for key in fields}}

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
        self.qualifier.clear('SOURCE_EPOCH_CHANGED')
        self.stationary.clear('SOURCE_EPOCH_CHANGED')
        self.qualified_publication = None
        self.recovery = AcceptanceRecovery()
      self.catching_up = True
    else:
      self.catching_up = False
      consume_can(self.decoder, msg, after_step=(lambda: self.observe_accepted(time.monotonic_ns())) if self.epoch else None)

  def snapshot(self, now_ns):
    self.decoder.expire_display(now_ns)
    snapshot = self.pending_display.snapshot(self.decoder, now_ns)
    snapshot[8]['acceptance_recovery'] = self.recovery.report()
    return snapshot


def run(channel, cpus):
  status = BOOT_STATUS or configure_background(cpus)
  channel.setblocking(False)
  cpu_start, wall_start = time.process_time_ns(), time.monotonic_ns()
  core, estimator = OrderedReceiver((status['pid'], wall_start)), MotionEstimator()
  try:
    sm = messaging.SubMaster(['carState', 'deviceMotion', 'extrinsicsCalibration'])
  except (OSError, RuntimeError, KeyError, KjException):
    sm = None
  sock = messaging.sub_sock('can', timeout=5)
  counts = core.counts
  motion, poll = Motion(reason='MOTION_OBSERVER_UNAVAILABLE'), {}
  published = polled = 0
  credit = True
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
        core.set_motion(motion)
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
      # Refresh immediately before handoff, not only before the CAN decode step.
      if sm is not None:
        motion, poll = poll_motion(sm, estimator, poll)
        core.set_motion(motion)
        polled = time.monotonic_ns()
      now = time.monotonic_ns()
      snapshot = (*core.snapshot(now), (status['pid'], wall_start, counts['stream_epoch']), core.qualification())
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
