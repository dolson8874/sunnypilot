"""Bounded journal bridge. Only its existing background thread pickles objects.

A private inherited socket is never exposed as a named/external endpoint.
The child owns JSON conversion, compression, files and retention. CAN decoding
stays in its own existing observer and cannot be stalled by journal work.
"""
import json
import pickle
import queue
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import Counter
from dataclasses import asdict

from openpilot.common.basedir import BASEDIR
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.landrover.marker_journal import DIRECTORY, JournalProfile
from openpilot.selfdrive.ui.landrover.marker_process import BACKGROUND_AFFINITY
from openpilot.selfdrive.ui.landrover.marker_runtime import configure_background
from openpilot.selfdrive.ui.landrover.marker_journal_transport import BRIDGE_REVISION, Receipts, sample_due, compact_pending

MAX_PENDING_BYTES = 2 << 20


class JournalProcess:
  def __init__(self, *, directory=DIRECTORY, profile=JournalProfile(), route=None):
    self.directory, self.profile, self.route = str(directory), profile, route
    self._queue = queue.Queue(maxsize=profile.queue_size)
    self._stop = threading.Event()
    self._thread = self.process = self.channel = None
    self.counts = Counter()
    self.last_error = None
    self.state = 'stopped'

  def start(self):
    if self._thread is None:
      self.state = 'starting'
      self._thread = threading.Thread(target=self._run, name='marker_journal_bridge', daemon=True)
      self._thread.start()

  def submit(self, pending):
    if pending is None or self._stop.is_set() or self.last_error:
      self.counts['disabled_samples'] += 1
      return False
    try:
      self._queue.put_nowait(pending)
      return True
    except queue.Full:
      self.counts['queue_drops'] += 1
      return False

  def report(self):
    return {'revision': BRIDGE_REVISION, 'state': self.state, 'counts': dict(self.counts), 'error': self.last_error,
            'pid': self.process.pid if self.process is not None else None}

  def _receipt(self, receipts, channel):
    cpu, wall = time.thread_time_ns(), time.perf_counter_ns()
    try:
      value = receipts.read(channel)
      if value is not None:
        if value[1] > self.counts['sent']:
          raise ValueError('Journal receipt ahead of input')
        self.counts['acknowledged_inputs'] = value[1]
      return value
    finally:
      self.counts['receipt_cpu_ns'] += time.thread_time_ns()-cpu
      self.counts['receipt_wall_ns'] += time.perf_counter_ns()-wall

  def _run(self):
    parent = child = None
    try:
      configure_background(BACKGROUND_AFFINITY)
      parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
      parent.settimeout(1.)  # Off the UI; a partial write is fatal, never retried.
      config = json.dumps({'directory': self.directory, 'profile': asdict(self.profile), 'route': self.route, 'bridge_revision': BRIDGE_REVISION})
      self.process = subprocess.Popen(
        [sys.executable, '-m', 'openpilot.selfdrive.ui.landrover.marker_journal_worker',
         str(child.fileno()), ','.join(map(str, sorted(BACKGROUND_AFFINITY))), config],
        cwd=BASEDIR, pass_fds=(child.fileno(),), stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
      child.close()
      child = None
      self.channel, self.state = parent, 'running'
      receipts = Receipts()
      while not self._stop.is_set() or not self._queue.empty():
        receipt = self._receipt(receipts, parent)
        if self.process.poll() is not None:
          raise RuntimeError(f'Journal worker exited {self.process.returncode}')
        try:
          pending = self._queue.get(timeout=.02)
        except queue.Empty:
          continue
        receipt = self._receipt(receipts, parent)
        cpu, wall = time.thread_time_ns(), time.perf_counter_ns()
        try:
          # Use ONLY the worker's actual result with no later input in flight.
          # A delayed/absent receipt falls back to normal worker selection.
          if (receipt is not None and receipt[1] == self.counts['sent']
              and pending[1][0] is not None and not sample_due(pending, self.profile, receipt[2], receipt[3])):
            self.counts['coalesced_draws'] += 1
            continue
          pending, (events, projections) = compact_pending(pending, receipt)
          self.counts['history_events_pruned'] += events
          self.counts['history_projections_pruned'] += projections
        except (TypeError, ValueError, IndexError, KeyError, AttributeError):
          # Optimization failure must still reach the existing serializer and
          # per-record error handling, with the original handoff intact.
          self.counts['compaction_fallbacks'] += 1
        finally:
          self.counts['prepare_cpu_ns'] += time.thread_time_ns()-cpu
          self.counts['prepare_wall_ns'] += time.perf_counter_ns()-wall
        cpu, wall = time.thread_time_ns(), time.perf_counter_ns()
        try:
          data = pickle.dumps((pending, dict(self.counts)), protocol=5)
        except Exception:
          self.counts['serialization_errors'] += 1
          continue
        self.counts['pickle_cpu_ns'] += time.thread_time_ns()-cpu
        self.counts['pickle_wall_ns'] += time.perf_counter_ns()-wall
        if len(data) > MAX_PENDING_BYTES:
          self.counts['oversize_inputs'] += 1
          continue
        self.counts['max_packet_bytes'] = max(self.counts['max_packet_bytes'], len(data))
        cpu, wall = time.thread_time_ns(), time.perf_counter_ns()
        parent.sendall(struct.pack('!I', len(data))+data)
        self.counts['send_cpu_ns'] += time.thread_time_ns()-cpu
        self.counts['send_wall_ns'] += time.perf_counter_ns()-wall
        self.counts['sent'] += 1
      final_counts = pickle.dumps((None, dict(self.counts)), protocol=5)
      parent.sendall(struct.pack('!I', len(final_counts))+final_counts+struct.pack('!I', 0))
      self.state = 'draining'
      parent.shutdown(socket.SHUT_WR)
      # A normal child drains all complete frames, closes gzip and marks its
      # own route manifest. No device/manager/control process is touched.
      until = time.monotonic()+1.
      while self.process.poll() is None:
        self._receipt(receipts, parent)
        if time.monotonic() >= until:
          raise subprocess.TimeoutExpired('Journal drain', 1.)
        time.sleep(.005)
      self._receipt(receipts, parent)
      if self.process.returncode:
        raise RuntimeError(f'Journal worker exit {self.process.returncode}')
      self.state = 'stopped'
    except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as error:
      self.last_error = f'{type(error).__name__}: {error}'[:512]
      self.counts['worker_errors'] += 1
      self.state = 'failed'
      cloudlog.event('defender_marker_journal_bridge_stopped', error=True, reason=self.last_error,
                     counters=dict(self.counts))
    finally:
      for endpoint in (parent, child):
        if endpoint is not None:
          endpoint.close()
      self.channel = None
      if self.process is not None and self.process.poll() is None:
        self.process.terminate()
        try:
          self.process.wait(timeout=.2)
        except subprocess.TimeoutExpired:
          self.process.kill()
          self.process.wait(timeout=.2)

  def close(self):
    self._stop.set()
    if self._thread is not None:
      self._thread.join(timeout=2.)
      if self._thread.is_alive():
        self.counts['shutdown_pending'] = self._queue.qsize()+1
        self.last_error = self.last_error or 'Journal shutdown deadline'
        # Closing only our private socket wakes a stuck bridge/child. Waiting
        # and cleanup remain on that daemon bridge, never the drawing thread.
        if self.channel is not None:
          try:
            self.channel.shutdown(socket.SHUT_RDWR)
          except OSError:
            pass
