"""Lifecycle of the private radar observer; all waits run off the UI thread."""

import os
import select
import socket
import subprocess
import sys
import threading
import time

from openpilot.common.basedir import BASEDIR
from openpilot.selfdrive.ui.landrover.marker_receiver import receive_latest

# Captured on UI import, before ui.main pins its Python threads to renderer5.
# Same policy as the existing screen recorder, with a separate interpreter/GIL.
BACKGROUND_AFFINITY = frozenset(os.sched_getaffinity(0))


class MarkerProcess:
  def __init__(self):
    self.process = None
    self.channel = None
    self.starts = 0
    self.retry_at = 0
    self.last_error = None
    self.observation = (None, 0)
    self.receive_error = None
    self._receive_lock = threading.Lock()

  @property
  def latest(self):
    return self.observation[0]

  def receive_nowait(self):
    """Bounded UI handoff; never wait for the diagnostics/journal worker."""
    if not self._receive_lock.acquire(blocking=False):
      return None
    try:
      if self.channel is None or self.receive_error is not None:
        return None
      try:
        packet = receive_latest(self.channel)
      except (OSError, ValueError, EOFError) as error:
        # Cleanup/restart belongs to poll(), never the drawing thread.
        self.observation = (None, 0)
        self.receive_error = error
        return None
      if packet is not None:
        self.observation = (packet, time.monotonic_ns())
      return packet
    finally:
      self._receive_lock.release()

  @property
  def restarts(self):
    return max(0, self.starts - 1)

  def poll(self, stop):
    if self.receive_error is not None:
      error = self.receive_error
      self.close()
      raise RuntimeError('Marker receiver read failed') from error
    if self.process is not None and self.process.poll() is not None:
      code = self.process.returncode
      self.close()
      self.last_error = f'exit {code}'
      self.retry_at = time.monotonic() + min(5.0, self.restarts + 1)
      raise RuntimeError(f'Marker receiver {self.last_error}')
    if self.process is None:
      if stop.is_set() or time.monotonic() < self.retry_at:
        stop.wait(0.02)
        return None
      parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
      try:
        self.process = subprocess.Popen(
          [sys.executable, '-m', 'openpilot.selfdrive.ui.landrover.marker_receiver', str(child.fileno()), ','.join(map(str, sorted(BACKGROUND_AFFINITY)))],
          cwd=BASEDIR,
          pass_fds=(child.fileno(),),
          stdin=subprocess.DEVNULL,
          stdout=subprocess.DEVNULL,
        )
        self.channel = parent
        self.receive_error = None
        self.starts += 1
      except Exception:
        parent.close()
        self.retry_at = time.monotonic() + 1.0
        raise
      finally:
        child.close()
    if select.select([self.channel], [], [], 0.02)[0]:
      return self.receive_nowait()
    return None

  def close(self):
    with self._receive_lock:
      self.observation = (None, 0)
      self.receive_error = None
      if self.channel is not None:
        self.channel.close()
        self.channel = None
    if self.process is not None:
      try:
        self.process.wait(timeout=0.3)
      except subprocess.TimeoutExpired:
        self.process.terminate()
        try:
          self.process.wait(timeout=0.3)
        except subprocess.TimeoutExpired:
          self.process.kill()
          self.process.wait(timeout=0.3)
      finally:
        self.process = None
