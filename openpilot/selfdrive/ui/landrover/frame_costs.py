"""Bounded C3 UI cost summaries, independent of marker/video recording."""
import os
import queue
import threading
import time

from openpilot.selfdrive.ui.landrover.marker_costs import MarkerCosts
from openpilot.selfdrive.ui.landrover.marker_runtime import configure_background

# Capture the existing background mask before ui.main pins its renderer.
BACKGROUND_AFFINITY = frozenset(os.sched_getaffinity(0))
FRAME_COST_REVISION = 1
FRAME_PHASES = ('frame_total', 'input', 'frame_begin', 'widgets', 'ui_state', 'ui_publish', 'tail_draw', 'present', 'capture', 'markers')
FRAME_HIERARCHY = (('frame_total', FRAME_PHASES[1:-1]), ('widgets', ('road_view', 'markers')),
                   ('road_view', ('camera_view', 'model_overlay', 'fade', 'hud', 'flexray_status', 'gear', 'alerts',
                                  'driver', 'lane_preference', 'fpga_notice', 'border')),
                   ('hud', ('developer_ui', 'torque_bar')))


class CostSummarySink:
  """One pending summary. Logging and serialization never run in the UI caller."""
  def __init__(self, emit=None):
    self.emit = emit
    self.queue = queue.Queue(maxsize=1)
    self.stopped = threading.Event()
    self.counts = dict(queue_drops=0, emit_errors=0, policy_errors=0)
    self.thread = threading.Thread(target=self._run, name='ui-cost-summary', daemon=True)
    self.thread.start()

  def put(self, value):
    if self.stopped.is_set():
      return
    try:
      self.queue.put_nowait(value)
    except queue.Full:
      self.counts['queue_drops'] += 1

  def _run(self):
    while not self.stopped.is_set() or not self.queue.empty():
      try:
        value = self.queue.get(timeout=.2)
      except queue.Empty:
        continue
      try:
        # Reuse the background policy; never change the renderer/control masks.
        runtime = configure_background(BACKGROUND_AFFINITY)
      except OSError:
        self.counts['policy_errors'] += 1
        runtime = None
      try:
        payload = dict(value, sink=dict(self.counts), logging_thread=runtime)
        if self.emit is None:
          from openpilot.common.swaglog import cloudlog
          cloudlog.info(payload)
        else:
          self.emit(payload)
      except Exception:
        self.counts['emit_errors'] += 1

  def close(self):
    self.stopped.set()  # UI shutdown never waits on a logger or a slow consumer.


class FrameCostReporter:
  """Fixed cumulative counters. Optional diagnostics must not raise in rendering."""
  period_ns = 5_000_000_000

  def __init__(self, sink=None):
    self.sink = CostSummarySink() if sink is None else sink
    self.enabled = False
    self.generation = self.drawn_frames = self.frames = self.errors = 0
    self.context = None
    self.costs = MarkerCosts(FRAME_PHASES)
    self.road = None
    self.road_baseline = ()
    self.road_generation = 0
    self.at = self.reported_at = 0
    self.cpu_at = 0
    self.reported_frames = 0

  def set_context(self, *, onroad, developer_ui, target_fps):
    try:
      context = (bool(onroad and developer_ui), int(target_fps))
      if context == self.context:
        return
      self.context = context
      self.enabled = context[0]
      self.generation += 1
      self.drawn_frames = self.frames = self.reported_frames = 0
      self.costs = MarkerCosts(FRAME_PHASES)
      self.road, self.road_baseline = None, ()
      self.at = self.reported_at = time.monotonic_ns()
      self.cpu_at = time.process_time_ns()
    except Exception:
      self.errors += 1
      self.enabled = False

  def bind_road(self, costs):
    try:
      if costs is self.road:
        return
      self.road, self.road_baseline = costs, costs.snapshot()
      self.road_generation += 1
    except Exception:
      self.errors += 1
      self.road = None

  def start(self):
    try:
      return (self.generation, time.thread_time_ns(), time.perf_counter_ns()) if self.enabled else None
    except Exception:
      self.errors += 1
      return None

  def finish(self, phase, token):
    if token is None or not self.enabled or token[0] != self.generation:
      return
    try:
      self.costs.record(phase, time.thread_time_ns()-token[1], time.perf_counter_ns()-token[2])
    except Exception:
      self.errors += 1

  def end_frame(self, token, *, drawn=True):
    if token is None or not self.enabled or token[0] != self.generation:
      return
    try:
      self.finish('frame_total', token)
      self.frames += 1
      self.drawn_frames += bool(drawn)
      now = time.monotonic_ns()
      if now < self.reported_at:
        self.reported_at, self.reported_frames = now, self.drawn_frames
      if now-self.reported_at < self.period_ns:
        return
      road = ()
      if self.road is not None:
        baseline = {row[0]: row[1:] for row in self.road_baseline}
        road = tuple((name, *(v-b for v, b in zip(values, baseline[name], strict=True)))
                     for name, *values in self.road.snapshot())
      self.sink.put({'event': 'ui_render_costs', 'revision': FRAME_COST_REVISION,
                     'pid': os.getpid(), 'generation': self.generation, 'road_generation': self.road_generation,
                     'clock': 'CLOCK_MONOTONIC', 'at_ns': now, 'active_since_ns': self.at,
                     'window_ns': now-self.reported_at, 'window_draws': self.drawn_frames-self.reported_frames,
                     'frames': self.frames, 'drawn_frames': self.drawn_frames, 'target_fps': self.context[1],
                     'active_process_cpu_ns': time.process_time_ns()-self.cpu_at, 'observer_errors': self.errors,
                     'columns': ('phase', 'calls', 'thread_cpu_ns', 'wall_ns'),
                     'frame': self.costs.snapshot(), 'road_view': road, 'hierarchy': FRAME_HIERARCHY,
                     'semantics': 'composition calls, not proof of final display; cumulative within each generation; nested groups overlap'})
      self.reported_at, self.reported_frames = now, self.drawn_frames
    except Exception:
      self.errors += 1

  def close(self):
    self.enabled = False
    self.sink.close()
