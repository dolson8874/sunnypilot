import math
from functools import lru_cache
from collections import Counter
import threading
import time
from typing import NamedTuple

import raylib_nb as rl

from openpilot.common.realtime import drop_realtime
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.ui.landrover.marker_diagnostics import READOUT_LAYOUT_REVISION, PROJECTION_READOUT_REVISION, Connector, Element, Item, RenderDiagnostics, render_payload, source_for
from openpilot.selfdrive.ui.landrover.marker_journal_process import JournalProcess as MarkerJournal
from openpilot.selfdrive.ui.landrover.marker_pending import reject_pending_selection
from openpilot.selfdrive.ui.landrover.marker_stability import DisplayMemory, EmphasisTracker, accepted_candidate, accepted_alternatives, unconfirmed_current_slot, REVISION as DISPLAY_STABILITY_REVISION, UNCONFIRMED_DISPLAY_REVISION, observation_key
from openpilot.selfdrive.ui.landrover.lead_distance import LEAD_SOURCE_REVISION, LeadObservation, read_lead_one
from openpilot.selfdrive.ui.onroad.defender_gear import readout_rect as gear_readout_rect
from openpilot.selfdrive.ui.landrover.distance_comparison import candidate_text
from openpilot.selfdrive.ui.landrover.ccm_comparison import primary_comparison, ground_vertical_comparison
from openpilot.selfdrive.ui.landrover.radar_motion import MOTION_AGE_NS, MOTION_SELECTION_REVISION, Motion, StationaryTrack, select_motion_target
from openpilot.selfdrive.ui.onroad.defender_radar import RADAR_DBC_NAME, MarkerDiagnostics, target_is_current
from openpilot.system.ui.lib.application import FontWeight, font_fallback, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.landrover.radar_dbc import RADAR_BUS, RADAR_SLOT_COUNT
from opendbc.car.landrover.radar_interface import SCAN_TIMEOUT_NS
from openpilot.selfdrive.ui.landrover.marker_cache import ProjectionCache
from openpilot.selfdrive.ui.landrover.marker_costs import MarkerCosts, CaptureCadence, costed
from openpilot.selfdrive.ui.landrover.marker_audit import publication_audit
from openpilot.selfdrive.ui.landrover.marker_paint import PaintPlan, emit, connector_detour
from openpilot.selfdrive.ui.landrover.marker_edge_layout import bottom_proxy, information_proxy
from openpilot.selfdrive.ui.landrover.marker_process import MarkerProcess
from openpilot.selfdrive.ui.landrover.marker_receiver import CAN_FRAMES_PER_STEP as CAN_FRAMES_PER_STEP, consume_can


COMMA_COLOR = rl.Color(45, 255, 85, 255)
RADAR_COLOR = rl.Color(0, 220, 255, 255)
SURROUNDING_COLOR = rl.Color(255, 160, 25, 255)
TRIAL_COLOR = rl.Color(255, 235, 65, 255)
MAX_SURROUNDING_MARKERS = 4
LEAD_MARKER_SIZE = (56., 44.)
SURROUNDING_LABEL_BOUNDS = (112., 64.)
GENERAL_MARKER_SIZE = (30., 24.)
AMBIGUOUS_PRIMARY_SIZE = (44., 34.)
LEAD_SLOT_SIZE = 48.
SURROUNDING_SLOT_SIZE = 42.
MARKER_OUTLINE = 5.
READOUT_VALUE_SIZE = 56.
READOUT_HEIGHT = 144.
CONNECTOR_WIDTH = 2.
CONNECTOR_PADDING = 2.


class LabelConnection(NamedTuple):
  slot: int
  anchor: tuple
  bounds: tuple
  color: object
  owner: tuple | None = None
  adjacent: bool = False


class DefenderLeadMarkers:
  def __init__(self):
    self._stop = threading.Event()
    self._thread = None
    self._targets = ()
    self._enabled = False
    self._last_targets = None
    self._last_model_time = 0
    self._last_model_current = False
    self._markers = ()
    self._active_paint = None
    self._proxy_segments = []
    self._unconfirmed_display = None
    self._surrounding = ()
    self._snapshot = None
    self._display_snapshot = None
    self._pending_audit = None
    self._diagnostics = MarkerDiagnostics()
    self._reported_display_sequence = 0
    self._display_history_gap_total = 0
    self._diagnostic_signature = None
    self._observed_signature = None
    self._diagnostic_at = 0
    self._diagnostic_poll_at = 0
    self._coalesced_changes = 0
    self._render_diagnostics = RenderDiagnostics()
    self._render_pending = None
    self._marker_origin = None
    self._surrounding_origin = None
    self._marker_decision_ns = None
    self._reported_render_sequence = 0
    self._reported_render_draw = 0
    self._render_gap_total = 0
    self._journal = None
    self._journal_pending = None
    self._journal_submitted_draw = 0
    self._journal_at_ns = 0
    self.distance_comparison = False
    self.ccm_comparison_mode = 0
    self._ccm_layout_key = None
    self._ccm_layout_choice = 0
    self._ccm_comparison = primary_comparison(None, None, 0)
    self._candidate_display = {'drawn': False, 'reason': 'NOT_DRAWN'}
    self._readout_backgrounds = ()
    self._readout_cells = ()
    self._readout_layout_reason = None
    self._display_layout = None
    self.camera_context = None
    self.viewport_context = None
    self.model_clock_context = None
    self._motion = Motion()
    self._stationary = StationaryTrack()
    self._last_motion = None
    self._last_accepted_proof = None
    self.projection_gate_reason = None
    self._effective_projection_gate = None
    self.started_frame = None
    self._lead_one = LeadObservation()
    self._motion_poll_report = {}
    self._general_preview = None
    self._projection_cache = ProjectionCache()
    self._layout_key, self._layout_plan = None, ()
    self._layout_hits = self._layout_misses = 0
    self._emphasis = EmphasisTracker()
    self._alternative_emphasis = EmphasisTracker()
    self._secondary_candidate = None
    self._ambiguous_pair = False
    self._calculated_candidate = None
    self._highlighted = None
    self._display_memory = DisplayMemory()
    self._receiver_process_report = {}
    self._observer = None
    self._draw_receiver = None
    self._last_receiver_epoch = None
    self.ui_render_costs = None
    self._phase_costs = MarkerCosts()
    self._capture_cadence = CaptureCadence()
    self._draw_cost = {'calls': 0, 'cpu_ns': 0, 'wall_ns': 0, 'max_wall_ns': 0}

  def stop(self, reason="STOPPED"):
    self._stationary.clear()
    self.camera_context = None
    self.viewport_context = None
    self.model_clock_context = None
    self.distance_comparison = False
    self._motion = Motion()
    self._last_motion = None
    self._last_accepted_proof = None
    self.suppress(reason)
    self._enabled = False
    self._stop.set()
    self._markers = ()
    self._surrounding = ()
    self._last_targets = None
    self._last_model_time = 0
    self._last_model_current = False
    self._snapshot = None

  def _publish_receiver_state(self, decoder):
    snapshot = decoder if isinstance(decoder, tuple) else decoder.snapshot()
    if hasattr(decoder, 'lifecycles'):
      snapshot = (*snapshot, decoder.lifecycles, decoder.timing())
    self._snapshot = snapshot
    self._targets = snapshot[0]
    try:
      self._report_receiver_state(snapshot)
    except Exception:
      # Optional diagnostics must not stop the receiver or propagate to draw.
      self._render_diagnostics.failures += 1
      self._diagnostic_at = time.monotonic_ns()
    pending = self._journal_pending
    now = time.monotonic_ns()
    if (self._journal is not None and pending is not None and pending[1][0] is not None
        and pending[1][0][0] != self._journal_submitted_draw and now - self._journal_at_ns >= 100_000_000):
      self._journal_at_ns = now
      if self._journal.submit(pending):
        self._journal_submitted_draw = pending[1][0][0]

  def _report_receiver_state(self, snapshot):
    now = time.monotonic_ns()
    if now - self._diagnostic_poll_at < 100_000_000:
      return
    self._diagnostic_poll_at = now
    pending = self._pending_audit or {}
    decision = pending.get('decision') or {}
    sample = pending.get('sample')
    trace = pending.get('trace') or {}
    sample_rows = sample.get('candidates', ()) if sample is not None else ()
    result = snapshot[4]
    render_pending = self._render_pending
    render_sequence = render_pending[1][1] if render_pending is not None else 0
    signature = (result.state if result is not None else None, result.reason if result is not None else None,
                 result.slot if result is not None else None, decision.get('selected_slot'), decision.get('selection_reason'),
                 decision.get('pairing_reason'), trace.get('transition_sequence', 0), render_sequence,
                 tuple((r['slot'], r['reason'], r['stable'], r['rank']) for r in sample_rows))
    if signature != self._observed_signature:
      self._coalesced_changes += 1
      self._observed_signature = signature
    if now - self._diagnostic_at < 1_000_000_000:
      return
    if signature == self._diagnostic_signature and now - self._diagnostic_at < 10_000_000_000:
      return
    # Detailed rows are independently sampled in draw. Logging/IPC stays here.
    previous_slot = (trace.get('last_selection_change') or {}).get('from_slot')
    rows = sorted(sample_rows, key=lambda row: (not row['selected'], row['slot'] != previous_slot,
                                               row['rank'] if row['rank'] is not None else 100, row['distance_m']))[:8]
    sampled = None
    if sample is not None:
      sampled = {key: value for key, value in sample.items() if key != 'candidates'}
      sampled.update(candidates=rows, candidate_rows_total=len(sample_rows))
    history = pending.get('display_transitions', ())
    events = tuple(event for event in history if event['seq'] > self._reported_display_sequence)
    gap = max(0, events[0]['seq'] - self._reported_display_sequence - 1) if events else 0
    display_gap_total = self._display_history_gap_total + gap
    rendered = (render_payload(render_pending[1], render_pending[0], self._reported_render_sequence,
                               self._reported_render_draw) if render_pending is not None else None)
    if rendered is not None:
      rendered['transition_gap_total'] = self._render_gap_total + rendered['transition_gap']
    cloudlog.event('defender_radar_display_diagnostic', diagnostic_version=2, render_diagnostic=rendered,
                   render_failures_total=self._render_diagnostics.failures, radar_bus=RADAR_BUS, radar_dbc=RADAR_DBC_NAME,
                   receipt_time_semantics='Event.logMonoTime',
                   decision=decision, sampled_audit=sampled, trace=trace, display_transitions=events,
                   transition_history_gap=gap, transition_history_gap_total=display_gap_total,
                   sample_matches_current_decision=sample is not None and sample.get('authoritative_selection', True) and sample['audit_ns'] == decision.get('decision_ns'),
                   sample_age_ms=(now - sample['audit_ns']) / 1e6 if sample is not None else None,
                   coalesced_changes=self._coalesced_changes,
                   last_scan_result=result._asdict() if result is not None else None, decode_counts=dict(snapshot[5]),
                   accepted_publication=snapshot[3]._asdict() if snapshot[3] is not None else None,
                   last_accepted_slot_state_counts=dict(Counter(state for state, reason in snapshot[2])))
    if rendered is not None:
      self._reported_render_sequence = rendered['transition_sequence']
      self._reported_render_draw = render_pending[1][0][0] if render_pending[1][0] is not None else 0
      self._render_gap_total = rendered['transition_gap_total']
    self._display_history_gap_total = display_gap_total
    # This is a reporting attempt, not acknowledgement from loggerd.
    self._reported_display_sequence = trace.get('transition_sequence', self._reported_display_sequence)
    self._diagnostic_at, self._diagnostic_signature, self._coalesced_changes = now, signature, 0

  def _consume_can(self, decoder, msg):
    # Shared ordered decoder entry point, also used by offline regression tools.
    consume_can(decoder, msg, self._stop.is_set)

  def _run(self):
    observer = self._observer or MarkerProcess()
    self._observer = observer
    try:
      drop_realtime()
      try:
        self._journal = MarkerJournal()
        self._journal.start()
      except Exception:
        self._journal = None
        cloudlog.exception('Marker JSON writer could not start; receiver continues')
      while not self._stop.is_set():
        try:
          observer.poll(self._stop)
          packet, received_ns = observer.observation
          if packet is not None:
            _, published, snapshot, motion, poll, report = packet
            self._motion, self._motion_poll_report = motion, poll
            self._receiver_process_report = {**report, 'received_ns': received_ns,
              'ipc_published_ns': published, 'restarts': observer.restarts, 'state': 'running'}
            self._publish_receiver_state(snapshot)
        except (OSError, RuntimeError, ValueError, EOFError):
          self._targets, self._snapshot = (), None
          self._motion = Motion(reason='RECEIVER_UNAVAILABLE')
          self._receiver_process_report = {'state': 'retrying', 'restarts': observer.restarts,
                                          'error': 'RECEIVER_UNAVAILABLE'}
          cloudlog.exception('Optional radar observer stopped; markers hidden')
          observer.close()
          observer.retry_at = max(observer.retry_at, time.monotonic()+1.)
          self._stop.wait(.02)
    finally:
      observer.close()  # Only this worker waits; never draw/stop/control.
      if self._journal is not None:
        try:
          if self._journal_pending is not None:
            self._journal.submit(self._journal_pending)
          self._journal.close()
        except Exception:
          cloudlog.exception('Marker JSON writer cleanup failed')

  def _start(self):
    if self._enabled or (self._thread is not None and self._thread.is_alive()):
      return
    self._enabled = True
    self._stop.clear()
    self._targets = ()
    self._motion = Motion()
    self._motion_poll_report = {}
    self._last_motion = None
    self._last_accepted_proof = None
    self._last_model_current = False
    self._snapshot = None
    self._pending_audit = None
    self._diagnostics = MarkerDiagnostics()
    self._reported_display_sequence = 0
    self._display_history_gap_total = 0
    self._diagnostic_signature = None
    self._observed_signature = None
    self._diagnostic_at = 0
    self._diagnostic_poll_at = 0
    self._coalesced_changes = 0
    self._render_diagnostics = RenderDiagnostics()
    self._render_pending = None
    self._marker_origin = None
    self._surrounding_origin = None
    self._marker_decision_ns = None
    self._reported_render_sequence = 0
    self._reported_render_draw = 0
    self._render_gap_total = 0
    self._journal_pending = None
    self._journal_submitted_draw = 0
    self._journal_at_ns = 0
    self._observer = MarkerProcess()
    self._thread = threading.Thread(target=self._run, name='defender_radar_markers', daemon=True)
    self._thread.start()

  @costed('record')
  def _record_render(self, now_ns, model_ns, model_event_ns, metric, merged, snapshot, items,
                     *, gate=None, all_slots=False, surrounding_enabled=False):
    try:
      slots = snapshot[6] if all_slots and snapshot is not None and len(snapshot) > 6 else ()
      ccm = self._ccm_comparison
      ccm_state = ((ccm['display_mode'], ccm['reason'], ccm['display']['drawn'], ccm['display']['reason'],
                    (ccm['display'].get('layout') or {}).get('choice'))
                   if ccm['display_mode'] != 'off' else ('off',))
      self._render_diagnostics.record(now_ns, model_ns, model_event_ns, self._marker_decision_ns, metric, merged,
                                      snapshot[3] if snapshot is not None else None, items,
                                      gate=gate, all_slots=all_slots, slots=slots, surrounding_enabled=surrounding_enabled,
                                      extra_signature=ccm_state)
      self._render_pending = (self._render_diagnostics.instance, self._render_diagnostics.snapshot())
      # Actual draw provenance still advances every frame. Only construction
      # of the immutable writer handoff is capped at its existing 10 Hz. A
      # direct replay without a journal may inspect each requested draw.
      if self._journal is not None and not self._capture_cadence.due(now_ns, force=gate == 'STOPPED' and (self._journal_pending is None or self._journal_pending[1][0][9] != 'STOPPED')):
        return

      lifecycle_rows = []
      source_epochs = []
      for item in items:
        origin = self._surrounding_origin if item.role == 'surrounding' else self._marker_origin
        if item.target is not None and item.target.slot is not None:
          lifecycle = (origin[7][item.target.slot] if origin is not None and len(origin) > 7 and
                       len(origin[7]) > item.target.slot and item.source.publication == origin[3] else None)
          lifecycle_rows.append((item.role, item.target.slot, lifecycle))
          source_epochs.append((item.role, item.target.slot, origin[9] if origin is not None and len(origin) > 9 else None))
      drawn_receiver = self._draw_receiver if self._draw_receiver is not None and self._draw_receiver[0] is snapshot else None
      draw_poll, draw_report = (drawn_receiver[1:] if drawn_receiver is not None else
                                (self._motion_poll_report, self._receiver_process_report))
      context = {'ui_render_costs': self.ui_render_costs, 'journal_bridge': self._journal.report() if self._journal is not None and hasattr(self._journal, 'report') else None,
                 'marker_cpu_phases': self._phase_costs.snapshot(),
                 'ui_process_cpu_ns': time.process_time_ns(),
                 'context_capture': (self._capture_cadence.captured, self._capture_cadence.coalesced),
                 'paint_plan': getattr(self, '_paint_report', None), 'display_cache': {**self._projection_cache.report(), 'layout_hits': self._layout_hits, 'layout_misses': self._layout_misses}, 'receiver_process': draw_report,
                 'marker_draw_cost': {**self._draw_cost, 'semantics': 'completed draws before this handoff; thread CPU and wall cumulative'},
                 'receiver_process_revision': 12,
                 'source_stream_epochs': tuple(source_epochs),
                 'distance_comparison_enabled': self.distance_comparison,
                 'ccm_primary_comparison': self._ccm_comparison,
                 'general_slot_evaluation': self._general_preview,
                 'display_stability_revision': DISPLAY_STABILITY_REVISION,
                 'unconfirmed_display_revision': UNCONFIRMED_DISPLAY_REVISION,
                 'projection_readout_revision': PROJECTION_READOUT_REVISION,
                 'emphasis_semantics': 'accepted_scan_qualification; projection visibility is separate',
                 'display_layout': self._display_layout,
                 'emphasis': dict(self._emphasis.report),
                 'alternative_emphasis': {k: v for k, v in self._alternative_emphasis.report.items()
                   if k not in ('history', 'history_columns', 'accepted_evidence')},
                 'ranked_candidate_display': {'revision': 1, 'ambiguous_pair': self._ambiguous_pair,
                   'primary_slot': self._calculated_candidate.slot if self._calculated_candidate is not None else None,
                   'alternative_slot': self._secondary_candidate.slot if self._secondary_candidate is not None else None,
                   'unconfirmed_slot': self._unconfirmed_display.slot if self._unconfirmed_display is not None else None,
                   'numbers_source': 'selected primary or explicit current unconfirmed slot; never replaces leadOne',
                   'primary_color': 'radar cyan', 'alternative_color': 'surrounding orange',
                   'semantics': 'debug hypotheses only; no model, radarState, ACC or control input'},
                 'motion_selection_revision': MOTION_SELECTION_REVISION, 'projection_gate': self._effective_projection_gate,
                 'projection_semantics': 'observed model ground only; never used to select radar candidates',
                 'lead_source_revision': LEAD_SOURCE_REVISION,
                 'lead_one': {**self._lead_one.record(),
                   'numbers_drawn': any(c['role'] == 'model' and c['row'] == 0 and c['reason'] is None for c in self._readout_cells),
                   'marker_drawn': any(i.role == 'model' and i.triangle.drawn for i in items)},
                 'distance_candidate_display': dict(self._candidate_display),
                 'readout_backgrounds': tuple(self._readout_backgrounds), 'camera': self.camera_context, 'viewport': self.viewport_context, 'model_clock': self.model_clock_context,
                 'readout_layout_revision': READOUT_LAYOUT_REVISION, 'readout_cells': self._readout_cells,
                 'readout_layout_reason': self._readout_layout_reason,
                 'readout_cells_draw_sequence': self._render_diagnostics.draw_sequence, 'readout_cells_draw_ns': now_ns,
                 'numbers_semantics': 'distance cell; actual speed strings and coordinates are in readout_cells',
                 'colors_rgba': {role: (color.r, color.g, color.b, color.a) for role, color in
                                 (('model', COMMA_COLOR), ('radar', RADAR_COLOR), ('radar_unconfirmed', SURROUNDING_COLOR), ('radar_alternative', SURROUNDING_COLOR),
                                 ('surrounding', SURROUNDING_COLOR), ('trial', TRIAL_COLOR))},
                 'lifecycle_columns': ['slot', 'host_generation', 'boundary_reason', 'index_raw', 'classification_raw',
                                       'reinitialized', 'consecutive_publication', 'publication_counter_u8'],
                 'draw_time_semantics': 'CLOCK_MONOTONIC sampled at marker draw entry, before drawing commands'}
      received = snapshot
      accepted_proof = received[10] if received is not None and len(received) > 10 else None
      if isinstance(accepted_proof, dict) and accepted_proof.get('selection_revision') in (1, 2):
        accepted_proof = {k: v for k, v in accepted_proof.items() if k not in ('selection_decision', 'selection_audit')}
        accepted_proof['selection_decision_location'] = 'selection.decision: accepted_* and motion; current veto is separate'
        accepted_proof['selection_audit_location'] = 'selection.sample: observer time/source; not current draw geometry'
      context['receiver_observation'] = ({
        'publication': received[3]._asdict() if received[3] is not None else None,
        'last_scan_result': received[4]._asdict() if received[4] is not None else None,
        'slot_states': received[2], 'decode_counts': received[5],
        'lifecycles': received[7] if len(received) > 7 else None,
        'timing': received[8] if len(received) > 8 else None,
        'motion_poll': draw_poll,
        'process': draw_report,
        'observation_matches_draw': drawn_receiver is not None,
        'accepted_candidate': accepted_proof,
        'source_stream_epoch': received[9] if len(received) > 9 else None,
        'semantics': 'snapshot captured at draw entry; cached draw item provenance remains recorded separately',
      } if received is not None else None)
      self._journal_pending = (*self._render_pending, context, self._diagnostics.snapshot(), tuple(lifecycle_rows))
    except Exception:
      self._render_diagnostics.failures += 1
      self._render_pending = None  # Do not present the previous draw as current.
      self._journal_pending = None

  def suppress(self, reason):
    self._proxy_segments = []
    self._active_paint = None
    self._paint_report = None
    self._unconfirmed_display = None
    self._ccm_comparison = primary_comparison(None, None, 0, self.ccm_comparison_mode)
    self._ccm_comparison['display']['reason'] = reason
    self._display_memory.clear()
    self._emphasis.clear(reason)
    self._alternative_emphasis.clear(reason)
    self._secondary_candidate = None
    self._ambiguous_pair = False
    self._highlighted = None
    self._last_targets = None
    self._calculated_candidate = None
    self._lead_one = LeadObservation(reason=reason, projection_reason=reason)
    self._candidate_display = {'drawn': False, 'reason': reason}
    self._readout_backgrounds = ()
    self._readout_cells = ()
    self._readout_layout_reason = reason
    self._general_preview = {'time_ns': time.monotonic_ns(), 'gate': reason, 'slots': {}}
    self._display_layout = None
    self._record_render(time.monotonic_ns(), None, None, None, False, None, (), gate=reason)

  def draw(self, rect, renderer, sm, show_surrounding=False, *, metric=True, bottom_debug=False, right_debug=False, alert_height=0, all_slots=False):
    cpu_start, wall_start = time.thread_time_ns(), time.perf_counter_ns()
    self._paint_report = None
    self._unconfirmed_display = None
    self._start()
    self._ccm_comparison = primary_comparison(None, None, 0, self.ccm_comparison_mode)
    self._display_layout = {'bottom_debug': bool(bottom_debug), 'right_debug': bool(right_debug),
                            'alert_height_px': alert_height, 'surrounding_enabled': bool(show_surrounding or all_slots)}
    self._candidate_display = {'drawn': False, 'reason': 'NOT_DRAWN' if self.distance_comparison else 'OPTION_OFF'}
    self._readout_backgrounds = ()
    self._readout_cells = ()
    if self._observer is not None:
      # Socket processing is bounded and try-locked. The UI never waits for the
      # reporting/JSON thread, child startup, process cleanup, or incoming data.
      self._observer.receive_nowait()
      packet, received_ns = self._observer.observation
      if packet is not None:
        _, published, snapshot, motion, poll, report = packet
        process_report = {**report, 'received_ns': received_ns, 'ipc_published_ns': published,
                          'restarts': self._observer.restarts, 'state': 'running', 'handoff': 'latest_at_draw'}
        self._draw_receiver = (snapshot, poll, process_report)
      else:
        snapshot, motion = None, Motion(reason='RECEIVER_UNAVAILABLE')
        self._draw_receiver = None
    else:
      # Direct read-only decoder/replay adapters have no private child.
      snapshot, motion = self._snapshot, self._motion
      self._draw_receiver = None
    self._display_snapshot = snapshot
    now_ns = time.monotonic_ns()
    epoch = snapshot[9] if snapshot is not None and len(snapshot) > 9 else None
    if epoch != self._last_receiver_epoch:
      self._stationary.clear()
      self._display_memory.clear()
      self._emphasis.clear('SOURCE_EPOCH_CHANGED')
      self._alternative_emphasis.clear('SOURCE_EPOCH_CHANGED')
      self._last_targets = None
      self._last_receiver_epoch = epoch
    renderer = self._projection_cache.bind(renderer)
    bottom_guard = max(alert_height, 61. if bottom_debug else 0.)
    self._edge_rect = rl.Rectangle(rect.x, rect.y, rect.width, max(0., rect.height-bottom_guard))
    self._edge_reserved = self._full_mode_reserved(rect, bottom_debug, right_debug, alert_height)
    self._warning_reserved = ([rl.Rectangle(rect.x, rect.y+rect.height-alert_height, rect.width, alert_height)] if alert_height else [])
    self._information_reserved = [r for kind, r in self._full_mode_reservations(rect, bottom_debug, right_debug, 0.)]
    numeric = self._readout_bounds(rect, bottom_debug=bottom_debug, right_debug=right_debug, alert_height=alert_height)
    if numeric is not None:
      self._edge_reserved.append(numeric)
    model = sm['modelV2']
    model_event_ns = sm.logMonoTime['modelV2']
    model_time = model.timestampEof or model_event_ns
    model_current = sm.valid['modelV2'] and self._is_fresh(model_time, now_ns)
    # Model freshness gates ground projection only. Green values come from
    # radarState.leadOne, independently of the CAN radar candidate selector.
    projection_gate = self.projection_gate_reason or (None if model_current else 'MODEL_GROUND_UNAVAILABLE')
    previous_projection_gate = self._effective_projection_gate
    self._effective_projection_gate = projection_gate

    previous_highlight = self._highlighted
    targets = snapshot[0] if snapshot is not None else self._targets if self._observer is None else ()
    expired = len(self._markers) >= 2 and self._markers[1] is not None and not target_is_current(self._markers[1], now_ns)
    motion_expired = not 0 <= now_ns-min(motion.time_ns, motion.car_ns) <= MOTION_AGE_NS
    accepted_proof = snapshot[10] if snapshot is not None and len(snapshot) > 10 else None
    refresh = (accepted_proof is not self._last_accepted_proof or targets is not self._last_targets or model_time != self._last_model_time or expired
               or motion is not self._last_motion or model_current != self._last_model_current
               or (motion_expired and len(self._markers) >= 2 and self._markers[1] is not None))
    if refresh:
      publication = snapshot[3]._asdict() if snapshot is not None and snapshot[3] is not None else None
      decision = {'decision_ns': now_ns, 'model_ns': model_time, 'publication': publication}
      audit = {'audit_ns': now_ns, 'model_ns': model_time, 'selection_audit_publication': publication} if self._diagnostics.audit_due(now_ns) else None
      lifecycles = snapshot[7] if snapshot is not None and len(snapshot) > 7 else ()
      proof = snapshot[10] if snapshot is not None and len(snapshot) > 10 else None
      authoritative = isinstance(proof, dict) and proof.get('selection_revision') in (1, 2)
      if not authoritative:
        radar, paired = select_motion_target(targets, motion, now_ns, audit=audit,
                                            decision=decision, stationary=self._stationary, lifecycles=lifecycles,
                                            receipts=snapshot[1] if snapshot is not None else None,
                                            continuity=snapshot[8].get('continuity', ()) if snapshot is not None and len(snapshot) > 8 else ())
      else:
        radar, paired = accepted_candidate(snapshot, motion, now_ns, decision=decision), False
        if audit is not None:
          audit, audit_reason = publication_audit(snapshot, now_ns)
          decision['observer_audit_reason'] = audit_reason
          if audit is None:
            self._diagnostics.sample = None  # Never relabel a previous publication's audit as current.
            self._diagnostics.sample_ns = now_ns
      radar = reject_pending_selection(radar, snapshot, decision, None if authoritative else audit, self._stationary)
      if audit is not None:
        self._diagnostics.record_sample(audit)
      self._diagnostics.record_selection(decision, snapshot[2] if snapshot is not None else ())
      self._calculated_candidate = radar
      self._marker_origin = snapshot
      self._marker_decision_ns = now_ns
      self._last_targets = targets
      self._last_model_time = model_time
      self._last_model_current = model_current
      self._last_motion = motion
      self._last_accepted_proof = accepted_proof

    candidate = self._calculated_candidate
    evidence = snapshot[10] if snapshot is not None and len(snapshot) > 10 else None
    self._ambiguous_pair = bool(isinstance(evidence, dict) and evidence.get('selection_validation', {}).get('ambiguous_pair'))
    radar_size = AMBIGUOUS_PRIMARY_SIZE if self._ambiguous_pair else LEAD_MARKER_SIZE
    candidate_projection = {}
    emphasis_gate = projection_gate
    if candidate is not None and emphasis_gate is None:
      if self._project(candidate, now_ns, rect, renderer, radar_size, audit=candidate_projection) is None:
        emphasis_gate = candidate_projection.get('reason') or 'PROJECTION_UNAVAILABLE'
    evidence = snapshot[10] if snapshot is not None and len(snapshot) > 10 else None
    # Qualification belongs to current accepted observations. Ground projection
    # can hide a marker without discarding that observation or its readout.
    qualified = self._emphasis.update(candidate, snapshot, now_ns, evidence=evidence)
    alternatives = accepted_alternatives(snapshot, motion, now_ns) if candidate is not None else ()
    if alternatives:
      alternative, alternative_proof = alternatives[0]
      secondary = self._alternative_emphasis.update(alternative, snapshot, now_ns, evidence=alternative_proof)
    else:
      self._alternative_emphasis.clear('NO_CURRENT_ALTERNATIVE')
      secondary = None
    self._secondary_candidate = secondary
    self._ambiguous_pair = bool(isinstance(evidence, dict) and
      evidence.get('selection_validation', {}).get('ambiguous_pair'))
    highlighted = qualified if emphasis_gate is None else None
    self._emphasis.report.update(projection_reason=emphasis_gate, marker_allowed=highlighted is not None)
    self._highlighted = highlighted
    previous_lead = self._lead_one
    self._lead_one = read_lead_one(sm, now_ns, self.started_frame)
    vision, radar, paired = self._lead_one.target, qualified, False
    if radar is not None and (show_surrounding or all_slots):
      self._display_memory.recent_emphasis = observation_key(snapshot, radar)
    if candidate is None and radar is None and projection_gate is None and (show_surrounding or all_slots):
      self._unconfirmed_display = unconfirmed_current_slot(snapshot, motion, now_ns, self._display_memory.recent_emphasis, self._display_memory.recent_unconfirmed)
    display_radar = radar if radar is not None else self._unconfirmed_display
    unconfirmed = self._unconfirmed_display is not None
    radar_role = 'radar_unconfirmed' if unconfirmed else 'radar'
    radar_color = SURROUNDING_COLOR if unconfirmed else RADAR_COLOR
    if unconfirmed:
      radar_size = LEAD_MARKER_SIZE
      self._display_memory.recent_unconfirmed = observation_key(snapshot, display_radar)
    else:
      self._display_memory.recent_unconfirmed = None
    self._markers = (vision, candidate, paired)
    projections = [{}, {}]
    if projection_gate is None:
      vision_point = self._project(vision, now_ns, rect, renderer, audit=projections[0])
      radar_point = self._project(display_radar, now_ns, rect, renderer, radar_size, audit=projections[1])
      if vision is None:
        projections[0]['reason'] = self._lead_one.projection_reason
    else:
      vision_point = radar_point = None
      for projection in projections:
        projection['reason'] = projection_gate
    if highlighted is None and candidate is not None and projection_gate is None:
      projections[1]['reason'] = emphasis_gate or 'EMPHASIS_'+self._emphasis.report['reason']
      projections[1]['candidate_projection'] = candidate_projection
    projections[0]['data_source'] = 'radarState.leadOne'
    projections[0]['event_ns'] = self._lead_one.event_ns
    if unconfirmed:
      validation = (snapshot[10].get('selection_validation') or {}) if snapshot is not None else {}
      motion_display = validation.get('reason') == 'CURRENT_CANDIDATE_CONFLICT'
      projections[1].update(display_state='current_received_unconfirmed', selection_eligible=False,
                            selection_reason=('MOTION_REVALIDATED_NORMAL_SLOT_DISPLAY_ONLY' if motion_display else
                                              'RECENT_SLOT_WITH_CURRENT_NORMAL_SUPPORT' if observation_key(snapshot, display_radar) == self._display_memory.recent_emphasis
                                              else 'INITIAL_CURRENT_NOMINAL_SLOT_WITH_NORMAL_SUPPORT')+'; not a selected lead')
      if motion_display:
        projections[1]['motion_display_validation'] = (validation['validated_ns'], validation['motion_ns'], validation['car_ns'])
    state = ('NO_RADAR_CANDIDATE' if candidate is None else
             'RADAR_NOT_PROJECTED' if projection_gate is not None else
             'EMPHASIS_WAITING' if qualified is None else 'RADAR_NOT_PROJECTED' if radar_point is None else 'RADAR_VISIBLE')
    # Legacy v2 means projected lead state, not final text/panel success.
    self._diagnostics.record_display(state, candidate.slot if candidate is not None else None, now_ns)
    triangles, labels, readouts, surrounding, connections = {}, [], [], [], []
    slot_projections = {}
    self._active_paint = PaintPlan()
    self._proxy_segments = []
    occupied = self._draw_leads(rect, vision_point, radar_point, paired, audit=triangles, radar_size=radar_size, radar_color=radar_color)
    self._lead_marker_bounds = tuple(occupied)
    for projection in projections:
      self._protect_proxy_segment(projection)
    readout_bounds = self._readout_bounds(rect, bottom_debug=bottom_debug, right_debug=right_debug,
                                         alert_height=alert_height) if vision is not None or display_radar is not None or self._lead_one.distance_m is not None else None
    readout_layout = (self._readout_layout(readout_bounds, vision, display_radar, metric=metric, comparison=self.distance_comparison,
                                            lead_one=self._lead_one, unconfirmed=unconfirmed,
                                            radar_label=(f'?{display_radar.slot:02d}' if (unconfirmed or self._ambiguous_pair) and display_radar is not None else None))
                      if readout_bounds is not None else None)
    self._readout_layout_reason = (readout_layout['reason'] if readout_layout is not None else
                                   'NO_TARGET' if vision is None and radar is None else 'NO_READOUT_SPACE')
    readout_bounds = readout_layout['bounds'] if readout_layout is not None else None
    reserved_readouts = [readout_bounds] if readout_bounds is not None else []
    self._ccm_comparison = primary_comparison(radar, self._marker_origin, now_ns, self.ccm_comparison_mode)
    self._ccm_comparison['draw_ns'] = now_ns
    self._ccm_comparison['model_ns'] = model_time
    self._ccm_comparison['model_event_ns'] = model_event_ns
    self._ccm_comparison['raw_projection'] = dict(projections[1]) if radar is not None else {'reason': 'NO_QUALIFIED_PRIMARY'}
    if radar is not None:
      self._ccm_comparison['raw_triangle'] = triangles.get('radar', Element())._asdict()
    self._draw_ccm_comparison(radar, now_ns, rect, renderer, projection_gate,
                              occupied, reserved_readouts, bottom_debug, right_debug, alert_height)
    if self.distance_comparison:
      self._candidate_display['reason'] = ('NO_RADAR_CANDIDATE' if radar is None else
                                            self._readout_layout_reason if readout_bounds is None else 'NOT_DRAWN')
    secondary_projection = {'reason': projection_gate or 'NO_QUALIFIED_ALTERNATIVE',
                            'candidate_role': 'ambiguous_alternative', 'primary_slot': radar.slot if radar is not None else None}
    secondary_triangle = Element(reason=secondary_projection['reason'])
    secondary_label = Element(reason='NO_ALTERNATIVE_MARKER')
    secondary_point = None
    if secondary is not None and projection_gate is None:
      secondary_point = self._project(secondary, now_ns, rect, renderer, GENERAL_MARKER_SIZE, audit=secondary_projection, reserved=occupied+reserved_readouts)
      if secondary_point is not None:
        protected = self._full_mode_reserved(rect, bottom_debug, right_debug, alert_height)
        geometry = self._general_marker_geometry(secondary_point, rect, occupied+reserved_readouts+protected, secondary)
        if geometry is None:
          secondary_projection['reason'], secondary_point = 'ALTERNATIVE_LAYOUT_OVERLAP', None
        else:
          bounds, offset = geometry
          self._queue_marker(secondary_point, SURROUNDING_COLOR, SURROUNDING_COLOR, GENERAL_MARKER_SIZE, top_offset=offset)
          secondary_triangle = Element(True, None, None, tuple(secondary_point), (bounds.x, bounds.y, bounds.width, bounds.height))
          secondary_projection.update(reason=None, marker_top_offset_px=offset, source_pairing=False,
                                      marker_layout_reason='SEPARATE_UPPER_BODY' if offset else 'ORIGINAL_ANCHOR_BODY')
          body_key = observation_key(snapshot, secondary)
          if body_key is not None and offset:
            self._display_memory.body_sides[body_key] = -1 if offset < 0 else 1
          occupied.append(bounds)
          self._lead_marker_bounds = tuple(occupied)
    excluded_candidates = {t.slot for t in (display_radar, secondary) if t is not None}
    live_general = (tuple(o.target for o in snapshot[6] if o.state == 'occupied' and o.reason in (None, 'RANGE_FILTER')
                          and o.target is not None and target_is_current(o.target, now_ns))
                    if snapshot is not None and len(snapshot) > 6 and snapshot[6] else
                    tuple(t for t in targets if target_is_current(t, now_ns)))
    self._display_memory.prune(snapshot, live_general)
    if radar is not None and show_surrounding and not all_slots:
      self._display_memory.recent_emphasis = observation_key(snapshot, radar)
    general_triangles = {}
    surrounding_enabled = (show_surrounding or all_slots) and projection_gate is None
    if surrounding_enabled:
      mode_changed = all_slots != getattr(self, '_surrounding_all_slots', False)
      all_source_changed = (all_slots and snapshot is not None and len(snapshot) > 6
                            and (self._surrounding_origin is None or len(self._surrounding_origin) <= 6
                                 or snapshot[6] is not self._surrounding_origin[6]))
      if refresh or radar is not previous_highlight or mode_changed or all_source_changed or previous_projection_gate != projection_gate or previous_lead != self._lead_one:
        if all_slots and snapshot is not None and len(snapshot) > 6:
          self._surrounding = tuple(s.target for s in snapshot[6]
                                    if s.state == 'occupied' and s.reason in (None, 'RANGE_FILTER') and s.target is not None and s.target.distance > 0
                                    and all(math.isfinite(v) for v in (s.target.distance, s.target.lateral, s.target.speed))
                                    and s.slot not in excluded_candidates)
        else:
          general = (tuple(s.target for s in snapshot[6] if s.state == 'occupied' and s.reason in (None, 'RANGE_FILTER')
                           and s.target is not None) if snapshot is not None and len(snapshot) > 6 and snapshot[6] else targets)
          preview = {'time_ns': now_ns, 'mode': 'normal_max4', 'slots': {}, 'gate': None,
                     'semantics': 'layout preselection, not actual drawing; see render items'}
          protected_regions = self._full_mode_reservations(rect, bottom_debug, right_debug, alert_height)
          reserved_general = occupied + reserved_readouts + [r for _, r in protected_regions]
          reservation_kinds = (['lead_marker']*len(occupied)+['numeric_readout']*len(reserved_readouts)
                               +[k for k, _ in protected_regions])
          self._surrounding = self._visible_surrounding(general, radar, reserved_general, now_ns, rect, renderer,
                                                       audit=preview['slots'], reservation_kinds=reservation_kinds, excluded_slots=excluded_candidates,
                                                       limit=MAX_SURROUNDING_MARKERS-int(unconfirmed), waiting=candidate if qualified is None else None)
          self._general_preview = preview
        self._surrounding_origin = snapshot
        self._surrounding_all_slots = all_slots
    else:
      if projection_gate is not None:
        self._display_memory.clear()
      else:
        self._display_memory.members = ()
        self._display_memory.recent_emphasis = None
        self._display_memory.recent_unconfirmed = None
      self._surrounding = ()
      self._surrounding_origin = None
      self._surrounding_all_slots = False
      self._general_preview = {'time_ns': now_ns, 'gate': projection_gate or 'OPTION_OFF', 'slots': {}}

    if occupied and radar_point is not None:
      anchor = vision_point if paired and vision_point is not None and math.dist(vision_point, radar_point) < 40. else radar_point
      reserved = occupied + reserved_readouts
      # Place the lead's number around valid ordinary marker bodies, rather
      # than making an already placed number hide those bodies on this draw.
      for target in self._surrounding:
        projection = {}
        point = self._project(target, now_ns, rect, renderer, GENERAL_MARKER_SIZE, audit=projection)
        if point is not None:
          self._protect_proxy_segment(projection)
          if not all_slots:
            reserved.append(self._marker_bounds(point, GENERAL_MARKER_SIZE))
      owner = triangles.get('radar')
      label_bounds = self._stable_slot_label(display_radar, anchor, rect, reserved, radar_color, LEAD_SLOT_SIZE, lead=True, audit=labels,
                                           connections=connections, owner=owner.bounds if owner is not None else None,
                                           placement_audit=projections[1], trial_prefix=self._ambiguous_pair or unconfirmed, trial=unconfirmed or bool(self._diagnostics.decision and self._diagnostics.decision.get('selection_status') == 'trial'))
      if label_bounds is not None:
        occupied.append(label_bounds)

    if secondary_point is not None:
      alt_labels = []
      reserved = occupied+reserved_readouts+self._full_mode_reserved(rect, bottom_debug, right_debug, alert_height)
      bounds = self._stable_slot_label(secondary, secondary_point, rect, reserved, SURROUNDING_COLOR, SURROUNDING_SLOT_SIZE,
                                      alternates=True, trial=True, trial_prefix=True, audit=alt_labels,
                                      connections=connections, owner=secondary_triangle.bounds, placement_audit=secondary_projection)
      secondary_label = alt_labels[0]
      if bounds is not None:
        occupied.append(bounds)
    if surrounding_enabled:
      protected = self._full_mode_reserved(rect, bottom_debug, right_debug, alert_height)
      self._draw_surrounding(now_ns, rect, renderer, occupied, readout_bounds, audit=surrounding,
                             all_slots=all_slots, protected=protected,
                             connections=connections, projections=slot_projections, triangles=general_triangles)
      if all_slots:
        self._general_preview = {'time_ns': now_ns, 'mode': 'all_occupied_slots', 'slots': slot_projections,
                                 'gate': None, 'semantics': 'projection attempts; actual draw calls are in render items'}

    if not all_slots and (show_surrounding and projection_gate is None):
      # A formerly highlighted, still-valid slot gets its ordinary place first.
      shown = tuple(t for t in self._surrounding if general_triangles.get(t.slot, Element()).drawn)
      self._display_memory.remember(snapshot, ((display_radar,) if display_radar is not None else ()) + shown)

    backgrounds, cells = [], []
    if readout_bounds is not None:
      self._draw_readout(readout_bounds, vision, display_radar, metric=metric, audit=readouts, comparison=self.distance_comparison,
                         comparison_audit=self._candidate_display, background_audit=backgrounds,
                         cells_audit=cells, layout=readout_layout, paint=self._active_paint)
      self._readout_cells = tuple(cells)
      self._readout_backgrounds = tuple(backgrounds)

    line_results = {}
    if connections:
      # Check after all label positions are known, including labels drawn later
      # than the requesting slot. Lines must not cross those text backgrounds.
      obstacles = list(occupied)
      obstacles.extend(rl.Rectangle(*element.bounds) for _, element in surrounding if element.drawn)
      obstacles.extend(reserved_readouts)
      obstacles.extend(self._full_mode_reserved(rect, bottom_debug, right_debug, alert_height))
      line_results = self._draw_connections(connections, obstacles, paint=self._active_paint)

    # Assemble only outcomes from the calls above; do not recompute selection,
    # placement or projected points to invent a more specific diagnostic cause.
    try:
      items = []
      for i, (role, target) in enumerate((('model', vision), (radar_role, display_radar))):
        # Forty general slots plus empty lead placeholders must not overflow
        # the 41-item journal bound. Real observations always take precedence.
        if target is None and len(surrounding)+(secondary is not None) == RADAR_SLOT_COUNT and not (role == 'model' and self._lead_one.distance_m is not None):
          continue
        reason = projections[i].get('reason') or 'DRAW_NOT_OBSERVED'
        triangle = triangles.get('radar' if i else 'model', Element(reason=reason))
        label = (labels[0] if labels else Element(reason=reason)) if i else Element(reason='NOT_APPLICABLE')
        numbers = readouts[i] if len(readouts) == 2 else Element(reason='NO_READOUT_SPACE' if occupied else reason)
        items.append(Item(role, target, source_for(target, self._marker_origin), triangle, label, numbers, projections[i].get('anchor'),
                          line_results.get(target.slot, Connector(reason='ADJACENT' if label.drawn else 'NO_LABEL')) if target is not None and i else Connector(reason='NOT_APPLICABLE'), dict(projections[i])))
      if secondary is not None:
        items.append(Item('radar_alternative', secondary, source_for(secondary, self._marker_origin),
                          secondary_triangle, secondary_label, Element(reason='PRIMARY_READOUT_ONLY'),
                          secondary_projection.get('anchor'), line_results.get(secondary.slot, Connector(reason='NO_LABEL')),
                          dict(secondary_projection)))
      for target, element in surrounding:
        items.append(Item('surrounding', target, source_for(target, self._surrounding_origin),
                          general_triangles.get(target.slot, Element(reason='NOT_ATTEMPTED')), element, Element(reason='NOT_APPLICABLE'), (slot_projections.get(target.slot) or {}).get('anchor', element.anchor),
                          line_results.get(target.slot, Connector(reason='ADJACENT' if element.drawn else 'NO_LABEL')),
                          slot_projections.get(target.slot)))
      # Draw proxy-to-boundary lines after all actual text/marker placements are
      # known. Label connectors and these edge connectors have separate audits.
      edge_obstacles = occupied+reserved_readouts+self._full_mode_reserved(rect, bottom_debug, right_debug, alert_height)
      for item in items:
        edge = (item.projection or {}).get('edge_proxy')
        if edge is None or not item.triangle.drawn or item.target is None:
          continue
        edge.pop('connector_waypoints', None)
        edge.pop('connector_route', None)
        x, y = edge['boundary_anchor']
        color = RADAR_COLOR if item.role == 'radar' else SURROUNDING_COLOR
        request = LabelConnection(item.target.slot, item.triangle.anchor, (x-1., y, 2., 2.), color, item.triangle.bounds)
        connector = self._draw_connections((request,), edge_obstacles, paint=self._active_paint)[item.target.slot]
        if connector.reason == 'PROTECTED_OVERLAY' and connector.start is not None:
          blocked = tuple((r.x, r.y, r.width, r.height) for r in edge_obstacles)
          waypoints = connector_detour(connector.start, connector.end, rect, blocked,
                                        self._segment_rect_interval, CONNECTOR_PADDING)
          if waypoints is not None:
            for a, b in zip(waypoints, waypoints[1:]):
              emit(self._active_paint, rl.draw_line_ex, rl.Vector2(*a), rl.Vector2(*b), CONNECTOR_WIDTH+2., rl.BLACK)
              emit(self._active_paint, rl.draw_line_ex, rl.Vector2(*a), rl.Vector2(*b), CONNECTOR_WIDTH, color)
            edge['connector_waypoints'] = waypoints
            edge['connector_route'] = 'CURRENT_ORTHOGONAL_DETOUR'
            connector = Connector(True, None, connector.start, connector.end)
        edge.update(connector_drawn=connector.drawn, connector_reason=connector.reason,
                    connector_start=connector.start, connector_end=connector.end)
      self._active_paint.flush()
      self._paint_report = self._active_paint.record()
      self._active_paint = None
      self._record_render(now_ns, model_time, model_event_ns, metric,
                           paired and vision_point is not None and radar_point is not None and math.dist(vision_point, radar_point) < 40.,
                           snapshot, items, all_slots=all_slots, surrounding_enabled=show_surrounding or all_slots)
    except Exception:
      self._paint_report = self._active_paint.record() if self._active_paint is not None else None
      self._active_paint = None
      self._journal_pending = None
      self._render_diagnostics.failures += 1
      self._render_pending = None
    self._pending_audit = self._diagnostics.snapshot()
    elapsed = time.perf_counter_ns()-wall_start
    self._draw_cost = {'calls': self._draw_cost['calls']+1, 'cpu_ns': self._draw_cost['cpu_ns']+time.thread_time_ns()-cpu_start,
                      'wall_ns': self._draw_cost['wall_ns']+elapsed, 'max_wall_ns': max(self._draw_cost['max_wall_ns'], elapsed)}

  @staticmethod
  def _is_fresh(time_ns, now_ns):
    return 0 <= now_ns - time_ns <= SCAN_TIMEOUT_NS

  @staticmethod
  def _marker_bounds(point, size, top_offset=0.):
    x, y = point
    width, height = size
    left = min(x, x + top_offset - width / 2)
    right = max(x, x + top_offset + width / 2)
    return rl.Rectangle(left, y - height, right - left, height)

  @costed('comparison')
  def _draw_ccm_comparison(self, target, now_ns, rect, renderer, gate, occupied, readouts,
                            bottom_debug, right_debug, alert_height):
    comparison = self._ccm_comparison
    display = comparison['display']
    if comparison['display_mode'] == 'off':
      return
    display['reason'] = gate or comparison['reason'] or 'NOT_DRAWN'
    if gate or comparison['reason'] or target is None:
      return
    trial = comparison['h_plus' if comparison['display_mode'] == 'H+' else 'h_minus']
    projection = {}
    display['projection'] = projection
    if trial['trial_forward_m'] <= 0:
      display['reason'] = 'NONPOSITIVE_TRIAL_FORWARD'
      return
    # Same cache/model/calibration/viewport as the raw primary, translation once.
    vertical = ground_vertical_comparison(comparison, renderer, RADAR_TO_CAMERA)
    if vertical['reason'] is None:
      trial = vertical['plus' if comparison['display_mode'] == 'H+' else 'minus']
      display['applied_axes'] = 'horizontal_and_ground_pitch_trial'
      point = renderer.project_defender_point(trial['trial_forward_m']+RADAR_TO_CAMERA, trial['trial_left_m'],
                                               trial['trial_model_z_m'], audit=projection)
    else:
      display['applied_axes'] = 'horizontal_only'
      display['vertical_unavailable_reason'] = vertical['reason']
      point = renderer.project_defender_lead(trial['trial_forward_m']+RADAR_TO_CAMERA, trial['trial_left_m'], audit=projection)
    projected = point if point is not None else projection.get('unclipped_anchor')
    if projected is None:
      display['reason'] = projection.get('reason') or 'PROJECTION_UNAVAILABLE'
      return
    projection['anchor'] = tuple(projected)
    width, height = LEAD_MARKER_SIZE
    raw_bounds = (comparison.get('raw_triangle') or {}).get('bounds')
    reserved = [r for r in occupied if (r.x, r.y, r.width, r.height) != raw_bounds]
    reserved += readouts+self._full_mode_reserved(rect, bottom_debug, right_debug, alert_height)
    display['paired_body_overlap_allowed'] = True  # The same subject is intentionally drawn twice.
    edge = None
    bounds = rl.Rectangle(point[0]-width/2, point[1], width, height) if point is not None else None
    inside = (bounds is not None and rect.x+2 <= bounds.x and bounds.x+width <= rect.x+rect.width-2
              and rect.y+2 <= bounds.y and bounds.y+height <= rect.y+rect.height-2)
    if not inside:
      # Reuse the original proxy's available rectangle, with the UP tip at its
      # top. Do not rotate or shift the original geometry to manufacture space.
      if projection.get('reason') in (None, 'OUTSIDE_VIEW', 'OUTSIDE_PROJECTION_CLIP'):
        edge = bottom_proxy(projected, getattr(self, '_edge_rect', rect), LEAD_MARKER_SIZE,
                            [*getattr(self, '_edge_reserved', ()), *reserved])
      if edge is None:
        display['reason'] = projection.get('reason') or 'OUTSIDE_VIEW'
        return
      px, py = edge['display_anchor']
      point = (px, py-height)
      edge.update(display_anchor=point, orientation='up')
      projection['edge_proxy'] = edge
      bounds = rl.Rectangle(point[0]-width/2, point[1], width, height)
    blocked = [r for r in reserved if rl.check_collision_recs(bounds, r)]
    display['layout'] = {'revision': 2, 'projected_anchor': tuple(projected),
                         'initial_blockers': tuple((r.x, r.y, r.width, r.height) for r in blocked[:4]),
                         'blockers_omitted': max(0, len(blocked)-4), 'reason': 'ORIGINAL_ANCHOR'}
    # This is annotation placement, not a different ground projection. Keep
    # the true trial point, and require a protected connector for any offset.
    key = (observation_key(self._marker_origin, target), comparison['display_mode'],
           rect.x, rect.y, rect.width, rect.height)
    preferred = self._ccm_layout_choice if self._ccm_layout_key == key else 0
    connector = None
    if edge is None and (blocked or preferred):
      critical = readouts+self._full_mode_reserved(rect, bottom_debug, right_debug, alert_height)
      if any(r.x <= projected[0] <= r.x+r.width and r.y <= projected[1] <= r.y+r.height for r in critical):
        display['reason'] = 'TRIAL_LAYOUT_OVERLAP'
        display['layout']['reason'] = 'SOURCE_ANCHOR_PROTECTED'
        return
      positions = ((0., 0.), (width+12., 0.), (-width-12., 0.), (0., -height-12.), (0., height+12.),
                   (width+12., -height-12.), (-width-12., -height-12.),
                   (width+12., height+12.), (-width-12., height+12.))
      source_boxes = [r for r in occupied if r.x <= projected[0] <= r.x+r.width and r.y <= projected[1] <= r.y+r.height]
      owner = ((min(r.x for r in source_boxes), min(r.y for r in source_boxes),
                max(r.x+r.width for r in source_boxes)-min(r.x for r in source_boxes),
                max(r.y+r.height for r in source_boxes)-min(r.y for r in source_boxes)) if source_boxes else None)
      placed = False
      for index in dict.fromkeys((preferred, *range(len(positions)))):
        dx, dy = positions[index]
        at = (projected[0]+dx, projected[1]+dy)
        candidate = rl.Rectangle(at[0]-width/2, at[1], width, height)
        obstacles = reserved if index == 0 else occupied+critical
        if (candidate.x < rect.x+2 or candidate.x+width > rect.x+rect.width-2
            or candidate.y < rect.y+2 or candidate.y+height > rect.y+rect.height-2
            or any(rl.check_collision_recs(candidate, r) for r in obstacles)):
          continue
        request = LabelConnection(target.slot, tuple(projected),
                                  (candidate.x, candidate.y, width, height), rl.WHITE, owner)
        if index:
          # Plan without drawing first: a blocked connector cannot leave an
          # unlabelled displaced marker suggesting a false position.
          plan = dict(self._connection_plan(((request.slot, request.anchor, request.bounds, request.owner, False),),
                                           tuple((r.x, r.y, r.width, r.height) for r in occupied+critical)))[target.slot]
          if not plan.drawn:
            continue
          connector = self._draw_connections((request,), occupied+critical, paint=self._active_paint)[target.slot]
        point, bounds = at, candidate
        self._ccm_layout_key, self._ccm_layout_choice = key, index
        display['layout'].update(choice=index, reason='KEPT_RELATIVE_PLACEMENT' if index == preferred else
                                 'OFFSET_WITH_CONNECTOR' if index else 'ORIGINAL_ANCHOR',
                                 offset_px=(dx, dy))
        placed = True
        break
      if not placed:
        display['reason'] = 'TRIAL_LAYOUT_OVERLAP'
        display['layout']['reason'] = 'NO_PROTECTED_PLACEMENT'
        return
    elif blocked:
      display['reason'] = 'TRIAL_LAYOUT_OVERLAP'
      display['layout']['reason'] = 'NO_PROTECTED_PLACEMENT'
      return
    else:
      self._ccm_layout_key, self._ccm_layout_choice = key, 0
    if connector is not None:
      display['layout'].update(connector_drawn=connector.drawn, connector_reason=connector.reason,
                               connector_start=connector.start, connector_end=connector.end)
    self._queue_up_marker(point)
    display.update(drawn=True, reason=None, anchor=tuple(point), bounds=(bounds.x, bounds.y, bounds.width, bounds.height))
    projection.update(reason=None, display_anchor=tuple(point))
    occupied.append(bounds)
    if edge is not None:
      x, y = edge['boundary_anchor']
      request = LabelConnection(target.slot, tuple(point), (x-1., y, 2., 2.), rl.WHITE, display['bounds'])
      connector = self._draw_connections((request,), reserved, paint=self._active_paint)[target.slot]
      edge.update(connector_drawn=connector.drawn, connector_reason=connector.reason,
                  connector_start=connector.start, connector_end=connector.end)

  def _protect_proxy_segment(self, projection):
    edge = projection.get('edge_proxy')
    if edge is not None:
      segment = (tuple(edge['display_anchor']), tuple(edge['boundary_anchor']))
      if segment not in self._proxy_segments and len(self._proxy_segments) < 2*RADAR_SLOT_COUNT+4:
        self._proxy_segments.append(segment)

  def _queue_marker(self, *args, **kwargs):
    emit(self._active_paint, self._draw_marker, *args, **kwargs)

  def _queue_up_marker(self, point):
    emit(self._active_paint, self._draw_up_marker, point)

  @staticmethod
  def _draw_up_marker(point):
    x, y = point
    width, height = LEAD_MARKER_SIZE
    # Same winding as DOWN, reflected and reversed. Tip is the true anchor.
    rl.draw_triangle_fan([rl.Vector2(x+width/2, y+height), rl.Vector2(x, y),
                          rl.Vector2(x-width/2, y+height)], 3, rl.BLACK)
    inset = MARKER_OUTLINE/height
    half = width/2*(1-inset)-MARKER_OUTLINE
    rl.draw_triangle_fan([rl.Vector2(x+half, y+height-MARKER_OUTLINE),
                          rl.Vector2(x, y+1.7*MARKER_OUTLINE),
                          rl.Vector2(x-half, y+height-MARKER_OUTLINE)], 3, rl.WHITE)

  def _project(self, target, now_ns, rect, renderer, size=LEAD_MARKER_SIZE, *, audit=None, reserved=()):
    audit = audit if audit is not None else {}
    audit['reason'] = 'NO_TARGET' if target is None else 'EXPIRED_OR_FUTURE'
    if not target_is_current(target, now_ns):
      return None
    audit['reason'] = 'PROJECTION_UNAVAILABLE'
    point = renderer.project_defender_lead(target.distance + RADAR_TO_CAMERA, target.lateral, audit=audit)
    projected = point if point is not None else audit.get('unclipped_anchor')
    if projected is None:
      return None
    audit.update(anchor=tuple(projected))
    if point is not None:
      bounds = self._marker_bounds(point, size)
      if any(rl.check_collision_recs(bounds, r) for r in getattr(self, '_warning_reserved', ())):
        audit['reason'] = 'ALERT_PRIORITY'
        return None
      information = getattr(self, '_information_reserved', ())
      if target.slot is not None and any(rl.check_collision_recs(bounds, r) for r in information):
        blocked = [*getattr(self, '_edge_reserved', ()), *reserved]
        key = observation_key(self._display_snapshot, target)
        preferred = self._display_memory.proxy_sides.get(key)
        edge = information_proxy(point, rect, size, information, blocked,
          lambda a, b: all(self._segment_rect_interval(a, b, (r.x, r.y, r.width, r.height), CONNECTOR_PADDING) is None for r in blocked), preferred)
        if edge is None:
          audit['reason'] = 'INFORMATION_OVERLAY_NO_SPACE'
          return None
        if key is not None:
          self._display_memory.proxy_sides[key] = edge['placement_side']
        audit.update(reason=None, anchor=tuple(point), edge_proxy=edge, display_anchor=edge['display_anchor'])
        return edge['display_anchor']
      if (rect.x+2. <= bounds.x and bounds.x+bounds.width <= rect.x+rect.width-2.
          and rect.y+2. <= bounds.y and bounds.y+bounds.height <= rect.y+rect.height-2.):
        audit['reason'] = None
        return point
      audit['reason'] = 'OUTSIDE_VIEW'
    # Only a positive-depth, calibrated ground projection may become a proxy.
    # Keep the real projection in anchor; the triangle records display_anchor.
    if target.slot is not None and audit.get('reason') in (None, 'OUTSIDE_VIEW', 'OUTSIDE_PROJECTION_CLIP'):
      edge = bottom_proxy(projected, getattr(self, '_edge_rect', rect), size,
                          [*getattr(self, '_edge_reserved', ()), *reserved])
      if edge is not None:
        audit.update(reason=None, edge_proxy=edge, display_anchor=edge['display_anchor'])
        return edge['display_anchor']
    audit['reason'] = audit.get('reason') or 'OUTSIDE_VIEW'
    return None

  def _draw_leads(self, rect, vision_point, radar_point, paired, *, audit=None, radar_size=LEAD_MARKER_SIZE, radar_color=RADAR_COLOR):
    if paired and vision_point is not None and radar_point is not None and math.dist(vision_point, radar_point) < 40.:
      self._queue_marker(vision_point, COMMA_COLOR, RADAR_COLOR)
      bounds = self._marker_bounds(vision_point, LEAD_MARKER_SIZE)
      if audit is not None:
        audit.update((role, Element(True, None, None, tuple(vision_point), (bounds.x, bounds.y, bounds.width, bounds.height)))
                      for role in ('model', 'radar'))
      return [bounds]

    leads = [(point, color, size) for point, color, size in
             ((vision_point, COMMA_COLOR, LEAD_MARKER_SIZE), (radar_point, radar_color, radar_size)) if point is not None]
    offsets = [0.] * len(leads)
    if len(leads) == 2 and rl.check_collision_recs(*(self._marker_bounds(point, size) for point, _, size in leads)):
      leads.sort(key=lambda lead: lead[0][0])
      half_width = leads[0][2][0] / 2
      right_half = leads[1][2][0] / 2
      separation = half_width+right_half+4.
      # Place the two triangle bodies next to each other without moving either tip.
      left_limit = rect.x + half_width + 2.
      right_limit = rect.x + rect.width - right_half - 2.
      left_x, right_x = leads[0][0][0], leads[1][0][0]
      center = (left_x + right_x) / 2
      left_center = max(left_limit, min(center - separation/2, right_limit - separation))
      right_center = left_center + separation
      offsets = [left_center - left_x, right_center - right_x]

    occupied = []
    for (point, color, size), offset in zip(leads, offsets, strict=True):
      if size == LEAD_MARKER_SIZE:
        self._queue_marker(point, color, color, top_offset=offset)
      else:
        self._queue_marker(point, color, color, size, top_offset=offset)
      bounds = self._marker_bounds(point, size, offset)
      occupied.append(bounds)
      if audit is not None:
        audit['model' if color == COMMA_COLOR else 'radar'] = Element(True, None, None, tuple(point),
                                                                                    (bounds.x, bounds.y, bounds.width, bounds.height))
    return occupied

  def _general_marker_geometry(self, point, rect, reserved, target=None):
    """Keep the projected tip fixed; separate only the triangle's upper body.

    Like the existing two-lead drawing, shared/nearby tips can overlap. This
    never pairs sources or says that they refer to the same physical vehicle.
    """
    plain = self._marker_bounds(point, GENERAL_MARKER_SIZE)
    leads = getattr(self, '_lead_marker_bounds', ())
    overlaps = [r for r in reserved if rl.check_collision_recs(plain, r)]
    if not overlaps:
      return plain, 0.
    if any(r not in leads for r in overlaps):
      return None
    half = GENERAL_MARKER_SIZE[0]/2
    offsets = tuple(center-point[0] for center in
                    (min(r.x for r in overlaps)-half-4., max(r.x+r.width for r in overlaps)+half+4.))
    key = observation_key(self._display_snapshot, target)
    preferred = self._display_memory.body_sides.get(key)
    for offset in sorted(offsets, key=lambda value: ((-1 if value < 0 else 1) != preferred, abs(value))):
      if abs(offset) > LEAD_MARKER_SIZE[0]+GENERAL_MARKER_SIZE[0]+4.:
        continue
      bounds = self._marker_bounds(point, GENERAL_MARKER_SIZE, offset)
      body = rl.Rectangle(point[0]+offset-half, bounds.y, GENERAL_MARKER_SIZE[0], bounds.height)
      if (bounds.x < rect.x+2. or bounds.x+bounds.width > rect.x+rect.width-2. or
          any(rl.check_collision_recs(body, r) for r in leads) or
          any(rl.check_collision_recs(bounds, r) for r in reserved if r not in leads)):
        continue
      return bounds, offset
    return None

  def _visible_surrounding(self, targets, radar, occupied, now_ns, rect, renderer, *, audit=None, reservation_kinds=(), excluded_slots=(), limit=MAX_SURROUNDING_MARKERS, waiting=None):
    available = tuple(t for t in targets if t.slot not in excluded_slots and (radar is None or t.slot != radar.slot)
                      and t.distance > 0 and all(math.isfinite(v) for v in (t.distance, t.lateral, t.speed)))
    visible, reserved = [], list(occupied)
    kinds = list(reservation_kinds) if len(reservation_kinds) == len(reserved) else ['reserved']*len(reserved)
    for target in self._display_memory.order(self._display_snapshot, available, limit, waiting=waiting):
      projection = {'membership_reason': self._display_memory.reasons.get(target.slot, 'NORMAL_SLOT_LIMIT')}
      if audit is not None:
        audit[target.slot] = projection
      if len(visible) == limit:
        projection['reason'] = 'NORMAL_SLOT_LIMIT'
        continue
      point = self._project(target, now_ns, rect, renderer, GENERAL_MARKER_SIZE, audit=projection, reserved=reserved)
      if point is None:
        continue
      bounds = self._marker_bounds(point, GENERAL_MARKER_SIZE)
      geometry = self._general_marker_geometry(point, rect, reserved, target)
      if geometry is not None:
        bounds, offset = geometry
        projection.update(marker_top_offset_px=offset, marker_layout_reason='SEPARATE_UPPER_BODY' if offset else 'ORIGINAL_ANCHOR_BODY',
                          source_pairing=False)
        visible.append(target)
        reserved.append(bounds)
        kinds.append('ordinary_marker')
      else:
        projection['reason'] = 'NORMAL_LAYOUT_OVERLAP'
        projection['blocked_by'] = [(kind, (other.x, other.y, other.width, other.height))
                                    for kind, other in zip(kinds, reserved, strict=True)
                                    if rl.check_collision_recs(bounds, other)][:4]
    return tuple(visible)

  @staticmethod
  def _full_mode_reserved(rect, bottom_debug, right_debug, alert_height):
    return [r for _, r in DefenderLeadMarkers._full_mode_reservations(rect, bottom_debug, right_debug, alert_height)]

  @staticmethod
  def _full_mode_reservations(rect, bottom_debug, right_debug, alert_height):
    scale = .5 if rect.height < 700 else 1.
    reserved = []
    gear = gear_readout_rect(rect, 440. * scale, bottom_debug=bottom_debug, right_debug=right_debug, alert_height=alert_height)
    if gear is not None:
      # Reserve the gear, receive status and driver-icon stack as one area.
      reserved.append(('gear_status_icons', rl.Rectangle(rect.x, gear.y, gear.x - rect.x + gear.width, rect.y + rect.height - gear.y)))
    bottom = max(alert_height, 61. if bottom_debug else 0.)
    if bottom:
      reserved.append(('alert_or_bottom_debug', rl.Rectangle(rect.x, rect.y + rect.height - bottom, rect.width, bottom)))
    if right_debug:
      reserved.append(('right_debug', rl.Rectangle(rect.x + rect.width - 224., rect.y, 224., rect.height)))
    return reserved

  @costed('surrounding')
  def _draw_surrounding(self, now_ns, rect, renderer, occupied, readout_bounds, *, audit=None, all_slots=False,
                        protected=(), connections=None, projections=None, triangles=None):
    reserved = list(occupied) + list(protected)
    if readout_bounds is not None:
      reserved.append(readout_bounds)
    key = None
    if isinstance(renderer, ProjectionCache) and renderer.key is not None:
      key = (renderer.key, (rect.x, rect.y, rect.width, rect.height), id(gui_app.font(FontWeight.BOLD)),
             tuple((t.slot, t.distance, t.lateral, target_is_current(t, now_ns), observation_key(self._surrounding_origin, t))
                   for t in self._surrounding),
             tuple((r.x, r.y, r.width, r.height) for r in reserved), all_slots, tuple(getattr(self, '_proxy_segments', ())))
    if key is not None and key == self._layout_key:
      self._layout_hits += 1
      for target, (projection, element, requests, triangle) in zip(self._surrounding, self._layout_plan, strict=True):
        if triangle.drawn:
          self._queue_marker(triangle.anchor, SURROUNDING_COLOR, SURROUNDING_COLOR, GENERAL_MARKER_SIZE,
                            top_offset=projection.get('marker_top_offset_px', 0.))
        if element.drawn:
          bounds = rl.Rectangle(*element.bounds)
          emit(self._active_paint, rl.draw_rectangle_rounded, bounds, .12, 8, rl.Color(0, 0, 0, 230))
          emit(self._active_paint, rl.draw_text_ex, font_fallback(gui_app.font(FontWeight.BOLD)), element.text,
                          rl.Vector2(bounds.x+6., bounds.y+4.), SURROUNDING_SLOT_SIZE, 0, SURROUNDING_COLOR)
        if projections is not None:
          current_projection = dict(projection)
          if element.drawn and 'label_layout' in projection:
            current_projection['label_layout'] = {**projection['label_layout'], 'reason': 'CACHED_CURRENT_GEOMETRY'}
          projections[target.slot] = current_projection
        if audit is not None:
          audit.append((target, element))
        if triangles is not None:
          triangles[target.slot] = triangle
        if connections is not None:
          connections.extend(requests)
      return
    self._layout_misses += 1
    plan = []
    self._layout_key = None
    prepared = []
    # Reserve all current marker bodies before placing any numbers. An earlier
    # slot's label must not make a later valid marker blink out of existence.
    for target in self._surrounding:
      projection = {'membership_reason': self._display_memory.reasons.get(target.slot, 'ALL_SLOT_MODE')}
      point = self._project(target, now_ns, rect, renderer, GENERAL_MARKER_SIZE, audit=projection, reserved=reserved)
      triangle = Element(reason=projection['reason'], anchor=projection.get('anchor'))
      if point is not None:
        geometry = self._general_marker_geometry(point, rect, reserved, target)
        if geometry is None:
          projection['reason'], point = 'GENERAL_MARKER_OVERLAP', None
          triangle = Element(reason=projection['reason'], anchor=projection.get('anchor'))
        else:
          marker_bounds, offset = geometry
          body_key = observation_key(self._display_snapshot, target)
          if body_key is not None and offset:
            self._display_memory.body_sides[body_key] = -1 if offset < 0 else 1
          projection.update(marker_top_offset_px=offset, marker_layout_reason='SEPARATE_UPPER_BODY' if offset else 'ORIGINAL_ANCHOR_BODY',
                            source_pairing=False)
          self._queue_marker(point, SURROUNDING_COLOR, SURROUNDING_COLOR, GENERAL_MARKER_SIZE, top_offset=offset)
          triangle = Element(True, None, None, tuple(point),
                             (marker_bounds.x, marker_bounds.y, marker_bounds.width, marker_bounds.height))
          reserved.append(marker_bounds)
      if point is not None:
        self._protect_proxy_segment(projection)
      prepared.append((target, point, projection, triangle))
    for target, point, projection, triangle in prepared:
      labels, requests = [], []
      if point is None:
        element = Element(reason=projection['reason'], anchor=projection.get('anchor'))
      else:
        bounds = self._stable_slot_label(target, point, rect, reserved, SURROUNDING_COLOR, SURROUNDING_SLOT_SIZE,
                                         alternates=True, audit=labels, connections=requests, owner=triangle.bounds,
                                         placement_audit=projection)
        if bounds is not None:
          reserved.append(bounds)
        element = labels[0]
      if projections is not None:
        projections[target.slot] = projection
      if triangles is not None:
        triangles[target.slot] = triangle
      if audit is not None:
        audit.append((target, element))
      if connections is not None:
        connections.extend(requests)
      plan.append((projection, element, tuple(requests), triangle))
    if key is not None:
      self._layout_key, self._layout_plan = key, tuple(plan)

  def _stable_slot_label(self, target, *args, placement_audit=None, **kwargs):
    preferred = self._display_memory.preferred(self._display_snapshot, target)
    layout = {'observation_key': observation_key(self._display_snapshot, target), 'preferred': preferred}
    result = self._draw_slot_label(target, *args, preferred_placement=preferred, placement_audit=layout,
                                   edge_proxy=bool(placement_audit and placement_audit.get('edge_proxy')), paint=self._active_paint,
                                   protected_segments=getattr(self, '_proxy_segments', ()), **kwargs)
    if layout.get('used') is not None:
      self._display_memory.placed(self._display_snapshot, target, layout['used'])
    if placement_audit is not None:
      placement_audit['label_layout'] = layout
    return result

  @classmethod
  def _draw_slot_label(cls, target, point, rect, reserved, color, size, *, lead=False, alternates=False, audit=None, connections=None, owner=None, trial=False, trial_prefix=False, preferred_placement=None, placement_audit=None, edge_proxy=False, paint=None, protected_segments=()):
    label = cls._slot_label(target)
    if label and edge_proxy:
      label += '*'
    if label and trial:
      label = '?'+label if trial_prefix else label+'?'
    if not label:
      if audit is not None:
        audit.append(Element(reason='INVALID_SLOT'))
      return None
    font = font_fallback(gui_app.font(FontWeight.BOLD))
    text_size = measure_text_cached(font, label, size)
    width, height = text_size.x + 12., text_size.y + 8.
    x, y = point
    if lead or alternates:
      placements = ((x - width / 2, y - LEAD_MARKER_SIZE[1] - 6. - height),
                    (x + LEAD_MARKER_SIZE[0] / 2 + 6., y - height),
                    (x - LEAD_MARKER_SIZE[0] / 2 - 6. - width, y - height))
    else:
      placements = ((x - width / 2, y - height),)
    outside = collision = False
    order = tuple(range(len(placements)))
    if preferred_placement in order:
      order = (preferred_placement, *(i for i in order if i != preferred_placement))
    for placement_index in order:
      left, top = placements[placement_index]
      bounds = rl.Rectangle(left, top, width, height)
      if (left < rect.x + 4. or left + width > rect.x + rect.width - 4.
          or top < rect.y + 4. or top + height > rect.y + rect.height - 4.):
        outside = True
        continue
      if (any(rl.check_collision_recs(bounds, other) for other in reserved)
          or any(cls._segment_rect_interval(a,b,(bounds.x,bounds.y,bounds.width,bounds.height),CONNECTOR_PADDING) is not None
                 for a,b in protected_segments)):
        collision = True
        continue
      emit(paint, rl.draw_rectangle_rounded, bounds, .12, 8, rl.Color(0, 0, 0, 230))
      emit(paint, rl.draw_text_ex, font, label, rl.Vector2(left + 6., top + 4.), size, 0, color)
      if audit is not None:
        audit.append(Element(True, None, label, tuple(point), (bounds.x, bounds.y, bounds.width, bounds.height)))
      if connections is not None and not (lead and placement_index == 0):
        nearest = (max(bounds.x, min(x, bounds.x + bounds.width)), max(bounds.y, min(y, bounds.y + bounds.height)))
        if math.dist(point, nearest) > 2 * CONNECTOR_PADDING:
          connections.append(LabelConnection(target.slot, tuple(point), (bounds.x, bounds.y, bounds.width, bounds.height),
                                              color, owner))
      if placement_audit is not None:
        placement_audit.update(used=placement_index, reason='KEPT_RELATIVE_PLACEMENT' if placement_index == preferred_placement else
                               'CHANGED_FOR_CURRENT_GEOMETRY' if preferred_placement is not None else 'INITIAL_PLACEMENT')
      return bounds
    if placement_audit is not None:
      placement_audit.update(used=None, reason='NO_CURRENT_PLACEMENT')
    if audit is not None:
      reason = 'NO_LABEL_PLACEMENT' if outside and collision else 'LABEL_COLLISION' if collision else 'OUTSIDE_VIEW'
      audit.append(Element(reason=reason, text=label, anchor=tuple(point)))
    return None

  @staticmethod
  def _segment_rect_interval(start, end, bounds, padding=0.):
    """Closed segment versus expanded axis-aligned rectangle, no GPU query."""
    left, top, width, height = bounds
    right, bottom = left+width+padding, top+height+padding
    left, top = left-padding, top-padding
    # Current broad phase only; no old coordinates or persistent visibility.
    # Keep the original narrow test for inverted/invalid geometry as well.
    if width >= 0 and height >= 0 and (
        (start[0] < left and end[0] < left) or (start[0] > right and end[0] > right)
        or (start[1] < top and end[1] < top) or (start[1] > bottom and end[1] > bottom)):
      return None
    enter, leave = 0., 1.
    for p, q, low, high in ((start[0], end[0], left, right), (start[1], end[1], top, bottom)):
      delta = q - p
      if abs(delta) < 1e-9:
        if p < low or p > high:
          return None
        continue
      near, far = sorted(((low - p) / delta, (high - p) / delta))
      enter, leave = max(enter, near), min(leave, far)
      if enter > leave:
        return None
    return enter, leave

  @classmethod
  def _draw_connections(cls, requests, obstacles, *, paint=None):
    blocked = tuple((r.x, r.y, r.width, r.height) for r in obstacles)
    keys = tuple((r.slot, r.anchor, r.bounds, r.owner, r.adjacent) for r in requests)
    results = dict(cls._connection_plan(keys, blocked))
    for request in requests:
      result = results[request.slot]
      if result.drawn:
        first, last = rl.Vector2(*result.start), rl.Vector2(*result.end)
        emit(paint, rl.draw_line_ex, first, last, CONNECTOR_WIDTH+2., rl.BLACK)
        emit(paint, rl.draw_line_ex, first, last, CONNECTOR_WIDTH, request.color)
    return results

  @classmethod
  @lru_cache(maxsize=32)
  def _connection_plan(cls, requests, blocked):
    results = {}
    for slot, point, bounds, owner, adjacent in requests:
      if adjacent:
        results[slot] = Connector(reason='ADJACENT')
        continue
      x, y, width, height = bounds
      end = (max(x, min(point[0], x + width)), max(y, min(point[1], y + height)))
      distance = math.dist(point, end)
      if not math.isfinite(distance):
        results[slot] = Connector(reason='INVALID_GEOMETRY')
        continue
      if distance <= 2 * CONNECTOR_PADDING:
        results[slot] = Connector(reason='ADJACENT')
        continue
      direction = ((end[0] - point[0]) / distance, (end[1] - point[1]) / distance)
      start_distance = CONNECTOR_PADDING
      if owner is not None:
        interval = cls._segment_rect_interval(point, end, owner, CONNECTOR_PADDING)
        if interval is not None and interval[0] == 0.:
          start_distance = interval[1] * distance + CONNECTOR_PADDING
      if start_distance + CONNECTOR_PADDING >= distance:
        results[slot] = Connector(reason='ADJACENT')
        continue
      start = tuple(point[i] + direction[i] * start_distance for i in (0, 1))
      end = tuple(end[i] - direction[i] * CONNECTOR_PADDING for i in (0, 1))
      # The destination label is excluded: the endpoint stops just before it.
      # Owner clipping above protects the actual triangle, including a merged one.
      if any(cls._segment_rect_interval(start, end, obstacle, CONNECTOR_PADDING) is not None
             for obstacle in blocked if obstacle != bounds):
        results[slot] = Connector(False, 'PROTECTED_OVERLAY', start, end)
        continue
      first, last = rl.Vector2(*start), rl.Vector2(*end)
      results[slot] = Connector(True, None, (first.x, first.y), (last.x, last.y))
    return tuple(results.items())

  @staticmethod
  def _slot_label(target):
    slot = target.slot if target is not None else None
    return f'{slot:02d}' if type(slot) is int and 0 <= slot < RADAR_SLOT_COUNT else ''

  @classmethod
  def _format_target(cls, target, *, metric=True, include_slot=True):
    if target is None:
      return '-'
    if metric:
      value = f'{target.distance:.0f}  {target.speed:+.1f}'
    else:
      value = f'{target.distance / .3048:.0f}  {target.speed * CV.MS_TO_MPH:+.1f}'
    label = cls._slot_label(target) if include_slot else ''
    return f'{label} {value}' if label else value

  @staticmethod
  def _draw_marker(point, left_color, right_color, size=LEAD_MARKER_SIZE, top_offset=0.):
    x, y = point
    width, height = size
    top_x = x + top_offset
    top_y = y - height
    half_width = width / 2
    left = rl.Vector2(top_x - half_width, top_y)
    right = rl.Vector2(top_x + half_width, top_y)
    rl.draw_triangle_fan([left, rl.Vector2(x, y), right], 3, rl.BLACK)

    inset = MARKER_OUTLINE / height
    inner_y = top_y + MARKER_OUTLINE
    inner_left = rl.Vector2(left.x + (x - left.x) * inset + MARKER_OUTLINE, inner_y)
    inner_right = rl.Vector2(right.x + (x - right.x) * inset - MARKER_OUTLINE, inner_y)
    inner_tip = rl.Vector2(x + 1.7 * inset * top_offset, y - 1.7 * MARKER_OUTLINE)
    if left_color == right_color:
      rl.draw_triangle_fan([inner_left, inner_tip, inner_right], 3, left_color)
    else:
      middle = rl.Vector2((inner_left.x + inner_right.x) / 2, inner_y)
      rl.draw_triangle_fan([inner_left, inner_tip, middle], 3, left_color)
      rl.draw_triangle_fan([middle, inner_tip, inner_right], 3, right_color)

  @staticmethod
  def _readout_bounds(rect, *, bottom_debug=False, right_debug=False, alert_height=0):
    # Use the same reserved icon/status stack as the gear, even when gear is hidden.
    scale = .5 if rect.height < 700 else 1.
    gear = gear_readout_rect(rect, 440. * scale, bottom_debug=bottom_debug,
                             right_debug=right_debug, alert_height=alert_height)
    if gear is None:
      return None
    height, gap = READOUT_HEIGHT * scale, 12. * scale
    width = min(640.*scale, rect.width*.4,
                rect.x+rect.width-gear.x-24.*scale-(224. if right_debug else 0.))
    bounds = rl.Rectangle(gear.x, gear.y - gap - height, width, height)
    return bounds if bounds.y >= rect.y + 24. * scale else None

  @classmethod
  def _readout_layout(cls, bounds, vision, radar, *, metric=True, comparison=False, lead_one=None, radar_label=None, unconfirmed=False):
    """Bounded two-row layout. The trial has no separate relative speed."""
    if not all(math.isfinite(v) and v > 0 for v in (bounds.width, bounds.height)):
      return {'bounds': None, 'reason': 'INVALID_READOUT_BOUNDS', 'cells': (), 'font': None, 'scale': 1.}
    font = font_fallback(gui_app.font(FontWeight.BOLD))
    scale = bounds.height / READOUT_HEIGHT
    padding, gap = 14. * scale, 28. * scale
    base_size = READOUT_VALUE_SIZE * scale
    columns = []
    if comparison:
      value = candidate_text(radar.distance, metric) if radar is not None and not unconfirmed else None
      columns.append(('trial', value or '-', None, TRIAL_COLOR,
                      (None if value is not None else 'UNCONFIRMED_RADAR_SELECTION' if unconfirmed
                       else 'NO_RADAR_CANDIDATE' if radar is None else 'INVALID_DISTANCE', None)))
    for role, target, color in (('model', vision, COMMA_COLOR), ('radar', radar, SURROUNDING_COLOR if unconfirmed else RADAR_COLOR)):
      if role == 'model' and lead_one is not None:
        distance_value, speed_value = lead_one.distance_m, lead_one.relative_speed_mps
        distance_reason = lead_one.reason or ('INVALID_PROCESSED_DISTANCE' if distance_value is None else None)
        speed_reason = lead_one.reason or ('INVALID_PROCESSED_SPEED' if speed_value is None else None)
      else:
        distance_value, speed_value = (target.distance, target.speed) if target is not None else (None, None)
        distance_reason = speed_reason = None if target is not None else 'PLACEHOLDER'
      display_distance = distance_value if metric or distance_value is None else distance_value / .3048
      distance = format(display_distance, '.1f' if role == 'model' else '.0f') if display_distance is not None else '-'
      speed = f'{speed_value if metric else speed_value * CV.MS_TO_MPH:+.1f}' if speed_value is not None else '-'
      if role == 'radar' and radar_label is not None and distance_value is not None:
        distance = f'{radar_label} {distance}'
      columns.append((role, distance, speed, color, (distance_reason, speed_reason)))
    templates = {'trial': ('9999.9',), 'model': ('9999.9', '-999.9'), 'radar': ('?39 9999', '-999.9')}
    widths = [max(measure_text_cached(font, text, base_size).x for text in templates[column[0]]) for column in columns]
    available = bounds.width-2*padding-gap*(len(columns)-1)
    factor = min(1., available/max(sum(widths), 1.))
    if factor < 40./READOUT_VALUE_SIZE or bounds.height <= 0:
      return {'bounds': None, 'reason': 'INSUFFICIENT_READOUT_SPACE', 'cells': (), 'font': font, 'scale': scale}
    size = rl.Vector2(base_size*factor, 0.).x  # Match raylib's float argument exactly.
    left, cells = bounds.x+padding, []
    for index, (role, distance, speed, color, reasons) in enumerate(columns):
      for row, text in enumerate((distance, speed)):
        if text is None:
          continue
        measured = measure_text_cached(font, text, size)
        if measured.x > widths[index]*factor:
          text, measured = '-', measure_text_cached(font, '-', size)
          reason = 'VALUE_EXCEEDS_FIXED_CELL'
        else:
          reason = reasons[row]
        top = bounds.y+bounds.height*(.25+row*.5)-measured.y/2
        cells.append((role, row, index, text, color, size,
                      (left, top, measured.x, measured.y), reason))
      left += widths[index]*factor+gap
    cells.sort(key=lambda cell: (cell[1], cell[2]))
    return {'bounds': rl.Rectangle(bounds.x, bounds.y, bounds.width, bounds.height), 'reason': None,
            'radar_display_state': 'unconfirmed' if unconfirmed else 'selected',
            'cells': tuple(cells), 'font': font, 'scale': scale}

  @classmethod
  def _draw_readout(cls, bounds, vision, radar, *, metric=True, audit=None, comparison=False,
                    comparison_audit=None, background_audit=None, cells_audit=None, layout=None, paint=None):
    layout = layout if layout is not None else cls._readout_layout(bounds, vision, radar, metric=metric, comparison=comparison)
    if layout['bounds'] is None:
      if audit is not None:
        audit.extend((Element(reason=layout['reason']), Element(reason=layout['reason'])))
      if comparison_audit is not None and comparison:
        comparison_audit.update(drawn=False, reason=layout['reason'])
      return
    cells, scale, font = layout['cells'], layout['scale'], layout['font']
    padding = 14.*scale
    # Paint row backgrounds first, only under the actual strings. The trial's
    # empty speed cell has no background and no invented speed/placeholder.
    for cell in cells:
      row, box = cell[1], cell[6]
      background = rl.Rectangle(box[0]-padding, bounds.y+row*bounds.height/2, box[2]+2*padding, bounds.height/2)
      emit(paint, rl.draw_rectangle_rounded, background, .24, 8, rl.Color(0, 0, 0, 174))
      if background_audit is not None:
        background_audit.append((row, (background.x, background.y, background.width, background.height)))
    distances = {}
    for role, row, column, text, color, size, box, reason in cells:
      position = rl.Vector2(box[0], box[1])
      box = (position.x, position.y, box[2], box[3])
      emit(paint, rl.draw_text_ex, font, text, position, size, 0, color)
      if cells_audit is not None:
        cells_audit.append({'role': role, 'row': row, 'column': column, 'text': text, 'drawn': True,
                            'selection_state': layout.get('radar_display_state') if role == 'radar' else None,
                            'reason': reason, 'bounds': box, 'font_size': size,
                            'color_rgba': (color.r, color.g, color.b, color.a),
                            'unit': ('m' if metric else 'ft') if row == 0 else ('m/s' if metric else 'mph')})
      if row == 0:
        distances[role] = Element(True, reason, text, None, box)
        if role == 'trial' and comparison_audit is not None:
          comparison_audit.update(drawn=reason is None, reason=reason, placeholder_drawn=reason is not None,
                                  text=text, distance_unit='m' if metric else 'ft',
                                  color_rgba=(color.r, color.g, color.b, color.a), font_size=size, bounds=box,
                                  layout_revision=READOUT_LAYOUT_REVISION, row=row, column=column)
    if audit is not None:
      audit.extend(distances[role] for role in ('model', 'radar'))
