import math
from collections import Counter
import threading
import time
from typing import NamedTuple

from capnp import KjException
import pyray as rl

from openpilot.cereal import messaging
from openpilot.common.realtime import drop_realtime
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.ui.landrover.marker_diagnostics import Connector, Element, Item, RenderDiagnostics, render_payload, source_for
from openpilot.selfdrive.ui.landrover.marker_journal import MarkerJournal
from openpilot.selfdrive.ui.onroad.defender_gear import readout_rect as gear_readout_rect
from openpilot.selfdrive.ui.landrover.distance_comparison import candidate_text
from openpilot.selfdrive.ui.onroad.defender_radar import RADAR_DBC_NAME, MarkerDiagnostics, RadarMarkerScans, model_target, select_radar_target, target_is_current
from openpilot.system.ui.lib.application import FontWeight, font_fallback, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.landrover.radar_dbc import RADAR_BUS, RADAR_SLOT_COUNT
from opendbc.car.landrover.radar_interface import SCAN_TIMEOUT_NS


COMMA_COLOR = rl.Color(45, 255, 85, 255)
RADAR_COLOR = rl.Color(0, 220, 255, 255)
SURROUNDING_COLOR = rl.Color(255, 160, 25, 255)
MAX_SURROUNDING_MARKERS = 4
LEAD_MARKER_SIZE = (56., 44.)
SURROUNDING_LABEL_BOUNDS = (112., 64.)
LEAD_SLOT_SIZE = 48.
SURROUNDING_SLOT_SIZE = 42.
MARKER_OUTLINE = 5.
READOUT_VALUE_SIZE = 56.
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
    self._markers = ()
    self._surrounding = ()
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
    self._journal = None
    self._journal_pending = None
    self._journal_submitted_draw = 0
    self._journal_at_ns = 0
    self.distance_comparison = False
    self._candidate_display = {'drawn': False, 'reason': 'NOT_DRAWN'}
    self._readout_backgrounds = ()
    self.camera_context = None
    self.viewport_context = None
    self.model_clock_context = None

  def stop(self, reason="STOPPED"):
    self.camera_context = None
    self.viewport_context = None
    self.model_clock_context = None
    self.distance_comparison = False
    self.suppress(reason)
    self._enabled = False
    self._stop.set()
    self._markers = ()
    self._surrounding = ()
    self._last_targets = None
    self._last_model_time = 0
    self._snapshot = None

  def _publish_receiver_state(self, decoder):
    snapshot = decoder.snapshot()
    if hasattr(decoder, 'lifecycles'):
      snapshot = (*snapshot, decoder.lifecycles)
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
                   sample_matches_current_decision=sample is not None and sample['audit_ns'] == decision.get('decision_ns'),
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

  def _run(self):
    try:
      drop_realtime()
      try:
        self._journal = MarkerJournal()
        self._journal.start()
      except Exception:
        self._journal = None
        cloudlog.exception('Marker JSON writer could not start; receiver continues')
      decoder = RadarMarkerScans()
      sock = messaging.sub_sock('can', timeout=50)
      while not self._stop.is_set():
        msg = messaging.recv_one(sock)
        if msg is None or not msg.valid:
          decoder.expire(time.monotonic_ns())
          self._publish_receiver_state(decoder)
          continue
        frames = [CanData(m.address, m.dat, m.src) for m in msg.can if m.src == RADAR_BUS and m.address in decoder.decoder.layout.messages]
        if frames:
          decoder.update(msg.logMonoTime, frames)
        else:
          decoder.expire(time.monotonic_ns())
        self._publish_receiver_state(decoder)
    except (OSError, RuntimeError, KeyError, AttributeError, KjException):
      cloudlog.exception('Defender radar marker receiver stopped')
      self._targets = ()
      self._snapshot = None
    finally:
      # Best effort only: rate limits and shutdown can leave terminal state
      # unreported. No UI wait, new receiver or synchronous UI log is added.
      if 'decoder' in locals():
        try:
          self._report_receiver_state(decoder.snapshot())
        except Exception:
          self._render_diagnostics.failures += 1
      if self._journal is not None:
        try:
          if self._journal_pending is not None:
            self._journal.submit(self._journal_pending)
          self._journal.close()  # Receiver thread only, never join from draw/stop.
        except Exception:
          cloudlog.exception('Marker JSON writer cleanup failed')

  def _start(self):
    if self._enabled or (self._thread is not None and self._thread.is_alive()):
      return
    self._enabled = True
    self._stop.clear()
    self._targets = ()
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
    self._thread = threading.Thread(target=self._run, name='defender_radar_markers', daemon=True)
    self._thread.start()

  def _record_render(self, now_ns, model_ns, model_event_ns, metric, merged, snapshot, items,
                     *, gate=None, all_slots=False, surrounding_enabled=False):
    try:
      slots = snapshot[6] if all_slots and snapshot is not None and len(snapshot) > 6 else ()
      self._render_diagnostics.record(now_ns, model_ns, model_event_ns, self._marker_decision_ns, metric, merged,
                                      snapshot[3] if snapshot is not None else None, items,
                                      gate=gate, all_slots=all_slots, slots=slots, surrounding_enabled=surrounding_enabled)
      self._render_pending = (self._render_diagnostics.instance, self._render_diagnostics.snapshot())
      lifecycle_rows = []
      for item in items:
        origin = self._surrounding_origin if item.role == 'surrounding' else self._marker_origin
        if item.target is not None and item.target.slot is not None:
          lifecycle = (origin[7][item.target.slot] if origin is not None and len(origin) > 7 and
                       len(origin[7]) > item.target.slot and item.source.publication == origin[3] else None)
          lifecycle_rows.append((item.role, item.target.slot, lifecycle))
      context = {'distance_comparison_enabled': self.distance_comparison,
                 'distance_candidate_display': dict(self._candidate_display),
                 'readout_backgrounds': tuple(self._readout_backgrounds), 'camera': self.camera_context, 'viewport': self.viewport_context, 'model_clock': self.model_clock_context,
                 'colors_rgba': {role: (color.r, color.g, color.b, color.a) for role, color in
                                 (('model', COMMA_COLOR), ('radar', RADAR_COLOR), ('surrounding', SURROUNDING_COLOR))},
                 'lifecycle_columns': ['slot', 'host_generation', 'boundary_reason', 'index_raw', 'classification_raw',
                                       'reinitialized', 'consecutive_publication', 'publication_counter_u8'],
                 'draw_time_semantics': 'CLOCK_MONOTONIC sampled at marker draw entry, before drawing commands'}
      received = self._snapshot
      context['receiver_observation'] = ({
        'publication': received[3]._asdict() if received[3] is not None else None,
        'slot_states': received[2], 'decode_counts': received[5],
        'lifecycles': received[7] if len(received) > 7 else None,
        'semantics': 'receiver observation at handoff; may differ from cached draw item sources',
      } if received is not None else None)
      self._journal_pending = (*self._render_pending, context, self._diagnostics.snapshot(), tuple(lifecycle_rows))
    except Exception:
      self._render_diagnostics.failures += 1
      self._render_pending = None  # Do not present the previous draw as current.
      self._journal_pending = None

  def suppress(self, reason):
    self._candidate_display = {'drawn': False, 'reason': reason}
    self._readout_backgrounds = ()
    self._record_render(time.monotonic_ns(), None, None, None, False, None, (), gate=reason)

  def draw(self, rect, renderer, sm, show_surrounding=False, *, metric=True, bottom_debug=False, right_debug=False, alert_height=0, all_slots=False):
    self._start()
    self._candidate_display = {'drawn': False, 'reason': 'NOT_DRAWN' if self.distance_comparison else 'OPTION_OFF'}
    self._readout_backgrounds = ()
    now_ns = time.monotonic_ns()
    model = sm['modelV2']
    model_event_ns = sm.logMonoTime['modelV2']
    model_time = model.timestampEof or model_event_ns
    if not sm.valid['modelV2'] or not self._is_fresh(model_time, now_ns):
      self._markers = ()
      self._surrounding = ()
      self._last_targets = None
      self._candidate_display['reason'] = 'MODEL_STALE'
      self._diagnostics.record_model_stale(now_ns, model_time)
      self._pending_audit = self._diagnostics.snapshot()
      self._record_render(now_ns, model_time, model_event_ns, metric, False, self._snapshot, (), gate='MODEL_STALE', all_slots=all_slots)
      return

    snapshot = self._snapshot
    targets = snapshot[0] if snapshot is not None else self._targets
    receipts = snapshot[1] if snapshot is not None else {}
    expired = any(target is not None and not target_is_current(target, now_ns) for target in self._markers[:2])
    refresh = targets is not self._last_targets or model_time != self._last_model_time or expired
    if refresh:
      vision = model_target(model, model_time)
      publication = snapshot[3]._asdict() if snapshot is not None and snapshot[3] is not None else None
      decision = {'decision_ns': now_ns, 'model_ns': model_time, 'publication': publication}
      audit = {'audit_ns': now_ns, 'model_ns': model_time, 'selection_audit_publication': publication} if self._diagnostics.audit_due(now_ns) else None
      radar, paired = select_radar_target(targets, vision, model.position.x, model.position.y, now_ns,
                                           audit=audit, receipts=receipts, decision=decision)
      if audit is not None:
        self._diagnostics.record_sample(audit)
      self._diagnostics.record_selection(decision, snapshot[2] if snapshot is not None else ())
      self._markers = (vision, radar, paired)
      self._marker_origin = snapshot
      self._marker_decision_ns = now_ns
      self._last_targets = targets
      self._last_model_time = model_time

    vision, radar, paired = self._markers
    projections = [{}, {}]
    vision_point = self._project(vision, now_ns, rect, renderer, audit=projections[0])
    radar_point = self._project(radar, now_ns, rect, renderer, audit=projections[1])
    state = 'NO_RADAR_CANDIDATE' if radar is None else 'RADAR_NOT_PROJECTED' if radar_point is None else 'RADAR_VISIBLE'
    # Legacy v2 means projected lead state, not final text/panel success.
    self._diagnostics.record_display(state, radar.slot if radar is not None else None, now_ns)
    triangles, labels, readouts, surrounding, connections = {}, [], [], [], []
    slot_projections = {}
    occupied = self._draw_leads(rect, vision_point, radar_point, paired, audit=triangles)
    readout_bounds = self._readout_bounds(rect, bottom_debug=bottom_debug, right_debug=right_debug,
                                         alert_height=alert_height) if occupied else None
    comparison_bounds = self._comparison_bounds(rect, readout_bounds) if self.distance_comparison and radar_point is not None else None
    reserved_readouts = ([readout_bounds] if readout_bounds is not None else []) + ([comparison_bounds] if comparison_bounds is not None else [])
    if self.distance_comparison:
      self._candidate_display['reason'] = (projections[1].get('reason') if radar_point is None else
                                            'NO_READOUT_SPACE' if readout_bounds is None else 'NO_COMPARISON_ROW_SPACE')
    if occupied and radar_point is not None:
      anchor = vision_point if paired and vision_point is not None and math.dist(vision_point, radar_point) < 40. else radar_point
      reserved = occupied + reserved_readouts
      owner = triangles.get('radar')
      label_bounds = self._draw_slot_label(radar, anchor, rect, reserved, RADAR_COLOR, LEAD_SLOT_SIZE, lead=True, audit=labels,
                                           connections=connections, owner=owner.bounds if owner is not None else None)
      if label_bounds is not None:
        occupied.append(label_bounds)

    if show_surrounding or all_slots:
      mode_changed = all_slots != getattr(self, '_surrounding_all_slots', False)
      all_source_changed = (all_slots and snapshot is not None and len(snapshot) > 6
                            and (self._surrounding_origin is None or len(self._surrounding_origin) <= 6
                                 or snapshot[6] is not self._surrounding_origin[6]))
      if refresh or mode_changed or all_source_changed:
        if all_slots and snapshot is not None and len(snapshot) > 6:
          self._surrounding = tuple(s.target for s in snapshot[6]
                                    if s.state == 'occupied' and s.target is not None and s.target.distance > 0
                                    and all(math.isfinite(v) for v in (s.target.distance, s.target.lateral, s.target.speed))
                                    and (radar is None or s.slot != radar.slot))
        else:
          self._surrounding = self._visible_surrounding(targets, radar, occupied, now_ns, rect, renderer)
        self._surrounding_origin = snapshot
        self._surrounding_all_slots = all_slots
      protected = self._full_mode_reserved(rect, bottom_debug, right_debug, alert_height) if all_slots else ()
      self._draw_surrounding(now_ns, rect, renderer, occupied, readout_bounds, audit=surrounding,
                             all_slots=all_slots, protected=(*protected, *([comparison_bounds] if comparison_bounds is not None else [])),
                             connections=connections, projections=slot_projections)
    else:
      self._surrounding = ()
      self._surrounding_origin = None
      self._surrounding_all_slots = False

    backgrounds = []
    if readout_bounds is not None:
      self._draw_readout(readout_bounds, vision if vision_point is not None else None,
                         radar if radar_point is not None else None, metric=metric, audit=readouts,
                         comparison_bounds=comparison_bounds, comparison_audit=self._candidate_display, background_audit=backgrounds)
      self._readout_backgrounds = tuple(backgrounds)

    line_results = {}
    if connections:
      # Check after all label positions are known, including labels drawn later
      # than the requesting slot. Lines must not cross those text backgrounds.
      obstacles = list(occupied)
      obstacles.extend(rl.Rectangle(*element.bounds) for _, element in surrounding if element.drawn)
      obstacles.extend(reserved_readouts)
      obstacles.extend(self._full_mode_reserved(rect, bottom_debug, right_debug, alert_height))
      line_results = self._draw_connections(connections, obstacles)

    # Assemble only outcomes from the calls above; do not recompute selection,
    # placement or projected points to invent a more specific diagnostic cause.
    try:
      items = []
      for i, (role, target) in enumerate((('model', vision), ('radar', radar))):
        # Forty general slots plus empty lead placeholders must not overflow
        # the 41-item journal bound. Real observations always take precedence.
        if target is None and len(surrounding) == RADAR_SLOT_COUNT:
          continue
        reason = projections[i].get('reason') or 'DRAW_NOT_OBSERVED'
        triangle = triangles.get(role, Element(reason=reason))
        label = (labels[0] if labels else Element(reason=reason)) if i else Element(reason='NOT_APPLICABLE')
        numbers = readouts[i] if len(readouts) == 2 else Element(reason='NO_READOUT_SPACE' if occupied else reason)
        items.append(Item(role, target, source_for(target, self._marker_origin), triangle, label, numbers, projections[i].get('anchor'),
                          line_results.get(target.slot, Connector(reason='ADJACENT' if label.drawn else 'NO_LABEL')) if target is not None and i else Connector(reason='NOT_APPLICABLE'), dict(projections[i])))
      for target, element in surrounding:
        items.append(Item('surrounding', target, source_for(target, self._surrounding_origin),
                          Element(reason='NOT_APPLICABLE'), element, Element(reason='NOT_APPLICABLE'), element.anchor,
                          line_results.get(target.slot, Connector(reason='ADJACENT' if element.drawn else 'NO_LABEL')),
                          slot_projections.get(target.slot)))
      self._record_render(now_ns, model_time, model_event_ns, metric,
                           paired and vision_point is not None and radar_point is not None and math.dist(vision_point, radar_point) < 40.,
                           snapshot, items, all_slots=all_slots, surrounding_enabled=show_surrounding or all_slots)
    except Exception:
      self._render_diagnostics.failures += 1
      self._render_pending = None
    self._pending_audit = self._diagnostics.snapshot()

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

  @classmethod
  def _project(cls, target, now_ns, rect, renderer, size=LEAD_MARKER_SIZE, *, audit=None):
    if audit is not None:
      audit['reason'] = 'NO_TARGET' if target is None else 'EXPIRED_OR_FUTURE'
    if not target_is_current(target, now_ns):
      return None
    if audit is not None:
      audit['reason'] = 'PROJECTION_UNAVAILABLE'
    point = renderer.project_defender_lead(target.distance + RADAR_TO_CAMERA, target.lateral, audit=audit)
    if point is None:
      return None
    bounds = cls._marker_bounds(point, size)
    if audit is not None:
      audit.update(reason='OUTSIDE_VIEW', anchor=tuple(point))
    if (rect.x + 2. <= bounds.x and bounds.x + bounds.width <= rect.x + rect.width - 2.
        and rect.y + 2. <= bounds.y and bounds.y + bounds.height <= rect.y + rect.height - 2.):
      if audit is not None:
        audit['reason'] = None
      return point
    return None

  def _draw_leads(self, rect, vision_point, radar_point, paired, *, audit=None):
    if paired and vision_point is not None and radar_point is not None and math.dist(vision_point, radar_point) < 40.:
      self._draw_marker(vision_point, COMMA_COLOR, RADAR_COLOR)
      bounds = self._marker_bounds(vision_point, LEAD_MARKER_SIZE)
      if audit is not None:
        audit.update((role, Element(True, None, None, tuple(vision_point), (bounds.x, bounds.y, bounds.width, bounds.height)))
                      for role in ('model', 'radar'))
      return [bounds]

    leads = [(point, color) for point, color in ((vision_point, COMMA_COLOR), (radar_point, RADAR_COLOR)) if point is not None]
    offsets = [0.] * len(leads)
    if len(leads) == 2 and rl.check_collision_recs(*(self._marker_bounds(point, LEAD_MARKER_SIZE) for point, _ in leads)):
      leads.sort(key=lambda lead: lead[0][0])
      half_width = LEAD_MARKER_SIZE[0] / 2
      # Place the two triangle bodies next to each other without moving either tip.
      left_limit = rect.x + half_width + 2.
      right_limit = rect.x + rect.width - half_width - 2.
      left_x, right_x = leads[0][0][0], leads[1][0][0]
      center = (left_x + right_x) / 2
      left_center = max(left_limit, min(center - half_width - 2., right_limit - LEAD_MARKER_SIZE[0] - 4.))
      right_center = left_center + LEAD_MARKER_SIZE[0] + 4.
      offsets = [left_center - left_x, right_center - right_x]

    occupied = []
    for (point, color), offset in zip(leads, offsets, strict=True):
      self._draw_marker(point, color, color, top_offset=offset)
      bounds = self._marker_bounds(point, LEAD_MARKER_SIZE, offset)
      occupied.append(bounds)
      if audit is not None:
        audit['model' if color == COMMA_COLOR else 'radar'] = Element(True, None, None, tuple(point),
                                                                                    (bounds.x, bounds.y, bounds.width, bounds.height))
    return occupied

  @classmethod
  def _visible_surrounding(cls, targets, radar, occupied, now_ns, rect, renderer):
    available = (target for target in targets if target.stable and (radar is None or target.slot != radar.slot))
    visible = []
    reserved = list(occupied)
    for target in sorted(available, key=lambda t: t.distance):
      point = cls._project(target, now_ns, rect, renderer, SURROUNDING_LABEL_BOUNDS)
      if point is None:
        continue
      bounds = cls._marker_bounds(point, SURROUNDING_LABEL_BOUNDS)
      if not any(rl.check_collision_recs(bounds, other) for other in reserved):
        visible.append(target)
        reserved.append(bounds)
        if len(visible) == MAX_SURROUNDING_MARKERS:
          break
    return tuple(visible)

  @staticmethod
  def _full_mode_reserved(rect, bottom_debug, right_debug, alert_height):
    scale = .5 if rect.height < 700 else 1.
    reserved = []
    gear = gear_readout_rect(rect, 440. * scale, bottom_debug=bottom_debug, right_debug=right_debug, alert_height=alert_height)
    if gear is not None:
      # Reserve the gear, receive status and driver-icon stack as one area.
      reserved.append(rl.Rectangle(rect.x, gear.y, gear.x - rect.x + gear.width, rect.y + rect.height - gear.y))
    bottom = max(alert_height, 61. if bottom_debug else 0.)
    if bottom:
      reserved.append(rl.Rectangle(rect.x, rect.y + rect.height - bottom, rect.width, bottom))
    if right_debug:
      reserved.append(rl.Rectangle(rect.x + rect.width - 224., rect.y, 224., rect.height))
    return reserved

  def _draw_surrounding(self, now_ns, rect, renderer, occupied, readout_bounds, *, audit=None, all_slots=False, protected=(), connections=None, projections=None):
    reserved = list(occupied) + list(protected)
    if readout_bounds is not None:
      reserved.append(readout_bounds)

    for target in self._surrounding:
      projection, labels = {}, []
      point = self._project(target, now_ns, rect, renderer, SURROUNDING_LABEL_BOUNDS, audit=projection)
      if projections is not None:
        projections[target.slot] = projection
      if point is None:
        if audit is not None:
          audit.append((target, Element(reason=projection['reason'], anchor=projection.get('anchor'))))
        continue
      bounds = self._draw_slot_label(target, point, rect, reserved, SURROUNDING_COLOR, SURROUNDING_SLOT_SIZE,
                                     alternates=all_slots, audit=labels, connections=connections)
      if bounds is not None:
        reserved.append(bounds)
      if audit is not None:
        audit.append((target, labels[0]))

  @classmethod
  def _draw_slot_label(cls, target, point, rect, reserved, color, size, *, lead=False, alternates=False, audit=None, connections=None, owner=None):
    label = cls._slot_label(target)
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
    for placement_index, (left, top) in enumerate(placements):
      bounds = rl.Rectangle(left, top, width, height)
      if (left < rect.x + 4. or left + width > rect.x + rect.width - 4.
          or top < rect.y + 4. or top + height > rect.y + rect.height - 4.):
        outside = True
        continue
      if any(rl.check_collision_recs(bounds, other) for other in reserved):
        collision = True
        continue
      rl.draw_rectangle_rounded(bounds, .12, 8, rl.Color(0, 0, 0, 230))
      rl.draw_text_ex(font, label, rl.Vector2(left + 6., top + 4.), size, 0, color)
      if audit is not None:
        audit.append(Element(True, None, label, tuple(point), (bounds.x, bounds.y, bounds.width, bounds.height)))
      if connections is not None and not (lead and placement_index == 0):
        nearest = (max(bounds.x, min(x, bounds.x + bounds.width)), max(bounds.y, min(y, bounds.y + bounds.height)))
        if math.dist(point, nearest) > 2 * CONNECTOR_PADDING:
          connections.append(LabelConnection(target.slot, tuple(point), (bounds.x, bounds.y, bounds.width, bounds.height),
                                              color, owner))
      return bounds
    if audit is not None:
      reason = 'NO_LABEL_PLACEMENT' if outside and collision else 'LABEL_COLLISION' if collision else 'OUTSIDE_VIEW'
      audit.append(Element(reason=reason, text=label, anchor=tuple(point)))
    return None

  @staticmethod
  def _segment_rect_interval(start, end, bounds, padding=0.):
    """Closed segment versus expanded axis-aligned rectangle, no GPU query."""
    left, top, width, height = bounds
    enter, leave = 0., 1.
    for p, q, low, high in ((start[0], end[0], left - padding, left + width + padding),
                            (start[1], end[1], top - padding, top + height + padding)):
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
  def _draw_connections(cls, requests, obstacles):
    results = {}
    blocked = tuple((r.x, r.y, r.width, r.height) for r in obstacles)
    for request in requests:
      point, bounds = request.anchor, request.bounds
      if request.adjacent:
        results[request.slot] = Connector(reason='ADJACENT')
        continue
      x, y, width, height = bounds
      end = (max(x, min(point[0], x + width)), max(y, min(point[1], y + height)))
      distance = math.dist(point, end)
      if not math.isfinite(distance):
        results[request.slot] = Connector(reason='INVALID_GEOMETRY')
        continue
      if distance <= 2 * CONNECTOR_PADDING:
        results[request.slot] = Connector(reason='ADJACENT')
        continue
      direction = ((end[0] - point[0]) / distance, (end[1] - point[1]) / distance)
      start_distance = CONNECTOR_PADDING
      if request.owner is not None:
        interval = cls._segment_rect_interval(point, end, request.owner, CONNECTOR_PADDING)
        if interval is not None and interval[0] == 0.:
          start_distance = interval[1] * distance + CONNECTOR_PADDING
      if start_distance + CONNECTOR_PADDING >= distance:
        results[request.slot] = Connector(reason='ADJACENT')
        continue
      start = tuple(point[i] + direction[i] * start_distance for i in (0, 1))
      end = tuple(end[i] - direction[i] * CONNECTOR_PADDING for i in (0, 1))
      # The destination label is excluded: the endpoint stops just before it.
      # Owner clipping above protects the actual triangle, including a merged one.
      if any(cls._segment_rect_interval(start, end, obstacle, CONNECTOR_PADDING) is not None
             for obstacle in blocked if obstacle != bounds):
        results[request.slot] = Connector(False, 'PROTECTED_OVERLAY', start, end)
        continue
      first, last = rl.Vector2(*start), rl.Vector2(*end)
      rl.draw_line_ex(first, last, CONNECTOR_WIDTH + 2., rl.BLACK)
      rl.draw_line_ex(first, last, CONNECTOR_WIDTH, request.color)
      results[request.slot] = Connector(True, None, (first.x, first.y), (last.x, last.y))
    return results

  @staticmethod
  def _slot_label(target):
    slot = target.slot if target is not None else None
    return f'{slot:02d}' if type(slot) is int and 0 <= slot < RADAR_SLOT_COUNT else ''

  @classmethod
  def _format_target(cls, target, *, metric=True, include_slot=True):
    if target is None:
      return '—'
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
    rl.draw_triangle(left, rl.Vector2(x, y), right, rl.BLACK)

    inset = MARKER_OUTLINE / height
    inner_y = top_y + MARKER_OUTLINE
    inner_left = rl.Vector2(left.x + (x - left.x) * inset + MARKER_OUTLINE, inner_y)
    inner_right = rl.Vector2(right.x + (x - right.x) * inset - MARKER_OUTLINE, inner_y)
    inner_tip = rl.Vector2(x + 1.7 * inset * top_offset, y - 1.7 * MARKER_OUTLINE)
    if left_color == right_color:
      rl.draw_triangle(inner_left, inner_tip, inner_right, left_color)
    else:
      middle = rl.Vector2((inner_left.x + inner_right.x) / 2, inner_y)
      rl.draw_triangle(inner_left, inner_tip, middle, left_color)
      rl.draw_triangle(middle, inner_tip, inner_right, right_color)

  @staticmethod
  def _readout_bounds(rect, *, bottom_debug=False, right_debug=False, alert_height=0):
    # Use the same reserved icon/status stack as the gear, even when gear is hidden.
    scale = .5 if rect.height < 700 else 1.
    gear = gear_readout_rect(rect, 440. * scale, bottom_debug=bottom_debug,
                             right_debug=right_debug, alert_height=alert_height)
    if gear is None:
      return None
    height, gap = 112. * scale, 12. * scale
    bounds = rl.Rectangle(gear.x, gear.y - gap - height, gear.width, height)
    return bounds if bounds.y >= rect.y + 24. * scale else None

  @staticmethod
  def _comparison_bounds(rect, readout_bounds):
    if readout_bounds is None:
      return None
    scale = readout_bounds.height / 112.
    font = font_fallback(gui_app.font(FontWeight.BOLD))
    text_height = measure_text_cached(font, 'C0123456789.-', READOUT_VALUE_SIZE * scale).y
    height = max(readout_bounds.height / 2, text_height + 8 * scale)
    first_text_top = readout_bounds.y + readout_bounds.height / 4 - text_height / 2
    y = min(readout_bounds.y, first_text_top) - 4 * scale - height
    return rl.Rectangle(readout_bounds.x, y, readout_bounds.width, height) if y >= rect.y + 24. * scale else None

  @classmethod
  def _draw_readout(cls, bounds, vision, radar, *, metric=True, audit=None,
                    comparison_bounds=None, comparison_audit=None, background_audit=None):
    font = font_fallback(gui_app.font(FontWeight.BOLD))
    scale = bounds.height / 112.
    padding = 14. * scale
    available_width = bounds.width - 2 * padding
    rows = []
    for i, (target, color) in enumerate(((vision, COMMA_COLOR), (radar, RADAR_COLOR))):
      value = cls._format_target(target, metric=metric, include_slot=False)
      center_y = bounds.y + bounds.height * (.25 + i * .5)
      base_size = READOUT_VALUE_SIZE * scale
      text_width = measure_text_cached(font, value, base_size).x
      size = base_size * min(1., available_width / max(text_width, 1.))
      text_size = measure_text_cached(font, value, size)
      left = bounds.x + padding
      background = rl.Rectangle(bounds.x, bounds.y + i * bounds.height / 2,
                                 min(bounds.width, text_size.x + 2 * padding), bounds.height / 2)
      rows.append((target, value, color, size, text_size, left, center_y, background))
    # Paint both backgrounds before either text: font bounds can exceed the
    # nominal row spacing, and a later background must not erase an earlier row.
    for i, row in enumerate(rows):
      background = row[-1]
      rl.draw_rectangle_rounded(background, .24, 8, rl.Color(0, 0, 0, 174))
      if background_audit is not None:
        background_audit.append((i, (background.x, background.y, background.width, background.height)))
    for target, value, color, size, text_size, left, center_y, _ in rows:
      rl.draw_text_ex(font, value, rl.Vector2(left, center_y - text_size.y / 2), size, 0, color)
      if audit is not None:
        audit.append(Element(True, 'PLACEHOLDER' if target is None else None, value, None,
                              (left, center_y - text_size.y / 2, text_size.x, text_size.y)))
    if comparison_bounds is not None and radar is not None:
      value = candidate_text(radar.distance, metric)
      if value is None:
        if comparison_audit is not None:
          comparison_audit.update(drawn=False, reason='INVALID_DISTANCE')
        return
      text_size = measure_text_cached(font, value, READOUT_VALUE_SIZE * scale)
      if text_size.x > available_width:
        if comparison_audit is not None:
          comparison_audit.update(drawn=False, reason='INSUFFICIENT_READOUT_SPACE')
        return
      background = rl.Rectangle(comparison_bounds.x, comparison_bounds.y, text_size.x + 2 * padding, comparison_bounds.height)
      left, top = comparison_bounds.x + padding, comparison_bounds.y + (comparison_bounds.height-text_size.y)/2
      rl.draw_rectangle_rounded(background, .24, 8, rl.Color(0, 0, 0, 174))
      rl.draw_text_ex(font, value, rl.Vector2(left, top), READOUT_VALUE_SIZE * scale, 0, SURROUNDING_COLOR)
      if comparison_audit is not None:
        comparison_audit.update(drawn=True, reason=None, text=value, distance_unit='m' if metric else 'ft',
                                color_rgba=(SURROUNDING_COLOR.r, SURROUNDING_COLOR.g, SURROUNDING_COLOR.b, SURROUNDING_COLOR.a),
                                font_size=READOUT_VALUE_SIZE * scale,
                                bounds=(left, top, text_size.x, text_size.y),
                                background_bounds=(background.x, background.y, background.width, background.height))
