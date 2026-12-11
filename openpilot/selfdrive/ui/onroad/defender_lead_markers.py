import math
from collections import Counter
import threading
import time

from capnp import KjException
import pyray as rl

from openpilot.cereal import messaging
from openpilot.common.realtime import drop_realtime
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.ui.onroad.defender_radar import MarkerDiagnostics, RadarMarkerScans, model_target, select_radar_target, target_is_current
from openpilot.system.ui.lib.application import FontWeight, font_fallback, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.landrover.radar_dbc import RADAR_BUS, RADAR_SLOT_COUNT
from opendbc.car.landrover.radar_interface import SCAN_TIMEOUT_NS


COMMA_COLOR = rl.Color(45, 255, 85, 255)
RADAR_COLOR = rl.Color(255, 48, 48, 255)
SURROUNDING_COLOR = rl.Color(255, 160, 25, 255)
MAX_SURROUNDING_MARKERS = 4
LEAD_MARKER_SIZE = (56., 44.)
SURROUNDING_LABEL_BOUNDS = (112., 64.)
LEAD_SLOT_SIZE = 48.
SURROUNDING_SLOT_SIZE = 42.
MARKER_OUTLINE = 5.
READOUT_VALUE_SIZE = 48.
READOUT_SLOT_SIZE = 42.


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

  def stop(self):
    self._enabled = False
    self._stop.set()
    self._markers = ()
    self._surrounding = ()
    self._last_targets = None
    self._last_model_time = 0
    self._snapshot = None
    self._pending_audit = None

  def _publish_receiver_state(self, decoder):
    snapshot = decoder.snapshot()
    self._snapshot = snapshot
    self._targets = snapshot[0]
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
    signature = (result.state if result is not None else None, result.reason if result is not None else None,
                 result.slot if result is not None else None, decision.get('selected_slot'), decision.get('selection_reason'),
                 decision.get('pairing_reason'), trace.get('transition_sequence', 0),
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
    self._display_history_gap_total += gap
    cloudlog.event('defender_radar_display_diagnostic', diagnostic_version=2,
                   decision=decision, sampled_audit=sampled, trace=trace, display_transitions=events,
                   transition_history_gap=gap, transition_history_gap_total=self._display_history_gap_total,
                   sample_matches_current_decision=sample is not None and sample['audit_ns'] == decision.get('decision_ns'),
                   sample_age_ms=(now - sample['audit_ns']) / 1e6 if sample is not None else None,
                   coalesced_changes=self._coalesced_changes,
                   last_scan_result=result._asdict() if result is not None else None, decode_counts=dict(snapshot[5]),
                   accepted_publication=snapshot[3]._asdict() if snapshot[3] is not None else None,
                   last_accepted_slot_state_counts=dict(Counter(state for state, reason in snapshot[2])))
    # This is a reporting attempt, not acknowledgement from loggerd.
    self._reported_display_sequence = trace.get('transition_sequence', self._reported_display_sequence)
    self._diagnostic_at, self._diagnostic_signature, self._coalesced_changes = now, signature, 0

  def _run(self):
    try:
      drop_realtime()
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
    self._thread = threading.Thread(target=self._run, name='defender_radar_markers', daemon=True)
    self._thread.start()

  def draw(self, rect, renderer, sm, show_surrounding=False, *, metric=True):
    self._start()
    now_ns = time.monotonic_ns()
    model = sm['modelV2']
    model_time = model.timestampEof or sm.logMonoTime['modelV2']
    if not sm.valid['modelV2'] or not self._is_fresh(model_time, now_ns):
      self._markers = ()
      self._surrounding = ()
      self._last_targets = None
      self._diagnostics.record_model_stale(now_ns, model_time)
      self._pending_audit = self._diagnostics.snapshot()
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
      self._last_targets = targets
      self._last_model_time = model_time

    vision, radar, paired = self._markers
    vision_point = self._project(vision, now_ns, rect, renderer)
    radar_point = self._project(radar, now_ns, rect, renderer)
    state = 'NO_RADAR_CANDIDATE' if radar is None else 'RADAR_NOT_PROJECTED' if radar_point is None else 'RADAR_VISIBLE'
    self._diagnostics.record_display(state, radar.slot if radar is not None else None, now_ns)
    self._pending_audit = self._diagnostics.snapshot()
    occupied = self._draw_leads(rect, vision_point, radar_point, paired)
    readout_bounds = self._readout_bounds(rect) if occupied else None
    if occupied and radar_point is not None:
      anchor = vision_point if paired and vision_point is not None and math.dist(vision_point, radar_point) < 40. else radar_point
      reserved = occupied + ([readout_bounds] if readout_bounds is not None else [])
      label_bounds = self._draw_slot_label(radar, anchor, rect, reserved, RADAR_COLOR, LEAD_SLOT_SIZE, lead=True)
      if label_bounds is not None:
        occupied.append(label_bounds)

    if show_surrounding:
      if refresh:
        self._surrounding = self._visible_surrounding(targets, radar, occupied, now_ns, rect, renderer)
      self._draw_surrounding(now_ns, rect, renderer, occupied, readout_bounds)
    else:
      self._surrounding = ()

    if readout_bounds is not None:
      self._draw_readout(readout_bounds, vision if vision_point is not None else None,
                         radar if radar_point is not None else None, metric=metric)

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
  def _project(cls, target, now_ns, rect, renderer, size=LEAD_MARKER_SIZE):
    if not target_is_current(target, now_ns):
      return None
    point = renderer.project_defender_lead(target.distance + RADAR_TO_CAMERA, target.lateral)
    if point is None:
      return None
    bounds = cls._marker_bounds(point, size)
    if (rect.x + 2. <= bounds.x and bounds.x + bounds.width <= rect.x + rect.width - 2.
        and rect.y + 2. <= bounds.y and bounds.y + bounds.height <= rect.y + rect.height - 2.):
      return point
    return None

  def _draw_leads(self, rect, vision_point, radar_point, paired):
    if paired and vision_point is not None and radar_point is not None and math.dist(vision_point, radar_point) < 40.:
      self._draw_marker(vision_point, COMMA_COLOR, RADAR_COLOR)
      return [self._marker_bounds(vision_point, LEAD_MARKER_SIZE)]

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
      occupied.append(self._marker_bounds(point, LEAD_MARKER_SIZE, offset))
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

  def _draw_surrounding(self, now_ns, rect, renderer, occupied, readout_bounds):
    reserved = list(occupied)
    if readout_bounds is not None:
      reserved.append(readout_bounds)

    for target in self._surrounding:
      point = self._project(target, now_ns, rect, renderer, SURROUNDING_LABEL_BOUNDS)
      if point is None:
        continue
      bounds = self._draw_slot_label(target, point, rect, reserved, SURROUNDING_COLOR, SURROUNDING_SLOT_SIZE)
      if bounds is not None:
        reserved.append(bounds)

  @classmethod
  def _draw_slot_label(cls, target, point, rect, reserved, color, size, *, lead=False):
    label = cls._slot_label(target)
    if not label:
      return None
    font = font_fallback(gui_app.font(FontWeight.BOLD))
    text_size = measure_text_cached(font, label, size)
    width, height = text_size.x + 12., text_size.y + 8.
    x, y = point
    if lead:
      placements = ((x - width / 2, y - LEAD_MARKER_SIZE[1] - 6. - height),
                    (x + LEAD_MARKER_SIZE[0] / 2 + 6., y - height),
                    (x - LEAD_MARKER_SIZE[0] / 2 - 6. - width, y - height))
    else:
      placements = ((x - width / 2, y - height),)
    for left, top in placements:
      bounds = rl.Rectangle(left, top, width, height)
      if (left < rect.x + 4. or left + width > rect.x + rect.width - 4.
          or top < rect.y + 4. or top + height > rect.y + rect.height - 4.
          or any(rl.check_collision_recs(bounds, other) for other in reserved)):
        continue
      rl.draw_rectangle_rounded(bounds, .12, 8, rl.Color(0, 0, 0, 230))
      rl.draw_text_ex(font, label, rl.Vector2(left + 6., top + 4.), size, 0, color)
      return bounds
    return None

  @staticmethod
  def _slot_label(target):
    slot = target.slot if target is not None else None
    return f'S{slot:02d}' if type(slot) is int and 0 <= slot < RADAR_SLOT_COUNT else ''

  @classmethod
  def _format_target(cls, target, *, metric=True, include_slot=True):
    if target is None:
      return '—'
    if metric:
      value = f'{target.distance:.0f} m  {target.speed:+.1f} m/s'
    else:
      value = f'{target.distance / .3048:.0f} ft  {target.speed * CV.MS_TO_MPH:+.1f} mph'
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
  def _readout_bounds(rect):
    width, height = 464., 112.
    # Keep the readout below the speed signs and left of the current speed.
    x = max(rect.width * .24, 500.)
    y = max(rect.height * .30, 275.)
    limit = rect.width * .47
    if limit - x < 400.:
      x, y = 60., max(rect.height * .40, 435.)
    width = min(width, limit - x)
    if width < 376. or y + height > rect.height * .62:
      return None
    return rl.Rectangle(rect.x + x, rect.y + y, width, height)

  @classmethod
  def _draw_readout(cls, bounds, vision, radar, *, metric=True):
    font = font_fallback(gui_app.font(FontWeight.BOLD))
    rl.draw_rectangle_rounded(bounds, .24, 8, rl.Color(0, 0, 0, 174))
    padding = 14.
    value_width = bounds.width - 2 * padding
    for i, (target, color) in enumerate(((vision, COMMA_COLOR), (radar, RADAR_COLOR))):
      value = cls._format_target(target, metric=metric, include_slot=False)
      label = cls._slot_label(target) if i == 1 else ''
      label_size = measure_text_cached(font, label, READOUT_SLOT_SIZE) if label else rl.Vector2(0., 0.)
      # Keep the slot smaller so the existing large numeric values retain space.
      available_width = value_width - (label_size.x + 12. if label else 0.)
      center_y = bounds.y + bounds.height * (.25 + i * .5)
      text_width = measure_text_cached(font, value, READOUT_VALUE_SIZE).x
      size = READOUT_VALUE_SIZE * min(1., available_width / max(text_width, 1.))
      text_size = measure_text_cached(font, value, size)
      left = bounds.x + bounds.width - padding - text_size.x
      if label:
        rl.draw_text_ex(font, label, rl.Vector2(bounds.x + padding, center_y - label_size.y / 2), READOUT_SLOT_SIZE, 0, color)
      rl.draw_text_ex(font, value, rl.Vector2(left, center_y - text_size.y / 2), size, 0, color)
