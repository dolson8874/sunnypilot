"""Bounded marker draw journal, independent of screenshots and video encoding.

The UI publishes immutable references. Sampling, JSON encoding, IO, source
fingerprints and retention run in the writer backend, never the drawing thread.
The live UI uses a private process; the thread adapter remains for local tools.
"""
from collections import Counter
from dataclasses import dataclass
import fcntl
import gzip
import hashlib
import json
from pathlib import Path
import queue
import re
import shutil
import subprocess
import threading
import time
import uuid

from openpilot.common.realtime import drop_realtime
from openpilot.selfdrive.ui.landrover.marker_costs import MarkerCosts, costed
from openpilot.selfdrive.ui.landrover.marker_audit import compact_audit_values
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.landrover.marker_json import JSON_VALUE_REVISION, JsonValueError, json_ready
from openpilot.selfdrive.ui.landrover.marker_journal_transport import BRIDGE_REVISION, sample_signature, sample_due
from openpilot.selfdrive.ui.landrover.marker_diagnostics import READOUT_LAYOUT_REVISION, PROJECTION_READOUT_REVISION, render_payload
from openpilot.selfdrive.ui.landrover.camera_metadata import CAMERA_METADATA_REVISION
from openpilot.selfdrive.ui.landrover.marker_projection import GROUND_PROJECTION_REVISION
from openpilot.selfdrive.ui.landrover.distance_comparison import comparison_record, experiment_metadata, candidate_distance, distance_basis, OFFSET_M
from openpilot.selfdrive.ui.landrover.radar_motion import MOTION_SELECTION_REVISION
from openpilot.selfdrive.ui.landrover.marker_diagnostics import LEAD_SOURCE_REVISION


DIRECTORY = Path('/data/media/0/ui_marker_logs')
ROUTE = re.compile(r'[0-9a-f]{8}--[0-9a-f]{10}')
OWNER = 'landrover-marker-journal-v1'


@dataclass(frozen=True)
class JournalProfile:
  sample_ns: int = 200_000_000
  transition_ns: int = 100_000_000
  queue_size: int = 8
  max_record_bytes: int = 131072
  segment_ns: int = 60_000_000_000
  segment_bytes: int = 8 << 20
  max_total_bytes: int = 1 << 30
  min_free_bytes: int = 1 << 30

  def __post_init__(self):
    if not (1 <= self.queue_size <= 32 and 0 < self.max_record_bytes <= 131072
            and 0 < self.transition_ns <= self.sample_ns and self.segment_ns > 0
            and self.segment_bytes > 0 and self.max_total_bytes > 0 and self.min_free_bytes >= 0):
      raise ValueError('Invalid bounded marker journal profile')


def fingerprint(path):
  try:
    if path.stat().st_size > 4 << 20:
      return None
    with path.open('rb') as stream:
      return hashlib.file_digest(stream, 'sha256').hexdigest()
  except OSError:
    return None


def source_metadata():
  from opendbc import DBC_PATH
  from opendbc.car.landrover.values import CAR, DBC
  from opendbc.car import Bus
  from opendbc.car.landrover.radar_dbc import RADAR_BUS
  from openpilot.common.basedir import BASEDIR
  from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA

  root = Path(BASEDIR)
  name = DBC[CAR.LANDROVER_DEFENDER_2023][Bus.radar]
  dbc = Path(DBC_PATH) / f'{name}.dbc'
  files = ('openpilot/selfdrive/ui/landrover/lead_distance.py',
           'opendbc_repo/opendbc/car/landrover/radar_dbc.py',
           'openpilot/selfdrive/ui/onroad/defender_lead_markers.py',
           'openpilot/selfdrive/ui/onroad/augmented_road_view.py',
           'openpilot/selfdrive/ui/onroad/defender_radar.py',
           'openpilot/selfdrive/ui/landrover/marker_diagnostics.py',
           'openpilot/selfdrive/ui/landrover/marker_receiver.py',
           'openpilot/selfdrive/ui/landrover/marker_scan_diagnostics.py',
           'openpilot/selfdrive/ui/landrover/marker_pending.py',
           'openpilot/selfdrive/ui/landrover/marker_stability.py',
           'openpilot/selfdrive/ui/landrover/marker_observation.py',
           'openpilot/selfdrive/ui/landrover/marker_paint.py',
           'openpilot/selfdrive/ui/landrover/marker_process.py',
           'openpilot/selfdrive/ui/landrover/marker_cache.py',
           'openpilot/selfdrive/ui/landrover/marker_journal.py',
           'openpilot/selfdrive/ui/landrover/marker_json.py',
           'openpilot/selfdrive/ui/landrover/marker_journal_process.py',
           'openpilot/selfdrive/ui/landrover/marker_journal_worker.py',
           'openpilot/selfdrive/ui/landrover/marker_journal_transport.py',
           'openpilot/selfdrive/ui/landrover/marker_costs.py',
           'openpilot/selfdrive/ui/landrover/render_costs.py',
           'openpilot/selfdrive/ui/sunnypilot/onroad/hud_renderer.py',
           'openpilot/selfdrive/ui/landrover/marker_runtime.py',
           'openpilot/selfdrive/ui/landrover/camera_metadata.py',
           'openpilot/selfdrive/ui/onroad/cameraview.py',
           'openpilot/selfdrive/ui/onroad/model_renderer.py',
           'openpilot/selfdrive/ui/landrover/marker_projection.py',
           'openpilot/selfdrive/ui/landrover/marker_audit.py',
           'openpilot/selfdrive/ui/landrover/marker_edge_layout.py',
           'openpilot/selfdrive/ui/landrover/distance_comparison.py',
           'openpilot/selfdrive/ui/landrover/radar_motion.py',
           'openpilot/selfdrive/ui/landrover/candidate_ranking.py',
           'openpilot/selfdrive/ui/landrover/stationary_geometry.py',
           'openpilot/selfdrive/ui/landrover/settings.py',
           'openpilot/selfdrive/ui/ui_state.py',
           'openpilot/common/params_keys.h')
  def head(directory):
    try:
      result = subprocess.run(['git', '-C', str(directory), 'rev-parse', 'HEAD'], capture_output=True, text=True, timeout=2)
      value = result.stdout.strip()
      return value if result.returncode == 0 and re.fullmatch(r'[0-9a-f]{40}', value) else None
    except (OSError, subprocess.TimeoutExpired):
      return None
  try:
    boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()[:64]
  except OSError:
    boot_id = None
  return {'app_commit': head(root), 'opendbc_commit': head(dbc.parent), 'dbc_name': name, 'radar_bus': RADAR_BUS, 'boot_id': boot_id,
          'receiver_process_revision': 13,
          'existing_model_distance_offset_m': -RADAR_TO_CAMERA,
          'green_display_source': 'radarState.leadOne', 'green_numeric_distance_transform': 'none',
          'dbc_sha256': fingerprint(dbc), 'runtime_file_sha256': {name: fingerprint(root / name) for name in files},
          'commit_semantics': 'checkout HEAD; runtime file hashes identify local changes; not a clean-tree assertion'}


def bounded_record(pending, *, after_sequence=0, after_draw=0):
  """Serialize already computed outcomes; never rerun selection or decode CAN."""
  instance, snapshot, context, selection, lifecycles = pending
  selection = compact_audit_values(selection)
  basis = context.get('radar_distance_basis')
  context = {k: v for k, v in context.items() if k != 'radar_distance_basis'}
  if basis:
    context.update(radar_distance_basis_location='radar_distance_basis',radar_distance_correction_active=True)
  # Reserve 4 KiB for ranked-candidate evidence. Latest draw provenance has
  # priority; omitted transition rows remain explicitly counted.
  ranked = (context.get('receiver_observation') or {}).get('accepted_candidate') or {}
  render_budget = 61440 if ranked.get('selection_revision') == 2 else 65536
  rendered = render_payload(snapshot, instance, after_sequence, after_draw, byte_limit=render_budget)
  if rendered['latest_omitted'] and render_budget < 65536:
    # A large latest frame takes priority over the extra history reserve.
    rendered = render_payload(snapshot, instance, after_sequence, after_draw, byte_limit=65536)
  latest = rendered.get('latest')
  leads = {item['role']: item['target'] for item in latest.get('items', []) if item.get('target') and item['role'] in ('model', 'radar')} if latest else {}
  observation = context.get('lead_one') or {}
  if context.get('lead_source_revision') == LEAD_SOURCE_REVISION and observation.get('distance_m') is not None:
    leads['model'] = {'distance': observation['distance_m'], 'time_ns': observation['event_ns']}
  lead_source = ('radarState.leadOne' if context.get('lead_source_revision') == LEAD_SOURCE_REVISION else 'modelV2.leadsV3[0]')
  rendered['lead_source_revision'] = context.get('lead_source_revision', 1)
  residual = None
  if len(leads) == 2:
    model, radar = leads['model'], leads['radar']
    residual = {'model_distance_m': model['distance'], 'radar_distance_m': radar['distance'],
                'model_minus_radar_m': model['distance'] - radar['distance'],
                'model_ns': model['time_ns'], 'radar_receipt_ns': radar['time_ns'],
                'time_difference_ms': (model['time_ns'] - radar['time_ns']) / 1e6,
                'same_physical_vehicle': None, 'additional_distance_correction_m': 0,
                'green_source': lead_source, 'model_fields_semantics': 'refer to green_source; field names retained for compatibility'}
    if basis:
      corrected = candidate_distance(radar['distance'])
      residual.update(radar_corrected_distance_m=corrected,
                      model_minus_corrected_radar_m=model['distance']-corrected if corrected is not None else None,
                      displayed_radar_distance_offset_m=-OFFSET_M,
                      legacy_distance_fields='raw observations; corrected display fields are separate')
  # Selection audit is independently sampled; explicitly retain its timestamp.
  audit = selection.get('sample') if selection else None
  record = {'kind': 'sample', 'clock': 'CLOCK_MONOTONIC', 'render': rendered, 'context': context,
            'selection': selection, 'selection_audit_matches_decision': bool(audit and selection.get('decision') and
              audit.get('authoritative_selection', True) and audit['audit_ns'] == selection['decision'].get('decision_ns')),
            'source_lifecycles': lifecycles, 'lead_distance_comparison': residual,
            'radar_distance_basis': basis,
            'semantics': 'computed_candidates_and_draw_calls_not_final_screen_present',
            'motion_selection_revision': MOTION_SELECTION_REVISION,
            'readout_layout_revision': READOUT_LAYOUT_REVISION, 'lead_source_revision': context.get('lead_source_revision', 1),
            'role_semantics': f'model={lead_source} display (legacy role name); radar=vehicle-motion corridor candidate, not verified OEM ACC target; radar_alternative=second provisional candidate with separate key, primary readout unchanged; slot is not a vehicle ID'}
  record['draw_ns'] = latest['draw_ns'] if latest else None
  record['selection_audit_age_ms'] = ((record['draw_ns'] - audit['audit_ns']) / 1e6
                                     if audit and record['draw_ns'] is not None else None)
  decision = selection.get('decision') if selection else None
  record['selection_decision_age_ms'] = ((record['draw_ns'] - decision['decision_ns']) / 1e6
                                        if decision and decision.get('decision_ns') is not None and record['draw_ns'] is not None else None)
  record['selection_decision_matches_draw'] = bool(latest and latest['gate'] is None and decision and
    latest['decision_ns'] == decision.get('decision_ns') and latest['model_ns'] == decision.get('model_ns'))
  record['distance_candidate_comparison'] = comparison_record(rendered, selection, lifecycles, context)
  return record


class MarkerJournal:
  def __init__(self, *, directory=DIRECTORY, route_getter=None, profile=JournalProfile(), metadata_getter=source_metadata):
    self.directory, self.profile = Path(directory), profile
    self._route_getter, self._metadata_getter = route_getter, metadata_getter
    self._queue = queue.Queue(maxsize=profile.queue_size)
    self._stop = threading.Event()
    self._thread = None
    self.counts = Counter()
    self._phase_costs = MarkerCosts(('assemble', 'normalize', 'encode', 'gzip_and_io', 'close_and_manifest'))
    self.last_error = None
    self.last_record_error = None
    self._record_error_report_ns = None
    self.session = uuid.uuid4().hex
    self._record_instance = None
    self._last_signature = None
    self._last_sample_ns = 0
    self._sequence = self._draw = 0
    self._route = None
    self._file = self._partial = self._folder = None
    self._bytes = self._opened_ns = self._written = 0
    self._last_maintenance_ns = 0
    self._route_at_ns = 0
    self._observed_route = None

  def start(self):
    if self._thread is None:
      self._thread = threading.Thread(target=self._run, name='marker_json_writer', daemon=True)
      self._thread.start()

  def submit(self, pending):
    # Called by the existing CAN worker, not the UI. Queue only immutable
    # references; serialization remains on the writer thread.
    if pending is None or self._stop.is_set() or self.last_error:
      if self.last_error:
        self.counts['disabled_samples'] += 1
      return False
    try:
      self._queue.put_nowait(pending)
      return True
    except queue.Full:
      self.counts['queue_drops'] += 1
      return False

  def close(self):
    self._stop.set()
    if self._thread is not None:
      self._thread.join(timeout=2)
      if self._thread.is_alive():
        self.counts['shutdown_pending'] = self._queue.qsize()

  def _route_now(self, now_ns):
    if now_ns - self._route_at_ns >= 500_000_000 or not self._route_at_ns:
      self._route_at_ns = now_ns
      route = self._route_getter()
      self._observed_route = route if isinstance(route, str) and ROUTE.fullmatch(route) else None
    return self._observed_route

  def _manifest(self, complete):
    if self._folder is None:
      return
    value = {'kind': OWNER, 'route': self._route, 'session': self.session, 'complete': complete,
             'counts': dict(self.counts), 'error': self.last_error, 'last_record_error': self.last_record_error, 'updated_monotonic_ns': time.monotonic_ns(),
             'worker_costs': self._phase_costs.snapshot(), 'process_cpu_ns': time.process_time_ns(),
             'execution': getattr(self, 'execution', {'mode': 'thread_adapter'})}
    path = self._folder / 'journal-status.json'
    temporary = path.with_suffix('.tmp')
    if path.is_symlink() or temporary.is_symlink():
      raise OSError('Marker journal status path is a symlink')
    with temporary.open('w') as stream:
      json.dump(value, stream, allow_nan=False)
    temporary.replace(path)

  @costed('close_and_manifest')
  def _finish_file(self, complete):
    if self._file is not None:
      stream = self._file
      try:
        stream.write(json.dumps({'kind': 'end', 'complete': complete, 'counts': dict(self.counts),
                                'error': self.last_error}, separators=(',', ':')) + '\n')
        stream.close()
        self.counts['closed_file_bytes'] += self._partial.stat().st_size
        if complete:
          self._partial.rename(self._partial.with_name(self._partial.name.replace('.partial.jsonl.gz', '.jsonl.gz')))
      finally:
        try:
          stream.close()
        except OSError:
          pass
        self._file = None
    self._manifest(complete and not any(self._folder.glob('*.partial.jsonl.gz')) if self._folder else False)

  def _retention(self):
    total = sum(path.stat().st_size for folder in self.directory.iterdir() if folder.is_dir() and not folder.is_symlink()
                and ROUTE.fullmatch(folder.name) for path in folder.iterdir() if path.is_file() and not path.is_symlink())
    if total < self.profile.max_total_bytes and shutil.disk_usage(self.directory).free >= self.profile.min_free_bytes:
      return
    candidates = []
    for folder in self.directory.iterdir():
      if folder == self._folder or folder.is_symlink() or not folder.is_dir() or not ROUTE.fullmatch(folder.name):
        continue
      status = folder / 'journal-status.json'
      if status.is_symlink() or not status.is_file() or status.stat().st_size > 16384:
        continue
      try:
        data = json.loads(status.read_text())
      except (OSError, ValueError):
        continue
      files = list(folder.iterdir())
      allowed = all(not p.is_symlink() and p.is_file() and (p.name == 'journal-status.json' or
                    re.fullmatch(r'markers-[0-9a-f]{32}-\d+\.jsonl\.gz', p.name)) for p in files)
      if data.get('kind') == OWNER and data.get('complete') is True and allowed:
        candidates.append((status.stat().st_mtime_ns, folder))
    for _, folder in sorted(candidates):
      size = sum(p.stat().st_size for p in folder.iterdir())
      shutil.rmtree(folder)
      self.counts['pruned_folders'] += 1
      total -= size
      if total < self.profile.max_total_bytes and shutil.disk_usage(self.directory).free >= self.profile.min_free_bytes:
        return
    raise OSError('Marker journal quota/free-space limit; no older completed journal folder available')

  def _open_file(self, route, stamp):
    if route != self._route:
      self._finish_file(True)
      self._route = route
      self._folder = self.directory / route
      if self._folder.is_symlink():
        raise OSError('Marker journal route directory is a symlink')
      if self._folder.exists():
        status = self._folder / 'journal-status.json'
        if status.is_symlink() or not status.is_file() or json.loads(status.read_text()).get('kind') != OWNER:
          raise OSError('Refusing an unowned marker journal folder')
      self._folder.mkdir(exist_ok=True)
    number = self.counts['segments']
    self._partial = self._folder / f'markers-{self.session}-{number:04d}.partial.jsonl.gz'
    self._file = gzip.open(self._partial, 'xt', encoding='utf-8', compresslevel=1)
    self._file.write(json.dumps({'kind': 'header', 'schema_version': 1, 'route': route, 'session': self.session,
                                'camera_metadata_revision': CAMERA_METADATA_REVISION,
                                'ground_projection_revision': GROUND_PROJECTION_REVISION,
                                'ground_checks_revision': 1,
                                'stationary_seed_comparison': {
                                  'revision': 1, 'candidate_limit': 2,
                                  'columns': ('kind', 'event_ns', 'age_ns', 'speed_mps', 'curvature', 'curvature_error', 'state'),
                                  'semantics': 'observed seed comparison; no path substitution or uncertainty reduction'},
                                'motion_selection_revision': MOTION_SELECTION_REVISION,
                                'json_value_revision': JSON_VALUE_REVISION, 'journal_bridge_revision': BRIDGE_REVISION,
                                'receiver_process_revision': 13,
                                'radar_distance_basis': distance_basis(),
                                'readout_layout_revision': READOUT_LAYOUT_REVISION, 'lead_source_revision': LEAD_SOURCE_REVISION,
                                'projection_readout_revision': PROJECTION_READOUT_REVISION,
                                'distance_candidate_experiment': experiment_metadata(),
                                'source': self._source, 'sample_hz': 5, 'transition_hz_cap': 10,
                                'performance_semantics': {
                                  'phase_columns': ('name', 'calls', 'thread_cpu_ns', 'wall_ns'),
                                  'phases_overlap': True, 'gzip_and_io': 'compression plus write and flush, not disk-only',
                                  'ui_process_cpu_ns': 'whole UI process, all threads; not marker-exclusive',
                                  'context_capture_hz_cap': 10, 'execution': getattr(self, 'execution', {'mode': 'thread_adapter'})},
                                'unknown_value': None, 'route_association': 'CurrentRoute observation; cross-check rlog times',
                                'generation_semantics': 'host observations, not physical vehicle identity',
                                'generation_scope': 'render.instance + source_stream_epoch + slot + host_generation; unknown epoch stays null',
                                'source_time_semantics': 'CAN receipts are Event.logMonoTime, not physical sensor acquisition time',
                                'written_bytes_semantics': 'uncompressed JSON bytes; closed_file_bytes is compressed file size',
                                'coverage': 'sampled draw calls; not every frame or proof of screen presentation',
                                'completion': 'file closed normally; inspect omission/drop counters separately'}, separators=(',', ':')) + '\n')
    self.counts['segments'] += 1
    self._bytes = 0
    self._opened_ns = stamp
    self._manifest(False)

  def _accept(self, pending):
    latest = pending[1][0]
    if latest is None:
      return
    draw, stamp = latest[:2]
    signature = sample_signature(pending)
    transition = signature != self._last_signature
    if not sample_due(pending, self.profile, self._last_sample_ns, self._last_signature, signature):
      self.counts['coalesced_draws'] += 1
      return
    route = self._route_now(stamp)
    if route is None:
      self.counts['unknown_route_samples'] += 1
      return
    if self._file is None or route != self._route or stamp - self._opened_ns >= self.profile.segment_ns or self._bytes >= self.profile.segment_bytes:
      self._finish_file(True)
      self._open_file(route, stamp)
    if stamp - self._last_maintenance_ns >= 1_000_000_000:
      self._retention()
      self._last_maintenance_ns = stamp
    phase, record = 'assemble', None
    try:
      record = self._phase_costs.call('assemble', bounded_record, pending, after_sequence=self._sequence, after_draw=self._draw)
      record.update(route=route, record_sequence=self._written + 1, trigger='transition' if transition else 'sample', counts=dict(self.counts))
      phase = 'normalize'
      record = self._phase_costs.call('normalize', json_ready, record)
      record['json_value_revision'] = JSON_VALUE_REVISION
      phase = 'encode'
      raw = self._phase_costs.call('encode', json.dumps, record, separators=(',', ':'), allow_nan=False) + '\n'
    except (ValueError, TypeError, OverflowError, RecursionError) as exc:
      self.counts['serialization_errors'] += 1
      self.counts[phase+'_errors'] += 1
      detail = {'draw_ns': stamp, 'draw_sequence': draw, 'phase': phase, 'type': type(exc).__name__,
                'field': exc.path if isinstance(exc, JsonValueError) else None,
                'reason': exc.reason if isinstance(exc, JsonValueError) else str(exc)[:192]}
      self.last_record_error = detail
      if self._record_error_report_ns is None or stamp-self._record_error_report_ns >= 5_000_000_000:
        self._record_error_report_ns = stamp
        cloudlog.event('defender_marker_record_omitted', error=True, detail=detail, counters=dict(self.counts))
      record = {'kind': 'omission', 'route': route, 'record_sequence': self._written + 1, 'draw_ns': stamp,
                'draw_sequence': draw, 'reason': 'UNSERIALIZABLE_RECORD', 'counts': dict(self.counts),
                'record_error': detail, 'render': {'transition_gap': 0}, 'json_value_revision': JSON_VALUE_REVISION}
      raw = json.dumps(record, separators=(',', ':')) + '\n'
    if len(raw.encode()) > self.profile.max_record_bytes:
      # Performance telemetry is optional. Preserve the latest draw/source
      # evidence first, without mutating the immutable UI handoff.
      names = ('marker_cpu_phases', 'ui_process_cpu_ns', 'journal_bridge', 'context_capture', 'ui_render_costs')
      removed = tuple(name for name in names if name in record.get('context', {}))
      if removed:
        record = {**record, 'context': {k: v for k, v in record['context'].items() if k not in removed},
                  'performance_omitted_fields': removed}
        self.counts['performance_omissions'] += 1
        raw = self._phase_costs.call('encode', json.dumps, record, separators=(',', ':'), allow_nan=False)+'\n'
    if len(raw.encode()) > self.profile.max_record_bytes:
      self.counts['oversize_records'] += 1
      record = {'kind': 'omission', 'route': route, 'record_sequence': self._written + 1, 'draw_ns': stamp,
                'draw_sequence': draw, 'reason': 'RECORD_BYTE_LIMIT', 'counts': dict(self.counts),
                'render': {'transition_gap': 0}}
      raw = json.dumps(record, separators=(',', ':')) + '\n'
    self._phase_costs.call('gzip_and_io', self._write_record, raw)
    self._bytes += len(raw.encode())
    self.counts['written_bytes'] += len(raw.encode())
    self.counts['records'] += 1
    self._written += 1
    self.counts['render_transition_gaps'] += record['render']['transition_gap']
    self._sequence, self._draw = pending[1][1], draw
    self._last_signature, self._last_sample_ns = signature, stamp
    self._record_instance = pending[0]

  def _write_record(self, raw):
    self._file.write(raw)
    self._file.flush()

  def _queued_items(self):
    while not self._stop.is_set() or not self._queue.empty():
      try:
        yield self._queue.get(timeout=.1)
      except queue.Empty:
        continue

  def _run(self):
    self.run_items(self._queued_items())

  def run_items(self, items):
    # The same ownership, error and retention path serves either the legacy
    # thread or a private JSON-only process. Transport does not alter records.
    lock = None
    try:
      drop_realtime()
      self.directory.mkdir(parents=True, exist_ok=True)
      if self.directory.is_symlink():
        raise OSError('Marker journal root is a symlink')
      lock_path = self.directory / '.journal.lock'
      if lock_path.is_symlink():
        raise OSError('Marker journal lock is a symlink')
      lock = lock_path.open('a')
      fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
      if self._route_getter is None:
        from openpilot.common.params import Params
        params = Params()
        self._route_getter = lambda: params.get('CurrentRoute')
      self._source = self._metadata_getter()
      for pending in items:
        cpu_start, wall_start = time.thread_time_ns(), time.monotonic_ns()
        self._accept(pending)
        cpu = time.thread_time_ns() - cpu_start
        self.counts['writer_cpu_ns'] += cpu
        self.counts['max_accept_cpu_ns'] = max(cpu, self.counts['max_accept_cpu_ns'])
        self.counts['max_accept_wall_ns'] = max(time.monotonic_ns() - wall_start, self.counts['max_accept_wall_ns'])
      self._finish_file(True)
      cloudlog.event('defender_marker_journal_finished', route=self._route, counters=dict(self.counts),
                     written_records=self._written, session=self.session)
    except Exception as exc:
      self.counts['write_errors' if isinstance(exc, OSError) else 'worker_errors'] += 1
      self.counts['abandoned_queued_samples'] += self._queue.qsize()
      self.last_error = f'{type(exc).__name__}: {exc}'[:512]
      cloudlog.exception('Marker JSON journal disabled; drawing continues')
      cloudlog.event('defender_marker_journal_stopped', error=True, reason=self.last_error,
                     counters=dict(self.counts), written_records=self._written)
      try:
        self._finish_file(False)
      except Exception:
        pass
    finally:
      if self._file is not None:
        try:
          self._file.close()
        except OSError:
          pass
      if lock is not None:
        lock.close()
