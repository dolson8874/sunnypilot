"""Local UI recording metadata. All filesystem operations belong to its worker."""
import json
import re
import shutil
import time
from pathlib import Path

from openpilot.common.swaglog import cloudlog

MAX_FRAME_RUNS = 4096
FOLDER_MANIFEST = 'recording-folder.json'
FOLDER_KIND = 'sunnypilot-ui-recording'
ROUTE_PATTERN = r'[0-9a-f]{8}--[0-9a-f]{10}'


def recording_folder_name(name):
  return name.startswith(('drive-', 'offroad-')) or re.fullmatch(ROUTE_PATTERN, name) is not None


def recording_file_name(name):
  return (re.fullmatch(r'ui-[\w-]+\.(mp4|json)', name) is not None or
          re.fullmatch(ROUTE_PATTERN + r'--ui-\d+\.(mp4|json)', name) is not None)


def recording_folder_complete(directory):
  # An encoder killed before opening its output may leave only an incomplete
  # JSON, with no partial video. That still must not be a completed drive.
  for child in directory.iterdir():
    if child.is_symlink() or child.name.endswith('.partial.mp4'):
      return False
    if child.name != FOLDER_MANIFEST and child.suffix == '.json':
      try:
        if child.stat().st_size > 1 << 20:
          return False
        data = json.loads(child.read_text())
        video = data.get('video_filename')
        if (data.get('state') != 'complete' or not isinstance(video, str) or
            not recording_file_name(video) or not (directory / video).is_file()):
          return False
      except (OSError, ValueError, AttributeError):
        return False
  return True


def clock_sample():
  before = time.monotonic_ns()
  boot = time.clock_gettime_ns(time.CLOCK_BOOTTIME) if hasattr(time, 'CLOCK_BOOTTIME') else None
  wall = time.time_ns()
  after = time.monotonic_ns()
  return {'monotonic_before_ns': before, 'boottime_ns': boot, 'realtime_ns': wall, 'monotonic_after_ns': after}


def write_json(path, value):
  temporary = path.with_name(path.name + '.tmp')
  try:
    with temporary.open('w', encoding='utf-8') as stream:
      json.dump(value, stream, separators=(',', ':'), allow_nan=False)
      stream.write('\n')
    temporary.replace(path)
  finally:
    temporary.unlink(missing_ok=True)


def folder_manifest(directory, *, complete):
  # Completion is a recording-file property, not proof the vehicle has stopped.
  write_json(directory / FOLDER_MANIFEST, {'schema_version': 1, 'kind': FOLDER_KIND, 'complete': complete,
                                         'updated_monotonic_ns': time.monotonic_ns()})


def recording_files(directory):
  for path in directory.iterdir():
    if path.is_symlink():
      continue
    if path.is_file() and path.name.startswith('ui-'):
      yield path  # Legacy flat recordings count toward quota, but are never deleted.
    elif path.is_dir() and recording_folder_name(path.name):
      for child in path.iterdir():
        if child.is_file() and not child.is_symlink():
          yield child


def completed_folders(directory, protected):
  candidates = []
  for folder in directory.iterdir():
    if (folder.name in protected or folder.is_symlink() or not folder.is_dir()
        or not recording_folder_name(folder.name)):
      continue
    try:
      manifest = folder / FOLDER_MANIFEST
      if manifest.is_symlink() or manifest.stat().st_size > 4096:
        continue
      state = json.loads(manifest.read_text())
      children = list(folder.iterdir())
      if (state.get('schema_version') != 1 or state.get('kind') != FOLDER_KIND or state.get('complete') is not True
          or any(child.is_symlink() or not child.is_file() or
                 (child.name != FOLDER_MANIFEST and not recording_file_name(child.name))
                 for child in children)):
        continue
      candidates.append((manifest.stat().st_mtime_ns, folder))
    except (OSError, ValueError, AttributeError):
      continue
  return [folder for _, folder in sorted(candidates)]


def check_storage(directory, profile, protected):
  """Caller holds the recorder's global flock. Never prune partial/unknown files."""
  total = sum(path.stat().st_size for path in recording_files(directory))
  free = shutil.disk_usage(directory).free
  if total < profile.max_total_bytes and free >= profile.min_free_bytes:
    return
  for folder in completed_folders(directory, protected):
    size = sum(child.stat().st_size for child in folder.iterdir())
    shutil.rmtree(folder)
    cloudlog.info('UI recording pruned completed folder: %s', folder.name)
    total -= size
    free = shutil.disk_usage(directory).free
    if total < profile.max_total_bytes and free >= profile.min_free_bytes:
      return
  raise OSError('UI recording storage limit reached; no completed older folder can be removed')


class SegmentMetadata:
  def __init__(self, path, session, segment, first_ns, start_index, fps, width, height, dropped, route, boot_id):
    self.path = path.with_name(path.name.replace('.partial.mp4', '.json'))
    if path.exists() or self.path.exists():
      raise FileExistsError('UI recording segment already exists')
    self.data = {
      'schema_version': 1, 'session': session, 'segment': segment, 'video_filename': path.name,
      'state': 'incomplete', 'fps': fps, 'width': width, 'height': height,
      'capture_clock': 'CLOCK_MONOTONIC', 'capture_semantics': 'before UI texture readback; not sensor acquisition time',
      'boot_id': boot_id, 'clock_start': clock_sample(), 'session_first_capture_ns': first_ns,
      'output_index_start': start_index, 'output_frames': 0, 'duplicated_frames': 0,
      'frame_runs_columns': ['local_output_index', 'count', 'source_capture_monotonic_ns', 'duplicated'],
      'frame_runs': [], 'frame_mapping_complete': True,
      'queue_drops_worker_start': dropped, 'queue_drops_worker_end': dropped,
      'route_observed_start': route, 'route_association': 'CurrentRoute observation only; validate against log time and boot',
    }
    self.save()

  def add_frame(self, timestamp, duplicated):
    index = self.data['output_frames']
    self.data['output_frames'] += 1
    self.data['duplicated_frames'] += int(duplicated)
    runs = self.data['frame_runs']
    if not self.data['frame_mapping_complete']:
      return
    if runs and runs[-1][2:] == [timestamp, duplicated]:
      runs[-1][1] += 1
    elif len(runs) < MAX_FRAME_RUNS:
      runs.append([index, 1, timestamp, duplicated])
    else:
      self.data['frame_mapping_complete'] = False

  def save(self):
    write_json(self.path, self.data)

  def finish(self, *, complete, video, dropped, skipped, route, error, received=None):
    self.data.update(state='complete' if complete else 'incomplete', video_filename=Path(video).name,
                     queue_drops_worker_end=dropped, skipped_inputs_worker_end=skipped,
                     received_inputs_worker_end=received,
                     route_observed_end=route, clock_end=clock_sample(), error=error[-4096:])
    self.save()
