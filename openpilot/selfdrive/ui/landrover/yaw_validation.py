"""Offline yaw comparisons; no fitting or vehicle/control parameter writes.

Run with --output REPORT.json RLOG... . The first file supplies an optional
stationary raw-gyro bias comparison only; all remaining files are held out.
The fused reference shares IMU/camera inputs and is not physical ground truth.
"""
import argparse
import bisect
import hashlib
import json
from pathlib import Path
import warnings

import numpy as np
import zstandard as zstd

from openpilot.common.transformations.orientation import rot_from_euler


def strict_zstd(path):
  """Check every compressed frame, including a missing final frame tail."""
  decoder, frames = None, 0
  with path.open('rb') as stream:
    while chunk := stream.read(65536):
      while chunk:
        if decoder is None:
          decoder = zstd.ZstdDecompressor().decompressobj()
        decoder.decompress(chunk)
        chunk = decoder.unused_data
        if decoder.eof:
          frames += 1
          decoder = None
  if decoder is not None or not frames:
    raise ValueError('Incomplete zstd input')


def collect_log(path):
  from openpilot.tools.lib.logreader import LogReader
  rows = {key: [] for key in ('car', 'motion', 'gyro', 'camera', 'model', 'calibration')}
  before = hashlib.sha256(path.read_bytes()).hexdigest()
  if path.suffix == '.zst':
    strict_zstd(path)
  def events_from_log():
    with warnings.catch_warnings(record=True) as notices:
      yield from LogReader(str(path))
    if notices:
      raise ValueError('LogReader reported input warnings: '+str(notices[0].message))
  events = 0
  for event in events_from_log():
    events += 1
    k, t = event.which(), event.logMonoTime
    if k == 'carState':
      c = event.carState
      rows['car'].append([t, event.valid, c.vEgo, c.standstill, c.steeringAngleDeg, c.yawRate,
                          str(c.gearShifter), c.leftBlinker, c.rightBlinker, c.steeringRateDeg])
    elif k == 'deviceMotion':
      m = event.deviceMotion
      a = m.angularVelocityDevice
      rows['motion'].append([t, m.timestamp, event.valid, m.inputsOK, m.sensorsOK, m.posenetOK, a.valid,
                             [a.x, a.y, a.z], [a.xStd, a.yStd, a.zStd]])
    elif k == 'gyroscope' and event.gyroscope.which() == 'gyroUncalibrated':
      s = event.gyroscope
      rows['gyro'].append([t, s.timestamp, event.valid, list(s.gyroUncalibrated.v), str(s.source)])
    elif k == 'cameraOdometry':
      c = event.cameraOdometry
      rows['camera'].append([t, event.valid, list(c.rot), list(c.rotStd), c.timestampEof])
    elif k == 'modelV2':
      m = event.modelV2
      rows['model'].append([t, event.valid, m.timestampEof, list(m.orientationRate.t), list(m.orientationRate.z)])
    elif k == 'extrinsicsCalibration':
      c = event.extrinsicsCalibration
      rows['calibration'].append([t, event.valid, str(c.calStatus), list(c.rpyCalib)])
  after = hashlib.sha256(path.read_bytes()).hexdigest()
  if before != after:
    raise ValueError('Log changed during read')
  return rows, {'path': str(path), 'sha256': before, 'events': events, 'eof': True}


def pair_series(rows):
  """One row per unique fused sensor timestamp, causal Event-time comparison."""
  times = {key: [r[0] for r in values] for key, values in rows.items()}
  def past(key, t, max_age):
    i = bisect.bisect_right(times[key], t)-1
    return rows[key][i] if i >= 0 and 0 <= t-times[key][i] <= max_age else None

  pairs, excluded, seen = [], {}, set()
  def omit(reason):
    excluded[reason] = excluded.get(reason, 0)+1
  for m in rows['motion']:
    event_ns, sensor_ns = m[:2]
    if sensor_ns in seen:
      omit('duplicate_sensor_timestamp')
      continue
    seen.add(sensor_ns)
    car = past('car', event_ns, 100_000_000)
    cal = past('calibration', event_ns, 30_000_000_000)
    if car is None or cal is None:
      omit('missing_context')
      continue
    if (not car[1] or not all(m[i] for i in (2, 3, 4, 5, 6)) or not cal[1] or cal[2] != 'calibrated'
        or len(cal[3]) != 3 or not np.isfinite(cal[3]).all() or not 0 <= event_ns-sensor_ns <= 150_000_000):
      omit('invalid_context')
      continue
    matrix = rot_from_euler(cal[3]).T
    reference = -float((matrix @ m[7])[2])
    std = float(np.linalg.norm(matrix[2]*m[8]))
    if not np.isfinite([reference, std, car[2], car[5]]).all() or not 0 < std <= .05:
      omit('invalid_values')
      continue
    gyro = past('gyro', event_ns, 100_000_000)
    camera = past('camera', event_ns, 150_000_000)
    model = past('model', event_ns, 150_000_000)
    raw, camera_yaw, model_yaw = None, None, None
    if gyro and gyro[2] and len(gyro[3]) == 3 and 0 <= sensor_ns-gyro[1] <= 100_000_000:
      a = gyro[3]
      raw = -float((matrix @ [-a[2], -a[1], -a[0]])[2])
    if camera and camera[1] and len(camera[2]) == 3 and 0 <= sensor_ns-camera[4] <= 150_000_000:
      camera_yaw = -camera[2][2]  # cameraOdometry rotation is already in calibrated frame.
    if (model and model[1] and len(model[3]) and len(model[4]) and abs(model[3][0]) <= .001
        and 0 <= sensor_ns-model[2] <= 150_000_000):
      model_yaw = -model[4][0]
    pairs.append({'event_ns': event_ns, 'sensor_ns': sensor_ns, 'car_ns': car[0], 'speed': car[2],
                  'steering_angle_deg': car[4], 'vehicle_yaw': car[5], 'reference': reference, 'std': std,
                  'raw_gyro': raw, 'camera_odometry': camera_yaw, 'model_current': model_yaw,
                  'gyro_sensor_ns': gyro[1] if gyro else None})
  return pairs, excluded


def error_stats(a, b):
  a, b = np.asarray(a), np.asarray(b)
  d = a-b
  return {'n': len(a), 'bias_rad_s': float(d.mean()), 'mae_rad_s': float(abs(d).mean()),
          'p95_abs_rad_s': float(np.percentile(abs(d), 95)), 'max_abs_rad_s': float(abs(d).max()),
          'correlation': float(np.corrcoef(a, b)[0, 1]) if min(np.std(a), np.std(b)) > 1e-7 else None}


def compare_series(datasets):
  pairs = {key: pair_series(rows) for key, rows in datasets.items()}
  training_key = next(iter(pairs))
  stationary = [r['raw_gyro']-r['reference'] for r in pairs[training_key][0]
                if r['raw_gyro'] is not None and r['speed'] < .2 and abs(r['reference']) < .002]
  bias = float(np.median(stationary)) if len(stationary) >= 30 else None
  reports = {}
  for key, (points, excluded) in pairs.items():
    groups = {}
    for label, pred in (('moving', lambda r: r['speed'] >= 5.),
                        ('low_speed', lambda r: .2 <= r['speed'] < 5.),
                        ('straight', lambda r: r['speed'] >= 5. and abs(r['reference']) <= .01),
                        ('left', lambda r: r['speed'] >= 5. and r['reference'] > .01),
                        ('right', lambda r: r['speed'] >= 5. and r['reference'] < -.01),
                        ('stationary', lambda r: r['speed'] < .2)):
      group = [r for r in points if pred(r)]
      stats = {}
      for name in ('vehicle_yaw', 'raw_gyro', 'camera_odometry', 'model_current', 'raw_gyro_fixed_training_bias'):
        values = [(r['raw_gyro']-bias if name == 'raw_gyro_fixed_training_bias' else r.get(name), r['reference'])
                  for r in group if name != 'raw_gyro_fixed_training_bias' or (bias is not None and r['raw_gyro'] is not None)]
        values = [(a, b) for a, b in values if a is not None and np.isfinite([a, b]).all()]
        if values:
          a, b = zip(*values, strict=True)
          stats[name] = error_stats(a, b)
      groups[label] = stats
    reports[key] = {'paired_unique_sensor_times': len(points), 'excluded': excluded, 'groups': groups,
                    'role': 'training_bias_only' if key == training_key else 'held_out_file',
                    'max_event_sensor_gap_ns': max((r['event_ns']-r['sensor_ns'] for r in points), default=None)}
  return {'revision': 1, 'reference': 'negative calibrated deviceMotion angular velocity Z',
          'limitations': ['IMU/camera fusion is not independent truth', 'as-of Event time, acquisition latencies not removed',
                         'raw gyro bias is offline comparison only; no runtime calibration',
                         'per-file holdout is not an independent physical reference'],
          'training_file': training_key, 'stationary_training_n': len(stationary), 'raw_bias_rad_s': bias, 'reports': reports}


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--output', type=Path, required=True)
  parser.add_argument('logs', nargs='+', type=Path)
  args = parser.parse_args()
  datasets, inputs = {}, []
  for path in args.logs:
    datasets[str(path)], info = collect_log(path)
    inputs.append(info)
  result = compare_series(datasets)
  result['inputs'] = inputs
  args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
  main()
