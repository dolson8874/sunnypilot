from copy import deepcopy

import pytest
import zstandard as zstd

from openpilot.selfdrive.ui.landrover.yaw_validation import pair_series, compare_series, strict_zstd


def series(speed=0., raw_bias=.08):
  rows = dict.fromkeys(('car', 'motion', 'gyro', 'camera', 'model', 'calibration'))
  rows = {k: [] for k in rows}
  for i in range(40):
    t = 1_000_000_000+i*50_000_000
    rows['car'].append([t, True, speed, speed == 0, 0., 0., 'drive', False, False, 0.])
    rows['motion'].append([t, t, True, True, True, True, True, [0., 0., 0.], [.001]*3])
    rows['gyro'].append([t, t, True, [raw_bias, 0., 0.], 'synthetic'])
    rows['camera'].append([t, True, [0., 0., 0.], [.001]*3, t])
    rows['model'].append([t, True, t, [0.], [0.]])
    rows['calibration'].append([t, True, 'calibrated', [0., 0., 0.]])
  return rows


def test_bias_is_trained_only_on_stationary_first_file_and_not_applied_to_host():
  train, held = series(), series(speed=15., raw_bias=.09)
  original = deepcopy(held)
  result = compare_series({'train': train, 'held': held})
  assert result['raw_bias_rad_s'] == pytest.approx(.08)
  assert result['reports']['held']['groups']['moving']['raw_gyro_fixed_training_bias']['mae_rad_s'] == pytest.approx(.01)
  assert result['reports']['held']['role'] == 'held_out_file'
  assert held == original


def test_unique_reference_times_and_invalid_inputs_remain_in_denominator_report():
  rows = series()
  rows['motion'].append(rows['motion'][-1])
  rows['motion'][3][4] = False
  paired, excluded = pair_series(rows)
  assert len(paired) == 39
  assert excluded == {'invalid_context': 1, 'duplicate_sensor_timestamp': 1}


def test_future_model_prediction_and_future_received_context_are_not_current_measurements():
  rows = series()
  for r in rows['model']: r[3] = [.5]
  paired, excluded = pair_series(rows)
  assert not excluded and all(r['model_current'] is None for r in paired)
  # Removing earlier car data cannot be repaired by looking into future samples.
  rows['car'] = rows['car'][1:]
  assert pair_series(rows)[1]['missing_context'] == 1


def test_compressed_tail_and_multiple_complete_frames(tmp_path):
  file = tmp_path/'input.zst'
  data = zstd.compress(b'first')+zstd.compress(b'second')
  file.write_bytes(data)
  strict_zstd(file)
  file.write_bytes(data[:-1])
  with pytest.raises(ValueError, match='Incomplete'):
    strict_zstd(file)
