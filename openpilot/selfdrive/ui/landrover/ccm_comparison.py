"""One already-qualified primary's optional experiment, never target selection."""
import math

from opendbc.car.landrover.radar_ccm_comparison import horizontal_trial, PROFILE
from openpilot.selfdrive.ui.onroad.defender_radar import target_is_current

REVISION = 1


def display_mode(value):
  try:
    n = int(value)
    return n if n in (0, 1, 2) and str(value) == str(n) else 0
  except (TypeError, ValueError, OverflowError):
    return 0


def primary_comparison(target, snapshot, now_ns, mode=0):
  mode = display_mode(mode)
  result = {'revision': REVISION, 'profile': PROFILE, 'reason': 'NO_QUALIFIED_PRIMARY',
            'display_mode': ('off', 'H+', 'H-')[mode], 'h_plus': None, 'h_minus': None,
            'vertical_transform': None, 'vertical_transform_reason': 'NO_TARGET_HEIGHT',
            'rotated_velocity_mps': None, 'rotated_velocity_reason': 'NO_VELOCITY_VECTOR',
            'physical_correction_confirmed': False, 'same_physical_vehicle': None,
            'geometry_assumption': 'provisional radar x-forward/y-left; physical origin UNKNOWN',
            'camera_translation_applied_here_m': 0., 'mounting_translation_applied_m': 0.,
            'display': {'drawn': False, 'reason': 'OPTION_OFF' if mode == 0 else 'NO_QUALIFIED_PRIMARY',
                        'orientation': 'up', 'color_rgba': (255, 255, 255, 255), 'outline_rgba': (0, 0, 0, 255)},
            'semantics': 'same qualified hypothesis, mathematical trials; draw calls are not final presentation'}
  if target is None or target.slot is None:
    return result
  if not target_is_current(target, now_ns):
    result['reason'] = 'EXPIRED_OR_FUTURE'
    return result
  receipt = snapshot[1].get(target.slot) if snapshot is not None else None
  angle = snapshot[8].get('ccm_alignment') if snapshot is not None and len(snapshot) > 8 else None
  lifecycle = next((r for r in snapshot[7] if r.slot == target.slot), None) if snapshot is not None and len(snapshot) > 7 else None
  result.update(subject={'slot': target.slot, 'member2_ns': target.time_ns, 'receipt': receipt,
                         'publication': snapshot[3] if snapshot is not None else None,
                         'source_epoch': snapshot[9] if snapshot is not None and len(snapshot) > 9 else None,
                         'lifecycle': lifecycle},
                raw={'forward_m': target.distance, 'left_m': target.lateral, 'relative_speed_mps': target.speed},
                angle=angle)
  reason = ('NO_MATCHING_SLOT_RECEIPT' if receipt is None or receipt.member2_ns != target.time_ns else
            'NO_MATCHING_SLOT_RECEIPT' if snapshot[3] is None or receipt.closed_ns != snapshot[3].closed_ns else
            'NO_OBSERVATION_GENERATION' if lifecycle is None or lifecycle.reinitialized else
            'NO_SOURCE_EPOCH' if len(snapshot) <= 9 or snapshot[9] is None else
            'NO_ANGLE' if angle is None else
            'ANGLE_PUBLICATION_MISMATCH' if angle.get('publication') != snapshot[3] else
            'UNSUPPORTED_PROFILE' if angle.get('profile') != PROFILE else angle.get('reason'))
  if reason is None:
    times = angle.get('event_ns')
    if (not isinstance(times, (tuple, list)) or len(times) != 2 or
        not all(type(t) is int and snapshot[3].start_ns <= t <= snapshot[3].completed_ns for t in times)):
      reason = 'ANGLE_TIME_UNKNOWN_OR_INVALID'
  if reason is None:
    result['h_plus'] = horizontal_trial(target.distance, target.lateral, angle.get('horizontal_deg'), 1)
    result['h_minus'] = horizontal_trial(target.distance, target.lateral, angle.get('horizontal_deg'), -1)
    if result['h_plus'] is None or result['h_minus'] is None:
      reason = 'INVALID_GEOMETRY_OR_ANGLE'
  result['reason'] = reason
  if mode:
    result['display']['reason'] = reason or 'NOT_DRAWN'
  return result


# User's approximate route107 mount report (2026-11-16), and later confirmed
# left-of-centre mount (2026-12-18). Neither defines the OEM CAN origin or the
# height of a radar reflector. These constants are ONLY a ground-marker trial.
SENSOR_HEIGHT_M = .95
SENSOR_LEFT_M = .275


def ground_vertical_comparison(comparison, renderer, radar_to_camera):
  angle = comparison.get('angle') or {}
  result = {'revision': 1, 'reason': 'NO_OBSERVED_GROUND_SUPPORT', 'plus': None, 'minus': None,
            'height_basis': 'observed_model_ground_marker_not_reflector',
            'sensor_height_m': SENSOR_HEIGHT_M, 'sensor_height_source': 'route107_user_approx_0.95m',
            'mount_scope': 'assumed same mount for this display trial; CAN origin and reflector unknown',
            'sensor_left_for_ground_m': SENSOR_LEFT_M, 'raw_lateral_translation_m': 0.,
            'reflector_height_m': None, 'physical_correction_confirmed': False,
            'rotation_order': 'yaw then pitch in provisional x-forward/y-left/z-up',
            'positive_pitch': 'forward axis toward negative z-up; physical correction sign UNKNOWN'}
  comparison['vertical_ground_trial'] = result
  vertical = angle.get('vertical_deg')
  if angle.get('vertical_reason') or type(vertical) not in (int, float) or not math.isfinite(vertical):
    result['reason'] = angle.get('vertical_reason') or 'NO_VERTICAL_ANGLE'
    return result
  raw = comparison.get('raw')
  method = getattr(renderer, 'defender_ccm_ground_inputs', None)
  if raw is None or comparison.get('reason') or method is None:
    return result
  inputs = method(raw['forward_m']+radar_to_camera, raw['left_m'], radar_to_camera, SENSOR_LEFT_M)
  if inputs is None:
    return result
  sensor_z = inputs['sensor_ground_model_z_m']-SENSOR_HEIGHT_M
  ground_z = inputs['target_ground_model_z_m']
  if not all(math.isfinite(v) for v in (sensor_z, ground_z)):
    return result
  z_up = sensor_z-ground_z
  result.update(reason=None, ground=inputs, sensor_model_z_m=sensor_z, raw_trial_z_up_m=z_up)
  for sign, name, horizontal in ((1, 'plus', comparison['h_plus']), (-1, 'minus', comparison['h_minus'])):
    a = math.radians(sign*vertical)
    x = horizontal['trial_forward_m']*math.cos(a)+z_up*math.sin(a)
    z = -horizontal['trial_forward_m']*math.sin(a)+z_up*math.cos(a)
    y = horizontal['trial_left_m']
    result[name] = {'trial_forward_m': x, 'trial_left_m': y, 'trial_model_z_m': sensor_z-z,
                    'trial_z_up_m': z, 'pitch_rotation_deg': sign*vertical,
                    'raw_ground_model_z_m': ground_z, 'delta_model_z_m': sensor_z-z-ground_z,
                    'norm3d_m': math.sqrt(x*x+y*y+z*z)}
  return result
