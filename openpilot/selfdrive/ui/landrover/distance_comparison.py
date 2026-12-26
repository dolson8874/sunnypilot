"""Shared fixed-offset radar analysis distance; received Targets stay raw."""
import math

REVISION = 2
OFFSET_M = 4.08
EXPERIMENT_ID = '057-front-tape-display-4.08m-v2'


def distance_basis():
  return {'revision': 2, 'id': 'radar-raw-minus-4.08m', 'offset_m': OFFSET_M,
          'algorithm': 'raw_radar_distance_minus_offset_once', 'unit': 'm',
          'scope': 'analysis_selection_projection_and_readout',
          'nonpositive': 'retained_in_audit_but_not_a_forward_candidate',
          'physical_calibration_verified': False, 'raw_target_values_changed': False}


def experiment_metadata():
  return {'revision': REVISION, 'id': EXPERIMENT_ID, 'offset_m': OFFSET_M,
          'algorithm': 'subtract_fixed_offset_after_selection', 'status': 'user_selected_fixed_offset_not_vehicle_calibration',
          'activation': 'sample.distance_candidate_comparison.enabled', 'time_extrapolation': 'none'}


def candidate_distance(distance):
  return distance - OFFSET_M if distance is not None and math.isfinite(distance) and distance > 0 else None


def forward_distance(distance):
  value = candidate_distance(distance)
  return value if value is not None and value > 0 else None


def candidate_text(distance, metric):
  value = candidate_distance(distance)
  return f'{value if metric else value / .3048:.1f}' if value is not None else None


def comparison_record(rendered, selection, lifecycles, context):
  """Worker-side record of the actual draw inputs, not the latest receiver."""
  enabled = bool(context.get('distance_comparison_enabled', False))
  latest = rendered.get('latest')
  display = context.get('distance_candidate_display')
  result = {'revision': REVISION, 'experiment_id': EXPERIMENT_ID, 'enabled': enabled, 'candidate_offset_m': OFFSET_M,
            'state': 'OPTION_OFF' if not enabled else 'NO_RENDER' if latest is None else latest['gate'] or 'NO_RADAR_CANDIDATE',
            'uncorrected_distance_m': None, 'candidate_distance_m': None, 'model_distance_m': None,
            'radar_minus_model_m': None, 'candidate_minus_model_m': None,
            'model_time_ns': None, 'radar_time_ns': None,
            'green_source': 'radarState.leadOne' if context.get('lead_source_revision') == 2 else 'modelV2.leadsV3[0]',
            'radar_relative_speed_mps': None, 'model_relative_speed_mps': None, 'draw_ns': latest['draw_ns'] if latest else None,
            'decision_ns': latest['decision_ns'] if latest else None, 'source': None,
            'paired': (selection.get('decision') or {}).get('paired') if selection else None,
            'same_physical_vehicle': None, 'time_extrapolation': 'none',
            'clock_semantics': 'timestamps as reported; common origin not asserted', 'canonical_distance_unit': 'm',
            'display': display, 'semantics': ('raw and corrected numeric comparison; marker geometry uses the shared fixed-offset distance'
              if context.get('radar_distance_basis') or context.get('radar_distance_correction_active') else 'separate diagnostic scalar; marker position uses original distance')}
  if not enabled or latest is None or latest['gate']:
    return result
  items = {i['role']: i for i in latest['items'] if i['role'] in ('model', 'radar')}
  radar = items.get('radar', {})
  target = radar.get('target')
  model = items.get('model', {}).get('target')
  observation = context.get('lead_one') or {}
  if context.get('lead_source_revision') == 2 and observation.get('distance_m') is not None:
    model = {'distance': observation['distance_m'], 'speed': observation['relative_speed_mps'], 'time_ns': observation['event_ns']}
  if model:
    result.update(model_distance_m=model['distance'], model_time_ns=model['time_ns'],
                  model_relative_speed_mps=model['speed'])
  if not target:
    return result
  distance = target['distance']
  candidate = candidate_distance(distance)
  if candidate is None:
    result['state'] = 'INVALID_DISTANCE'
    return result
  index, receipt = radar['source']
  publication = rendered['publications'][index] if index is not None else None
  generation = next((life[1] for role, slot, life in lifecycles
                     if role == 'radar' and slot == target['slot'] and life is not None), None)
  result.update(state='AVAILABLE', uncorrected_distance_m=distance, candidate_distance_m=candidate,
                radar_time_ns=target['time_ns'], radar_relative_speed_mps=target['speed'], source={'slot': target['slot'], 'host_generation': generation,
                  'publication_index': index, 'publication': publication, 'member2_member3_completed_closed_ns': receipt})
  if model:
    result.update(radar_minus_model_m=distance-model['distance'], candidate_minus_model_m=candidate-model['distance'])
  return result
