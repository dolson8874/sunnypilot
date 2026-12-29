"""Device-side checks for this branch's added settings, using its generated UI schema.

This is an adapter for the existing sunnylink RPC, not another synchronization
service. Existing upstream settings keep their current RPC behavior.
"""
import base64
from contextlib import contextmanager
from functools import lru_cache
import threading
import time
import zlib

from openpilot.cereal import messaging
from openpilot.sunnypilot.modeld_v2.constants import PREFERENCE_PARAM, read_lane_preference
from openpilot.sunnypilot.modeld_v2.blendful_runner import boot_time_ns

REMOTE_KEYS = frozenset({
  'Blendful', PREFERENCE_PARAM, 'FlexrayLoggingEnabled', 'FlexrayShowStatus', 'FlexraySkipSource5Recording',
  'DefenderLeadMarkers', 'DefenderGearCandidate',
  'DefenderSurroundingRadarMarkers', 'DefenderAllRadarSlots', 'UIRecordingMode',
})
# Derived evidence/legacy migration fields and local actions are not remote controls.
DEVICE_ONLY_KEYS = frozenset({
  'DefenderVehicleTrialRequest', 'DefenderVehicleTrialStatus', 'DefenderVehicleTrialMenuTime', 'DefenderWarningRuntimeToken',
  'DefenderByteSweepRequest', 'DefenderByteSweepToken',
  'DefenderDistanceComparison',  # Retired menu; preserve legacy local values only.
  'DefenderFpgaFirmwareRelease',  # Device-only maintenance choice; no remote updater.
  'BlendfulModelSupport', 'FlexrayLoggerAck', 'FlexrayDiagnosticBus', 'DefenderLkasIndependent', 'RR2017Mads',
  'DefenderLanePreference', 'DefenderLanePreferenceStep', 'DoReboot', 'DoShutdown', 'DoUninstall',
  'IsOffroad', 'ModelRunnerTypeCache', 'ChestnutActive', 'ChestnutLoading',
  'CarParams', 'CarParamsPersistent', 'CarParamsSP', 'CarParamsSPPersistent',
})
_lock = threading.Lock()
_sm = None


@contextmanager
def settings_context():
  global _sm
  with _lock:
    if _sm is None:
      _sm = messaging.SubMaster(['deviceState', 'carState', 'carControl', 'selfdriveState', 'selfdriveStateSP', 'modelV2'], frequency=10)
    _sm.update(0)
    yield _sm


def fresh(sm, service, now, maximum=2.):
  return bool(sm is not None and sm.valid[service] and sm.seen[service] and
              0 <= now - sm.recv_time[service] <= maximum and
              0 <= boot_time_ns() / 1e9 - sm.logMonoTime[service] / 1e9 <= maximum)


@lru_cache(maxsize=1)
def definitions():
  from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import generate_schema, _walk_all_items
  result = {}
  _walk_all_items(generate_schema(), lambda item: result.update({item['key']: item}) if item.get('key') in REMOTE_KEYS else None)
  if result.keys() != REMOTE_KEYS:
    raise ValueError('Added sunnylink setting definitions are incomplete')
  return result


def _rule(rule, params, caps, offroad):
  kind = rule['type']
  if kind == 'offroad_only':
    return offroad
  if kind == 'capability':
    return caps.get(rule['field']) == rule['equals']
  if kind == 'param':
    value = params.get(rule['key'])
    if value is None:
      value = params.get_default_value(rule['key'])
    return value == rule['equals']
  if kind in ('all', 'any'):
    values = [_rule(r, params, caps, offroad) for r in rule['conditions']]
    return all(values) if kind == 'all' else any(values)
  if kind == 'not':
    return not _rule(rule['condition'], params, caps, offroad)
  return False  # New rule kinds require a corresponding save-path review.


def decoded_value(key, encoded, compressed=False):
  """Validate storage bounds without mutation, also used by backup restoration."""
  if len(encoded) > 1024:
    raise ValueError('Setting payload is too large')
  value = base64.b64decode(encoded, validate=True)
  if compressed:
    decoder = zlib.decompressobj(16 + zlib.MAX_WBITS)
    value = decoder.decompress(value, 257)
    if not decoder.eof or decoder.unused_data:
      raise ValueError('Invalid compressed setting')
  if len(value) > 256:
    raise ValueError('Setting value is too large')
  text = value.decode('utf-8')
  item = definitions()[key]
  if item['widget'] == 'toggle':
    if text.lower() not in ('true', 'false', '0', '1'):
      raise ValueError('A boolean setting is required')
    result = text.lower() in ('true', '1')
  elif item['widget'] == 'option':
    # The lane-preference key stores integer levels, never cm or percentages.
    result = int(text)
    if str(result) != text or not item['min'] <= result <= item['max'] or (result - item['min']) % item['step']:
      raise ValueError('Setting level is out of range')
  else:
    result = text
    if result not in [o['value'] for o in item['options']]:
      raise ValueError('Unsupported setting option')
  return result


def validated_value(key, encoded, compressed, params, sm):
  """Direct remote edits must also satisfy current model/vehicle/live guards."""
  result = decoded_value(key, encoded, compressed)
  item = definitions()[key]
  from openpilot.sunnypilot.sunnylink.capabilities import generate_capabilities
  now = time.monotonic()
  if not fresh(sm, 'deviceState', now):
    raise ValueError('Current device state is unavailable')
  offroad = not sm['deviceState'].started
  caps = generate_capabilities(params, sm=sm, now=now)
  if item.get('blocked') or not all(_rule(r, params, caps, offroad) for r in item.get('visibility', []) + item.get('enablement', [])):
    raise ValueError('Setting is unavailable in the current state')
  return result


def selected_platform(params, CP, offroad):
  selection = params.get('CarPlatformBundle') if offroad else None
  return selection.get('platform') if isinstance(selection, dict) and selection else getattr(CP, 'carFingerprint', None)


def effective_preference(params, sm):
  # Preserve legacy/unset behavior without materializing or resetting a new Param.
  from opendbc.car.structs import car
  raw = params.get('CarParamsPersistent')
  CP = messaging.log_from_bytes(raw, car.CarParams) if raw is not None else None
  offroad = not sm['deviceState'].started if fresh(sm, 'deviceState', time.monotonic()) else params.get_bool('IsOffroad')
  return read_lane_preference(params, selected_platform(params, CP, offroad))
