"""card's current audio lease over existing carStateSP; no persistent authority."""
from openpilot.cereal import log
from opendbc.car.landrover.warning_runtime import AUTOMATIC_RULES, LOW_SPEED
from openpilot.selfdrive.car.landrover.warning_audio import ROUTE, ROUTING_VERSION, LEASE_NS

PROFILE_EVENT_IDS = {f'{name}/{rule.alert_type}': getattr(log.OnroadEvent.EventName, name)
                     for name, rule in AUTOMATIC_RULES.items()}
EVENT_ID_PROFILES = {value: key for key, value in PROFILE_EVENT_IDS.items()}
LOW_PROFILE = f'{LOW_SPEED}/{AUTOMATIC_RULES[LOW_SPEED].alert_type}'


class AudioRouteMemory:
  __slots__ = ('value',)

  def __init__(self):
    self.value = None

  def get(self, key):
    return self.value if key == ROUTE else None

  def put(self, key, value):
    if key != ROUTE:
      raise ValueError('Unexpected audio routing key')
    self.value = value


def publish_audio_state(cs_sp, route, now):
  """Small typed copy; never renew timestamps or convert a receipt to a grant."""
  target = cs_sp.init('defenderWarningAudio')
  if not isinstance(route, dict):
    return
  target.version = route['version']
  target.controllerStartMonoTime = route['controllerStartNs']
  target.publishedMonoTime = route['publishedNs']
  grant = route.get('routing')
  if isinstance(grant, dict) and now < grant['validUntilNs']:
    target.valid = True
    target.observedMonoTime = grant['observedNs']
    target.validUntilMonoTime = grant['validUntilNs']
    target.firmwareIdentity = grant['firmwareIdentity']
    target.allowedEventIds = [PROFILE_EVENT_IDS[profile] for profile in grant['allowed']]
    sustain = grant.get('sustain', [])
    if sustain not in ([], [LOW_PROFILE]):
      raise ValueError('Unknown audio continuation profile')
    target.sustainLowSpeed = bool(sustain)
  receipt = route.get('receipt')
  if isinstance(receipt, dict) and now < receipt['validUntilNs']:
    target.hasReceipt = True
    target.txPublishedMonoTime = receipt['txPublishedNs']
    target.txEchoMonoTime = receipt['txEchoNs']
    target.receiptAlertType = receipt['alertType']
    target.receiptToken = receipt['token']


def read_audio_state(sm, now):
  if sm is None or not sm.all_checks(['carStateSP']):
    return None
  stamp = sm.logMonoTime['carStateSP']
  if not 0 < stamp <= now < stamp + LEASE_NS:
    return None
  value = sm['carStateSP'].defenderWarningAudio
  # Bound untrusted list/text copies before rebuilding the existing validator's
  # input. Defaults in old rlogs are deliberately not compatible authority.
  if (value.version != ROUTING_VERSION or len(value.allowedEventIds) > 16
      or len(value.firmwareIdentity) > 4
      or any(x not in EVENT_ID_PROFILES for x in value.allowedEventIds)
      or not value.publishedMonoTime <= stamp):
    return None
  grant = ({'observedNs': value.observedMonoTime, 'validUntilNs': value.validUntilMonoTime,
            'firmwareIdentity': list(value.firmwareIdentity),
            'allowed': [EVENT_ID_PROFILES[x] for x in value.allowedEventIds],
            'sustain': [LOW_PROFILE] if value.sustainLowSpeed else []} if value.valid else None)
  return {'version': value.version, 'controllerStartNs': value.controllerStartMonoTime,
          'publishedNs': value.publishedMonoTime, 'routing': grant,
          'basis': 'HOST_ROUTING_NOT_SPEAKER_ACK'}
