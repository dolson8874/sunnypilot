"""Bounded display geometry caches. Freshness/selection/draw are never cached."""


class ProjectionCache:
  def __init__(self):
    self.key = None
    self.values = {}
    self.hits = self.misses = 0
    self.ground_inputs = {}

  def bind(self, renderer):
    key_fn = getattr(renderer, 'defender_projection_cache_key', None)
    key = key_fn() if key_fn is not None else None
    if key is None or key != self.key:
      self.values.clear()
      self.ground_inputs.clear()
      self.key = key
    self.renderer = renderer
    return self

  def project_defender_lead(self, distance, lateral, *, audit=None):
    key = (distance, lateral)
    value = self.values.get(key) if self.key is not None else None
    if value is None:
      projection = audit if audit is not None else {}
      point = self.renderer.project_defender_lead(distance, lateral, audit=projection)
      self.misses += 1
      if self.key is not None and len(self.values) < 82:
        # Caller appends viewport/lead provenance after this call: retain only
        # the ground result so another role never inherits those source fields.
        self.values[key] = (point, dict(projection))
      return point
    else:
      self.hits += 1
    if audit is not None:
      audit.update(value[1])
    return value[0]

  def defender_ccm_ground_inputs(self, distance, lateral, origin_distance, origin_lateral):
    method = getattr(self.renderer, 'defender_ccm_ground_inputs', None)
    if method is None:
      return None
    key = (distance, lateral, origin_distance, origin_lateral)
    if self.key is None:
      return method(*key)
    if key not in self.ground_inputs:
      value = method(*key)
      if len(self.ground_inputs) < 4:
        self.ground_inputs[key] = value
      return value
    return self.ground_inputs[key]

  def project_defender_point(self, distance, lateral, height, *, audit=None):
    method = getattr(self.renderer, 'project_defender_point', None)
    if method is None:
      if audit is not None:
        audit['reason'] = 'UNSUPPORTED_TRIAL_POINT_RENDERER'
      return None
    return method(distance, lateral, height, audit=audit)

  def report(self):
    return {
      'hits': self.hits,
      'misses': self.misses,
      'entries': len(self.values),
      'semantics': 'geometry only; expiry and actual draw calls checked on each draw',
    }
