"""Bounded display geometry caches. Freshness/selection/draw are never cached."""


class ProjectionCache:
  def __init__(self):
    self.key = None
    self.values = {}
    self.hits = self.misses = 0

  def bind(self, renderer):
    key_fn = getattr(renderer, 'defender_projection_cache_key', None)
    key = key_fn() if key_fn is not None else None
    if key is None or key != self.key:
      self.values.clear()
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



  def report(self):
    return {
      'hits': self.hits,
      'misses': self.misses,
      'entries': len(self.values),
      'semantics': 'geometry only; expiry and actual draw calls checked on each draw',
    }
