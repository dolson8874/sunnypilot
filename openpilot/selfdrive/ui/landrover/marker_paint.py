"""Bounded annotation painting, after the whole current layout is planned."""
import math


class PaintPlan:
  maximum = 512

  def __init__(self):
    self.calls = []
    self.executed = 0
    self.overflow = False

  def add(self, function, *args, **kwargs):
    if len(self.calls) >= self.maximum:
      self.overflow = True
      return
    self.calls.append((function, args, kwargs))

  def flush(self):
    # Overflow is checked before any call; never claim an incomplete plan as
    # a fully drawn frame. A failed renderer call is likewise not journaled.
    if self.overflow:
      raise ValueError('Marker paint plan exceeds its bounded capacity')
    for function, args, kwargs in self.calls:
      function(*args, **kwargs)
      self.executed += 1

  def record(self):
    return {'revision': 1, 'commands': len(self.calls), 'executed': self.executed,
            'overflow': self.overflow, 'semantics': 'queued annotation commands; not GPU-call count or final presentation'}


def emit(plan, function, *args, **kwargs):
  if plan is None:
    function(*args, **kwargs)
  else:
    plan.add(function, *args, **kwargs)


def connector_detour(start, end, rect, blocked, intersects, padding):
  """At most three current segments around information/labels, never a hold.

  Endpoints were already clipped against the marker and boundary by the
  existing connector planner. Every segment still checks every obstacle.
  """
  if not all(math.isfinite(v) for point in (start, end) for v in point):
    return None
  blockers = [r for r in blocked if intersects(start, end, r, padding) is not None][:8]
  margin = padding+2.
  xs = {start[0], end[0], *(x for left, top, width, height in blockers for x in (left-margin, left+width+margin))}
  ys = {start[1], end[1], *(y for left, top, width, height in blockers for y in (top-margin, top+height+margin))}
  paths = [(start, (x, start[1]), (x, end[1]), end) for x in sorted(xs)]
  paths += [(start, (start[0], y), (end[0], y), end) for y in sorted(ys)]
  valid = []
  for path in paths:
    points = tuple(p for i, p in enumerate(path) if i == 0 or math.dist(p, path[i-1]) > .1)
    if len(points) < 2 or any(not (rect.x+1 <= x <= rect.x+rect.width-1 and
                                  rect.y+1 <= y <= rect.y+rect.height-1) for x, y in points):
      continue
    if any(intersects(a, b, obstacle, padding) is not None
           for a, b in zip(points, points[1:]) for obstacle in blocked):
      continue
    valid.append((sum(math.dist(a, b) for a, b in zip(points, points[1:])), points))
  return min(valid, key=lambda row: row[0])[1] if valid else None
