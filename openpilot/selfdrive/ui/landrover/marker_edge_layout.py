"""Bottom-edge display proxies; never modify radar geometry or selection."""
import math

import raylib_nb as rl


def information_proxy(point, rect, size, information, reserved, segment_clear, preferred=None):
  """Bounded annotation placement around information boxes, never a projection.

  The caller rejects warnings first. Keep the actual projection and a separate
  boundary endpoint when that projection itself is covered by information.
  """
  x, y = point
  width, height = size
  original = rl.Rectangle(x-width/2, y-height, width, height)
  overlaps = [(i, r) for i, r in enumerate(information) if rl.check_collision_recs(original, r)]
  if not overlaps or not all(math.isfinite(v) for v in (x, y, width, height)):
    return None
  source_hidden = any(rl.check_collision_point_rec(rl.Vector2(x, y), r) for _, r in overlaps)
  choices = []
  for i, r in overlaps[:8]:
    choices.extend(((('left', i), (r.x-width/2-24., y), (r.x-4., min(max(y, r.y), r.y+r.height))),
                    (('right', i), (r.x+r.width+width/2+24., y), (r.x+r.width+4., min(max(y, r.y), r.y+r.height))),
                    (('above', i), (x, r.y-24.), (min(max(x, r.x), r.x+r.width), r.y-4.)),
                    (('below', i), (x, r.y+r.height+height+24.), (min(max(x, r.x), r.x+r.width), r.y+r.height+4.))))
  for side, at, boundary in sorted(choices, key=lambda c: (c[0] != preferred, math.dist(c[1], point))):
    bounds = rl.Rectangle(at[0]-width/2, at[1]-height, width, height)
    if (bounds.x < rect.x+4. or bounds.y < rect.y+4.
        or bounds.x+bounds.width > rect.x+rect.width-4. or bounds.y+bounds.height > rect.y+rect.height-4.
        or any(rl.check_collision_recs(bounds, r) for r in reserved)):
      continue
    endpoint = boundary if source_hidden else (x, y)
    if not segment_clear(at, endpoint):
      continue
    return {'original_anchor': (x, y), 'display_anchor': at, 'boundary_anchor': endpoint,
            'kind': 'information_overlay_proxy', 'placement_side': side,
            'source_anchor_covered': source_hidden, 'connector_drawn': False, 'connector_reason': 'NOT_ATTEMPTED'}
  return None


def bottom_proxy(point, rect, size, reserved):
  x, y = point
  width, height = size
  bottom = rect.y+rect.height
  if (not all(math.isfinite(v) for v in (x, y, width, height)) or y < bottom-2.
      or not rect.x+width/2+4. <= x <= rect.x+rect.width-width/2-4.):
    return None
  # Bounded placement in the lower third. Do not move a left/right/top outside
  # object onto the screen or draw through a warning to reach the boundary.
  rows = sorted({bottom-32., *(r.y-8. for r in reserved if r.y < bottom)}, reverse=True)
  for top_y in rows[:12]:
    if top_y-height < rect.y+rect.height*2/3:
      continue
    for dx in (0., width+12., -width-12., 2*(width+12.), -2*(width+12.)):
      at_x = x+dx
      bounds = rl.Rectangle(at_x-width/2, top_y-height, width, height)
      if (bounds.x < rect.x+4. or bounds.x+width > rect.x+rect.width-4.
          or any(rl.check_collision_recs(bounds, r) for r in reserved)):
        continue
      return {'original_anchor': (x, y), 'display_anchor': (at_x, top_y),
              'boundary_anchor': (x, bottom-2.), 'kind': 'below_viewport_proxy',
              'connector_drawn': False, 'connector_reason': 'NOT_ATTEMPTED'}
  return None
