"""Bottom-edge display proxies; never modify radar geometry or selection."""
import math

import raylib_nb as rl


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
