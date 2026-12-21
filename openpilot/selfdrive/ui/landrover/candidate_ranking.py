"""Bounded, read-only ranking of provisional radar hypotheses, not probabilities."""
import math

from opendbc.car.landrover.radar_interface import SCAN_TIMEOUT_NS
from openpilot.selfdrive.ui.onroad.defender_radar import MAX_RECEIVE_GAP_NS

RANKING_REVISION = 2
DOMINANCE_MARGIN = .12
SCORE_WEIGHTS = (.50, .25, .15, .10)
PREVIOUS_BONUS = .04
PATH_REASONS = frozenset(('ELIGIBLE', 'STATIONARY_CONTINUITY', 'TRIAL_UNCERTAIN_MOTION',
                          'TRIAL_BOUNDARY_CONTINUITY', 'TRIAL_STATIONARY_APPROACH'))
AMBIGUOUS_REASONS = frozenset(('ORDER_INTERVAL_AMBIGUITY', 'UNCERTAINTY_OVERLAP_AMBIGUITY'))


class CandidateRanker:
  def __init__(self):
    self.clear()

  def clear(self):
    self.tracks = {}
    self.publication = self.previous_primary = self.selection_prior = None
    self.blocked_slots = frozenset()

  def evaluate(self, targets, rows, publication, now_ns, *, accept, half_width, allowance,
               legacy_target, legacy_reason, blocking_slot=None):
    by_slot = {t.slot: t for t in targets}
    eligible = {}
    for row in rows:
      target = by_slot.get(row['slot'])
      possible = (row['reason'] == 'OUTSIDE_MOTION_CORRIDOR' and row['motion_residual_m'] is not None and
                  row['uncertainty_envelope_m'] is not None and
                  abs(row['motion_residual_m']) <= half_width+row['uncertainty_envelope_m'])
      if (target is None or not row['stable'] or not row['consecutive_publication'] or row['reinitialized'] or
          row['lifecycle_boundary'] is not None or row['host_generation'] is None or
          row['motion_residual_m'] is None or row['order_error_m'] is None or
          not all(math.isfinite(value) for value in (row['motion_residual_m'], row['order_error_m'])) or
          not (row['reason'] in PATH_REASONS or possible) or row['aligned_x_m'] is None or row['aligned_x_m'] <= 0):
        continue
      key = (target.slot, row['host_generation'])
      eligible[key] = (target, row)
    token = (publication.start_ns, publication.counter, publication.closed_ns) if publication is not None else None
    if accept and token != self.publication:
      consecutive = (token is not None and self.publication is not None and
                     0 < token[0]-self.publication[0] <= MAX_RECEIVE_GAP_NS and ((token[1]-self.publication[1]) & 15) == 1)
      self.selection_prior = self.previous_primary if consecutive else None
      next_tracks = {}
      for key, (target, row) in eligible.items():
        previous = self.tracks.get(key, (None, None, 0))[0] if consecutive else None
        continued = previous is not None and 0 < target.time_ns-previous[0] <= SCAN_TIMEOUT_NS
        current = (target.time_ns, target.distance, target.lateral, target.speed, row['motion_residual_m'])
        next_tracks[key] = (current, previous if continued else None,
                            min(3, self.tracks[key][2]+1) if continued else 1)
      self.tracks, self.publication = next_tracks, token
    allowed = legacy_target is not None or legacy_reason in AMBIGUOUS_REASONS
    # An unstable/untracked blocker cannot be made harmless by a ranking score.
    blocker = next((r for r in rows if r['slot'] == blocking_slot), None)
    if (legacy_target is not None and not any(k[0] == legacy_target.slot for k in eligible)):
      allowed = False
    if any(key[0] in self.blocked_slots for key in eligible):
      allowed = False  # Keep the original winner for pending rejection; do not rerank past it.
    if not allowed or (blocker is not None and not any(k[0] == blocking_slot for k in eligible)):
      if accept:
        self.previous_primary = None
      return legacy_target, {'revision': RANKING_REVISION, 'state': 'unavailable', 'slots': (),
                             'primary_slot': legacy_target.slot if legacy_target else None,
                             'reason': legacy_reason, 'scores': (), 'pool_size': len(eligible)}
    nearest = min((row['aligned_x_m'] for _, row in eligible.values()), default=1.)
    ranked = []
    for key, (target, row) in eligible.items():
      current, previous, count = self.tracks.get(key, (None, None, 0))
      same_receipt = current is not None and current[0] == target.time_ns
      count = count if same_receipt else 0
      trajectory = 0.
      innovation = None
      if previous is not None and same_receipt:
        dt = (target.time_ns-previous[0])/1e9
        longitudinal = abs(target.distance-previous[1]-.5*(target.speed+previous[3])*dt)
        lateral = abs(row['motion_residual_m']-previous[4])
        velocity = abs(target.speed-previous[3])*dt
        innovation = (longitudinal, lateral, velocity)
        trajectory = sum(1./(1.+value/allowance) for value in innovation)/3.*min(1., count/3.)
      residual = abs(row['motion_residual_m']) if row['motion_residual_m'] is not None else half_width
      path = max(0., 1.-residual/(half_width+allowance))
      # Large uncertainty never improves the path score through normalization.
      uncertainty = 1./(1.+(row['uncertainty_envelope_m'] or 0.)/half_width)
      proximity = nearest/row['aligned_x_m']
      past = key == self.selection_prior and count >= 2
      score = sum(w*v for w, v in zip(SCORE_WEIGHTS, (path, trajectory, proximity, uncertainty), strict=True))
      score += PREVIOUS_BONUS if past else 0.
      if math.isfinite(score):
        ranked.append((score, key, target, row, count, (path, trajectory, proximity, uncertainty), innovation, past))
    ranked.sort(key=lambda item: (-item[0], item[3]['aligned_x_m'], item[2].slot))
    if not ranked:
      if accept:
        self.previous_primary = None
      return legacy_target, {'revision': RANKING_REVISION, 'state': 'unavailable', 'slots': (),
                             'primary_slot': legacy_target.slot if legacy_target else None, 'reason': legacy_reason,
                             'scores': (), 'pool_size': 0}
    nominal = [item for item in ranked if item[3]['reason'] in PATH_REASONS]
    if not nominal:
      return None, {'revision': RANKING_REVISION, 'state': 'unavailable', 'slots': (),
                    'primary_slot': None, 'reason': 'NO_NOMINAL_PATH_CANDIDATE', 'scores': (), 'pool_size': len(ranked)}
    top = nominal[0]
    nearest_nominal = min(nominal, key=lambda item: (item[3]['aligned_x_m'], item[2].slot))
    order_priority = (top[3]['aligned_x_m']-nearest_nominal[3]['aligned_x_m'] >
                      top[3]['order_error_m']+nearest_nominal[3]['order_error_m'])
    if order_priority:
      top = nearest_nominal  # A farther history bonus cannot override separated in-path order.
    others = [item for item in ranked if item is not top]
    gap = top[0]-others[0][0] if others else None
    ambiguous = gap is not None and gap < DOMINANCE_MARGIN
    group = [top, others[0]] if ambiguous else [top]
    primary = group[0]
    primary_reason = 'NEAREST_SEPARATED_PATH_ORDER' if order_priority else 'DOMINANT_PATH_TRAJECTORY_SCORE'
    if ambiguous:
      nominal_group = [item for item in group if item[3]['reason'] in PATH_REASONS]
      supported = [item for item in nominal_group if item[4] >= 2]
      choices = supported or nominal_group
      if order_priority:
        primary = nearest_nominal
        primary_reason = 'NEAREST_SEPARATED_PATH_ORDER'
      else:
        primary = min(choices, key=lambda item: (item[3]['aligned_x_m'], item[2].slot))
        previous = next((item for item in choices if item[1] == self.selection_prior), None)
        if (previous is not None and previous[3]['aligned_x_m']-primary[3]['aligned_x_m'] <=
            previous[3]['order_error_m']+primary[3]['order_error_m']):
          primary = previous
          primary_reason = 'PREVIOUS_SUPPORTED_NEAR_ORDER_OVERLAP'
        else:
          primary_reason = 'NEAREST_WITH_ACCEPTED_HISTORY' if supported else 'NEAREST_PROVISIONAL_CANDIDATE'
    # Motion polls may veto an accepted choice, but small score permutations
    # inside this same publication must not manufacture a new observation.
    # Include the still-nominal accepted primary in a close pair, even if a
    # third near-equal score just pushed it out of the first two. A clearly
    # closer nominal object, changed generation or non-nominal geometry wins.
    accepted_primary = next((item for item in nominal if item[1] == self.previous_primary), None)
    if (not accept and token == self.publication and accepted_primary is not None and accepted_primary[4] >= 2
        and not order_priority and top[0]-accepted_primary[0] < DOMINANCE_MARGIN
        and accepted_primary[3]['aligned_x_m']-nearest_nominal[3]['aligned_x_m'] <=
            accepted_primary[3]['order_error_m']+nearest_nominal[3]['order_error_m']):
      if primary is not accepted_primary:
        primary = accepted_primary
        other = next((item for item in ranked if item is not primary), None)
        group = [primary, other] if other is not None else [primary]
        ambiguous = other is not None
        primary_reason = 'ACCEPTED_PRIMARY_WITHIN_CURRENT_AMBIGUITY'
    if accept:
      self.previous_primary = primary[1]
    scored = ranked[:4]
    if primary not in scored:
      scored = [*scored[:3], primary]
    report = {'revision': RANKING_REVISION, 'state': 'ambiguous_pair' if ambiguous else 'dominant',
              'slots': (primary[2].slot, *(item[2].slot for item in group if item is not primary)),
              'primary_slot': primary[2].slot, 'primary_reason': primary_reason,
              'distance_order_basis': 'current aligned longitudinal geometry; raw received Target retained separately',
              'score_gap': gap, 'dominance_margin': DOMINANCE_MARGIN, 'weights': SCORE_WEIGHTS,
              'previous_bonus': PREVIOUS_BONUS, 'previous_key': self.selection_prior,
              'accepted_primary_revalidated': primary_reason == 'ACCEPTED_PRIMARY_WITHIN_CURRENT_AMBIGUITY',
              'pool_size': len(ranked), 'score_rows_omitted': max(0, len(ranked)-4),
              'score_columns': ('slot', 'score', 'generation', 'normal_scan_count', 'aligned_x_m',
                                'path_trajectory_proximity_uncertainty', 'position_velocity_innovation_m', 'previous_preference'),
              'scores': tuple((t.slot, score, key[1], count, row['aligned_x_m'], parts, innovation, past)
                              for score, key, t, row, count, parts, innovation, past in scored),
              'semantics': 'heuristic relative evidence; not calibrated probability, physical identity or OEM ACC selection'}
    return primary[2], report
