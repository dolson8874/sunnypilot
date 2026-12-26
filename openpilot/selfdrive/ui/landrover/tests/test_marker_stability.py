"""Display continuity uses accepted observations, never UI frame counts or old coordinates."""
from dataclasses import replace

import pytest

from opendbc.car.landrover.radar_interface import ScanResult, SlotReceipt
from openpilot.selfdrive.ui.onroad.defender_radar import Target, SlotObservation, SlotLifecycle
from openpilot.selfdrive.ui.landrover.marker_stability import EmphasisTracker, DisplayMemory, observation_key
from openpilot.selfdrive.ui.landrover.radar_motion import Motion, select_motion_target

NOW = 10_000_000_000
PERIOD = 110_000_000


def observation(stamp=NOW, counter=6, *, slot=4, generation=1, epoch=(1, 1, 0), distance=30., lateral=0., speed=0.):
  t = Target(stamp-20_000_000, distance, lateral, speed, True, slot, stamp+300_000_000)
  pub = ScanResult('complete', None, counter & 15, stamp-90_000_000, stamp-10_000_000, stamp, stamp, 'next_header')
  receipts = {slot: SlotReceipt(t.time_ns, stamp-19_000_000, pub.completed_ns, pub.closed_ns)}
  states = tuple(('occupied', None) if i == slot else ('observed-empty', None) for i in range(40))
  lifecycle = SlotLifecycle(slot, generation, None, slot+1, 7, False, True, counter & 255)
  slots = tuple(SlotObservation(i, *states[i], t if i == slot else None, receipts.get(i)) for i in range(40))
  return t, ((t,), receipts, states, pub, pub, (('complete', 1),), slots, (lifecycle,), {}, epoch)


@pytest.mark.parametrize('required', (2, 3))
def test_emphasis_counts_consecutive_accepted_publications_not_draws(required):
  tracker = EmphasisTracker(required)
  first, snap = observation()
  assert tracker.update(first, snap, NOW) is None
  for dt in range(100):
    assert tracker.update(first, snap, NOW+dt) is None
  assert tracker.count == 1
  for i in range(1, required):
    t, snap = observation(NOW+i*PERIOD, 6+i)
    shown = tracker.update(t, snap, NOW+i*PERIOD)
    assert (shown is t) == (i == required-1)
  delay = tracker.report['confirmation_delay_ns']
  assert tracker.update(t, snap, NOW+(required-1)*PERIOD+10) is t
  assert tracker.report['confirmation_delay_ns'] == delay == (required-1)*PERIOD


@pytest.mark.parametrize('change', ['generation', 'epoch', 'slot', 'skipped', 'backwards', 'counter_wrap'])
def test_generation_source_slot_sequence_changes_never_inherit_old_highlight(change):
  tracker = EmphasisTracker()
  first, snap = observation(counter=255)
  tracker.update(first, snap, NOW)
  values = {'generation': {'generation': 2}, 'epoch': {'epoch': (2, 1, 0)}, 'slot': {'slot': 5},
            'skipped': {'counter': 1}, 'backwards': {'counter': 254}, 'counter_wrap': {}}
  t, snap = observation(NOW+PERIOD, 0, **values[change]) if 'counter' not in values[change] else observation(NOW+PERIOD, **values[change])
  result = tracker.update(t, snap, NOW+PERIOD)
  assert (result is t) == (change == 'counter_wrap')
  assert tracker.count == (2 if change == 'counter_wrap' else 1)


@pytest.mark.parametrize('gate', ['CALIBRATION_UNAVAILABLE', 'OUTSIDE_VIEW', 'WARNING_OVERLAY'])
def test_loss_releases_without_hold_and_reappearance_needs_new_confirmation(gate):
  tracker = EmphasisTracker()
  a, first = observation()
  b, second = observation(NOW+PERIOD, 7)
  tracker.update(a, first, NOW)
  assert tracker.update(b, second, NOW+PERIOD) is b
  assert tracker.update(b, second, NOW+PERIOD+1, gate) is None
  assert tracker.update(b, second, NOW+PERIOD+2) is None
  assert tracker.count == 1


@pytest.mark.parametrize('invalid', ['expired', 'unknown_epoch', 'not_complete', 'reinitialized', 'pending_collision', 'vacant'])
def test_invalid_or_unaccepted_state_never_emphasizes(invalid):
  tracker = EmphasisTracker()
  t, snap = observation()
  tracker.update(t, snap, NOW)
  t, snap = observation(NOW+PERIOD, 7)
  if invalid == 'expired':
    t = t._replace(valid_until_ns=NOW)
  elif invalid == 'unknown_epoch':
    snap = (*snap[:9], None)
  elif invalid == 'not_complete':
    snap = (*snap[:3], snap[3]._replace(state='incomplete'), *snap[4:])
  elif invalid == 'reinitialized':
    snap = (*snap[:7], (snap[7][0]._replace(reinitialized=True),), *snap[8:])
  else:
    states = list(snap[2]);states[t.slot] = ('incomplete', 'PENDING_HISTORY_CHANGE') if invalid == 'pending_collision' else ('observed-empty', None)
    snap = (snap[0], snap[1], tuple(states), *snap[3:])
  assert tracker.update(t, snap, NOW+PERIOD) is None


def test_display_memory_retains_small_ranking_changes_but_admits_clear_close_arrivals():
  memory = DisplayMemory()
  targets = tuple(observation(slot=i, distance=20.+i)[0] for i in range(6))
  _, snap = observation()
  snap = (*snap[:7], tuple(observation(slot=i)[1][7][0] for i in range(6)), *snap[8:])
  memory.remember(snap, targets[:4])
  changed = targets[:4] + (targets[4]._replace(distance=22.5), targets[5])
  assert [t.slot for t in memory.order(snap, changed, 4)[:4]] == [0, 1, 2, 3]
  near = targets[5]._replace(distance=10.)
  assert near in memory.order(snap, (*changed[:-1], near), 4)[:4]
  assert len(memory.members) <= 5


def test_relative_label_preference_does_not_store_old_screen_coordinates_or_survive_reuse():
  memory = DisplayMemory()
  t, snap = observation()
  memory.placed(snap, t, 2)
  newer = t._replace(distance=31., lateral=.25, time_ns=t.time_ns+10)
  assert memory.preferred(snap, newer) == 2
  reused = (*snap[:7], (snap[7][0]._replace(generation=2),), *snap[8:])
  assert memory.preferred(reused, newer) is None
  memory.prune(reused, (newer,))
  assert not memory.positions
  assert observation_key((*snap[:9], None), t) is None


def motion(**values):
  return replace(Motion(time_ns=NOW, car_ns=NOW, speed=20., curvature_error=.00001, reason=None), **values)


def test_near_but_separable_in_path_targets_are_not_rejected_only_because_of_three_metres():
  near, far = Target(NOW, 28., 0., 0., slot=1), Target(NOW, 30., 0., 0., slot=2)
  audit = {}
  assert select_motion_target((far, near), motion(), NOW, audit=audit)[0] is near
  assert audit['ambiguity_checks'][0]['reason'] == 'OBSERVED_ORDER_SEPARATED'
  assert audit['ambiguity_checks'][0]['aligned_gap_m'] < 3.
  assert select_motion_target((far, near._replace(distance=29.9)), motion(), NOW)[0] is None


def test_curve_corridor_uses_turn_path_and_leaves_ambiguous_adjacent_slots_unconfirmed():
  k = .008
  x = 40.;y = k*x*x/(1+(1-(k*x)**2)**.5)
  curved = Target(NOW, x+4.08, y, 0., slot=1)
  straight = Target(NOW, 24.08, 0., 0., slot=2)
  assert select_motion_target((curved, straight), motion(curvature=k, yaw=k*20), NOW)[0] is curved
  near = Target(NOW, 28., 1.3, 0., slot=3)
  far = Target(NOW, 30., 0., 0., slot=4)
  assert select_motion_target((far, near), motion(), NOW)[0] is None
  assert select_motion_target((far, near._replace(lateral=3.)), motion(), NOW)[0] is far


def test_source_age_and_relative_motion_change_order_without_changing_original_values():
  old = Target(NOW-100_000_000, 30., 0., -20., slot=1)
  newer = Target(NOW, 29., 0., 0., slot=2)
  before = tuple(old)
  assert select_motion_target((newer, old), motion(), NOW)[0] is old
  assert tuple(old) == before and old.distance == 30.


# The shared scene is primed only for rendering an already-qualified lead.
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene
from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
scene = marker_scene


def show(scene, **options):
  scene.widget.draw(scene.rect, scene.renderer, scene.sm, **options)
  return bounded_record(scene.widget._journal_pending)


@pytest.mark.parametrize('ordinary_option', (True, False))
def test_lost_candidate_becomes_fresh_small_marker_only_when_enabled(scene, ordinary_option):
  scene.sm['radarState'].leadOne.present = False
  initial = show(scene, show_surrounding=ordinary_option)
  assert any(i['role'] == 'radar' and i['triangle'][0] for i in initial['render']['latest']['items'])
  scene.widget._motion = Motion(reason='NO_MOTION')
  current = show(scene, show_surrounding=ordinary_option)
  slots = [i for i in current['render']['latest']['items'] if i['role'] == 'surrounding']
  assert bool(slots) == ordinary_option
  if ordinary_option:
    assert slots[0]['target'] == scene.target._asdict()
    assert slots[0]['triangle'][0] and slots[0]['triangle'][4][2:] == [30., 24.]
    assert slots[0]['source'][1][0] == scene.target.time_ns
  assert scene.widget._highlighted is None
  assert current['context']['emphasis']['state'] == 'released'


def test_transient_other_candidate_releases_old_emphasis_but_does_not_inherit_it(scene, monkeypatch):
  from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
  clock = [NOW]
  monkeypatch.setattr(markers.time, 'monotonic_ns', lambda: clock[0])
  scene.sm['radarState'].leadOne.present = False
  first, snap = observation(counter=7)
  k = .008
  y = k*40**2/(1+(1-(k*40)**2)**.5)
  second = first._replace(slot=5, distance=44.08, lateral=y)
  other_life = snap[7][0]._replace(slot=5, index_raw=6)
  states = tuple(('occupied', None) if i in (4, 5) else ('observed-empty', None) for i in range(40))
  slots = tuple(SlotObservation(i, *states[i], first if i == 4 else second if i == 5 else None, None) for i in range(40))
  snap = ((first, second), snap[1], states, *snap[3:6], slots, (*snap[7], other_life), snap[8], ('render_fixture', 1, 0))
  scene.widget._snapshot = snap
  # Match the primed render fixture's generation/epoch for the initial lead.
  show(scene, show_surrounding=True)
  assert scene.widget._highlighted.slot == 4
  scene.widget._motion = motion(curvature=k, yaw=k*20)
  turn = show(scene, show_surrounding=True)
  assert turn['selection']['decision']['selected_slot'] == 5
  assert scene.widget._highlighted is None and scene.widget._emphasis.count == 1
  assert any(i['role'] == 'surrounding' and i['target']['slot'] == 4 for i in turn['render']['latest']['items'])
  scene.widget._motion = motion()
  return_to_first = show(scene, show_surrounding=True)
  assert return_to_first['selection']['decision']['selected_slot'] == 4
  assert scene.widget._highlighted is None  # Same publication is not another qualifying scan.


def test_label_side_is_retained_with_new_anchor_and_recomputed_on_collision(scene):
  import raylib_nb as rl
  from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers
  scene.widget._display_snapshot = scene.widget._snapshot
  point = (1000., 600.)
  above = rl.Rectangle(950., 490., 100., 55.)
  first, audit = [], {}
  scene.widget._stable_slot_label(scene.target, point, scene.rect, [above], markers.SURROUNDING_COLOR, 42.,
                                   alternates=True, audit=first, placement_audit=audit)
  assert audit['label_layout']['used'] == 1
  next_point = (1020., 610.)
  second, audit = [], {}
  scene.widget._stable_slot_label(scene.target, next_point, scene.rect, [], markers.SURROUNDING_COLOR, 42.,
                                   alternates=True, audit=second, placement_audit=audit)
  assert audit['label_layout']['reason'] == 'KEPT_RELATIVE_PLACEMENT'
  assert second[0].bounds[0]-first[0].bounds[0] == next_point[0]-point[0]
  assert second[0].bounds[1]-first[0].bounds[1] == next_point[1]-point[1]
  third, audit = [], {}
  blocked = rl.Rectangle(*second[0].bounds)
  scene.widget._stable_slot_label(scene.target, next_point, scene.rect, [blocked], markers.SURROUNDING_COLOR, 42.,
                                   alternates=True, audit=third, placement_audit=audit)
  assert audit['label_layout']['used'] != 1 and audit['label_layout']['reason'] == 'CHANGED_FOR_CURRENT_GEOMETRY'
  assert not rl.check_collision_recs(blocked, rl.Rectangle(*third[0].bounds))


def test_emphasis_history_and_per_source_placement_state_are_bounded():
  tracker = EmphasisTracker()
  for i in range(100):
    target, snap = observation(NOW+i*PERIOD, i, slot=i % 2)
    tracker.update(target if i % 3 else None, snap, NOW+i*PERIOD)
  assert len(tracker.history) == 16 and tracker.evictions > 0
  memory = DisplayMemory()
  for slot in range(40):
    target, snap = observation(slot=slot)
    memory.placed(snap, target, slot % 3)
  assert len(memory.positions) == 40
  memory.prune(snap, ())
  assert not memory.positions


def test_warning_clears_qualification_and_draw_output_without_reusing_previous_marker(scene):
  before = show(scene, show_surrounding=True)
  assert before['context']['emphasis']['highlighted_slot'] == 4
  scene.widget.suppress('ALERT_PRIORITY')
  hidden = bounded_record(scene.widget._journal_pending)
  assert hidden['render']['latest']['items'] == [] and hidden['render']['latest']['gate'] == 'ALERT_PRIORITY'
  assert scene.widget._highlighted is None
  after = show(scene, show_surrounding=True)
  assert after['context']['emphasis']['state'] == 'waiting'
  assert scene.widget._highlighted is None and scene.widget._emphasis.count == 1


def test_distant_uncertain_alternative_does_not_block_a_separated_trial_assignment():
  from openpilot.selfdrive.ui.landrover.tests.test_radar_motion_stationary import lifecycle
  a = Target(NOW, 40., 0., 0., slot=4)
  far = a._replace(slot=5, distance=70., lateral=3.)
  m = motion(curvature_error=.002)
  audit = {}
  assert select_motion_target((a, far), m, NOW, audit=audit, lifecycles=(lifecycle(), lifecycle(slot=5)))[0] is a
  assert audit['selection_status'] == 'trial'
  # Lateral uncertainty alone cannot extend the longitudinal interval.
  close = far._replace(distance=41., lateral=2.)
  assert select_motion_target((a, close), motion(curvature_error=.005), NOW,
                               lifecycles=(lifecycle(), lifecycle(slot=5)))[0] is a
  # Both longitudinal intervals really overlap for this closer alternative.
  close = far._replace(distance=40.3, lateral=2.)
  assert select_motion_target((a, close), motion(curvature_error=.005), NOW,
                               lifecycles=(lifecycle(), lifecycle(slot=5)))[0] is None


@pytest.mark.parametrize('slot', [None, -1, 40, 100])
def test_unknown_or_invalid_slot_identity_cannot_qualify_or_grow_placement_cache(slot):
  memory, tracker = DisplayMemory(), EmphasisTracker()
  target, snap = observation()
  invalid = target._replace(slot=slot)
  assert tracker.update(invalid, snap, NOW) is None
  memory.placed(snap, invalid, 0)
  assert not memory.positions


def test_same_publication_reordering_or_nonconsecutive_acceptance_does_not_count_a_scan():
  tracker = EmphasisTracker()
  a, first = observation(counter=6)
  b, second = observation(NOW+PERIOD, 7)
  assert tracker.update(a, first, NOW) is None
  assert tracker.update(b, second, NOW+PERIOD) is b
  # A repeated old publication cannot revive or inherit the later highlight.
  assert tracker.update(a, first, NOW+PERIOD+1) is None
  broken = (*second[:7], (second[7][0]._replace(consecutive_publication=False),), *second[8:])
  assert tracker.update(b, broken, NOW+PERIOD+2) is None


def test_slot_epoch_or_generation_change_discards_membership_and_relative_placement():
  memory = DisplayMemory()
  old, snap = observation()
  memory.remember(snap, (old,));memory.placed(snap, old, 1)
  for gen in range(2, 102):
    t, current = observation(generation=gen)
    assert memory.preferred(current, t) is None
    memory.placed(current, t, 2)
    assert len(memory.positions) == 1  # A number's old generations do not accumulate.
  changed = (*current[:9], ('other_source', 2, 0))
  memory.prune(changed, (t,))
  assert not memory.positions and not memory.members


def test_all_current_bodies_are_reserved_before_labels_so_numbers_cannot_hide_another_marker(scene):
  from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import snapshot
  scene.sm['radarState'].leadOne.present = False
  scene.widget._motion = Motion(reason='NO_MOTION')
  other = scene.target._replace(slot=7, distance=40.)
  scene.widget._snapshot = snapshot((scene.target, other))
  scene.renderer.project_defender_lead = lambda distance, lateral, **kw: (1000., 600. if distance < 35. else 530.)
  record = show(scene, show_surrounding=True)
  ordinary = [i for i in record['render']['latest']['items'] if i['role'] == 'surrounding']
  assert len(ordinary) == 2 and all(i['triangle'][0] for i in ordinary)
  assert all(i['label'][0] for i in ordinary)
  first = next(i for i in ordinary if i['target']['slot'] == 4)
  assert first['projection']['label_layout']['used'] == 1  # Above would collide with the second body.


def test_cached_label_layout_reports_reuse_without_mutating_the_previous_draw(scene):
  from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import snapshot
  scene.sm['radarState'].leadOne.present = False
  scene.widget._motion = Motion(reason='NO_MOTION')
  other = scene.target._replace(slot=7, distance=40., lateral=3.)
  scene.widget._snapshot = snapshot((scene.target, other))
  scene.renderer.defender_projection_cache_key = lambda: ('known_current_geometry',)
  first = show(scene, show_surrounding=True)
  second = show(scene, show_surrounding=True)
  a = next(i for i in first['render']['latest']['items'] if i['role'] == 'surrounding')
  b = next(i for i in second['render']['latest']['items'] if i['role'] == 'surrounding')
  assert a['projection']['label_layout']['reason'] == 'INITIAL_PLACEMENT'
  assert b['projection']['label_layout']['reason'] == 'CACHED_CURRENT_GEOMETRY'
  assert a['label'] == b['label'] and scene.widget._layout_hits > 0
