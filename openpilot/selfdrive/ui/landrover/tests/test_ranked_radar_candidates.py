"""Debug-only dual hypotheses: actual scan evidence, nearest history and draw provenance."""

from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.tests.radar_test_messages import seal_frames
from openpilot.selfdrive.ui.landrover.candidate_ranking import CandidateRanker
from openpilot.selfdrive.ui.landrover.radar_motion import Motion, select_motion_target
from openpilot.selfdrive.ui.landrover.marker_receiver import OrderedReceiver
from openpilot.selfdrive.ui.landrover.marker_stability import accepted_candidate, accepted_alternatives
from openpilot.selfdrive.ui.landrover.marker_journal import bounded_record
from openpilot.selfdrive.ui.landrover.tests.test_marker_stability import observation, NOW, PERIOD
from openpilot.selfdrive.ui.tests.test_defender_marker_provenance import scene as marker_scene, draw
from openpilot.selfdrive.ui.onroad import defender_lead_markers as markers

scene = marker_scene


def choose(ranker, i, *, near=30.0, far=31.0, lateral=0.1, gen=1, accept=True, motion_changes=None, second_gen=None):
  stamp = NOW + i * PERIOD
  a, sa = observation(stamp, 6 + i, slot=4, distance=near, generation=gen)
  b, sb = observation(stamp, 6 + i, slot=5, distance=far, lateral=lateral, generation=gen if second_gen is None else second_gen)
  motion = Motion(time_ns=stamp, car_ns=stamp, sensor_ns=stamp, speed=20.0, curvature_error=0.005, reason=None)
  if motion_changes:
    motion = replace(motion, **motion_changes)
  decision = {}
  selected, _ = select_motion_target(
    (a, b), motion, stamp, decision=decision, lifecycles=(*sa[7], *sb[7]), publication=sa[3], accept_history=accept, ranker=ranker
  )
  return selected, decision


def test_close_scores_keep_two_and_nearer_is_primary():
  ranker = CandidateRanker()
  for i in range(3):
    selected, decision = choose(ranker, i)
    rank = decision['candidate_ranking']
    assert selected.slot == 4 and rank['state'] == 'ambiguous_pair'
    assert rank['slots'] == (4, 5) and decision['selection_status'] == 'trial'
    assert 'not calibrated probability' in rank['semantics']
    assert all(0 <= row[1] <= 1.04 for row in rank['scores'])
  assert all(row[3] == 3 for row in rank['scores'])


def test_dominant_path_hypothesis_is_single_not_screen_or_model_numeric_match():
  selected, decision = choose(CandidateRanker(), 0, lateral=2.5)
  assert selected.slot == 4
  assert decision['candidate_ranking']['state'] == 'dominant'
  assert decision['candidate_ranking']['slots'] == (4,)
  assert decision['motion']['model_lead_or_path_used'] is False


def test_same_publication_polls_do_not_make_a_track_older_or_self_boost_score():
  ranker = CandidateRanker()
  _, first = choose(ranker, 0)
  for _ in range(20):
    _, current = choose(ranker, 0, accept=False)
    assert current['candidate_ranking']['scores'] == first['candidate_ranking']['scores']
  assert all(entry[2] == 1 for entry in ranker.tracks.values())


def test_current_supported_previous_candidate_breaks_uncertain_near_order_tie():
  ranker = CandidateRanker()
  for i in range(3):
    choose(ranker, i, far=30.1)
  selected, decision = choose(ranker, 3, far=29.9)
  assert decision['candidate_ranking']['state'] == 'ambiguous_pair'
  assert selected.slot == 4
  assert decision['candidate_ranking']['primary_reason'] == 'PREVIOUS_SUPPORTED_NEAR_ORDER_OVERLAP'
  for i in range(4, 7):
    selected, decision = choose(ranker, i, far=28.0)
  assert selected.slot == 5  # A clearly closer supported candidate replaces old preference.


@pytest.mark.parametrize('change', [{'reason': 'INVALID_MOTION_INPUT'}, {'time_ns': 1}, {'curvature': float('nan')}])
def test_invalid_motion_is_not_rescued_by_ranking(change):
  selected, decision = choose(CandidateRanker(), 0, motion_changes=change)
  assert selected is None and decision['candidate_ranking']['slots'] == ()


def test_generation_and_publication_gaps_reset_track_support():
  ranker = CandidateRanker()
  for i in range(3):
    choose(ranker, i)
  _, d = choose(ranker, 3, gen=2)
  assert all(row[3] == 1 for row in d['candidate_ranking']['scores'])
  _, d = choose(ranker, 6, gen=2)
  assert all(row[3] == 1 for row in d['candidate_ranking']['scores'])


def test_pending_conflict_cannot_be_ranked_away_to_a_farther_lead():
  ranker = CandidateRanker()
  ranker.blocked_slots = frozenset((4,))
  selected, d = choose(ranker, 0, far=30.1)
  assert selected is None and d['candidate_ranking']['slots'] == ()


def frames(core, counter, *, second=True):
  payloads = {}
  for slot in (4, 5):
    _, _, m2, _, m4, _ = core.decoder.decoder.layout.slots[slot]
    payloads[m2] = (300 if slot == 4 else 310) << 28 | 2048 << 39 | (1024 if slot == 4 else 1025) << 51
    payloads[m4] = ((slot + 1) if second or slot == 4 else 0) << 20 | 7 << 16
  result = [
    CanData(address, ((counter & 15) | payloads.get(address, 0)).to_bytes(message.size, 'little'), 1)
    for address, message in sorted(core.decoder.decoder.layout.messages.items())
  ]
  return [CanData(*f) for f in seal_frames(result, counter)]


def receiver_scene(monkeypatch):
  from openpilot.selfdrive.ui.landrover import marker_receiver

  core = OrderedReceiver(epoch=(17, NOW - 6 * PERIOD))
  stamp = [NOW - 6 * PERIOD]
  monkeypatch.setattr(marker_receiver.time, 'monotonic_ns', lambda: stamp[0])
  for i in range(7):
    stamp[0] = NOW - (6 - i) * PERIOD
    core.set_motion(Motion(time_ns=stamp[0], car_ns=stamp[0], sensor_ns=stamp[0], checked_ns=stamp[0], speed=20.0, curvature_error=0.005, reason=None))
    core.consume(NS(valid=True, logMonoTime=stamp[0], can=[NS(address=a, dat=d, src=b) for a, d, b in frames(core, i)]), stamp[0])
  return core


def test_real_accepted_pair_has_distinct_membership_proofs_and_current_validity(monkeypatch):
  core = receiver_scene(monkeypatch)
  proof = core.qualification()
  assert proof['revision'] == 5 and proof['qualification_basis'] == 'consecutive_accepted_normal_observations'
  assert proof['count'] == 2 and len(proof['alternatives']) == 1 and proof['alternatives'][0]['count'] == 2
  snap = (*core.snapshot(NOW), (*core.epoch, 0), proof)
  assert accepted_candidate(snap, core.motion, NOW, decision={}).slot == 4
  assert accepted_alternatives(snap, core.motion, NOW)[0][0].slot == 5
  assert accepted_alternatives(snap, core.motion, NOW + 600_000_000) == ()
  core.set_motion(Motion(time_ns=NOW, checked_ns=NOW, reason='INVALID_MOTION_INPUT'))
  assert core.qualification()['count'] == 0 and core.qualification()['alternatives'] == ()


def test_pair_renders_larger_cyan_primary_small_orange_alternative_and_primary_numbers(scene, monkeypatch):
  core = receiver_scene(monkeypatch)
  w = scene.widget
  w._snapshot = (*core.snapshot(NOW), (*core.epoch, 0), core.qualification())
  w._motion = core.motion
  original = (scene.sm['radarState'].leadOne.dRel, scene.sm['radarState'].leadOne.vRel)
  draw(scene)
  record = bounded_record(w._journal_pending)
  items = record['render']['latest']['items']
  primary = next(i for i in items if i['role'] == 'radar')
  alt = next(i for i in items if i['role'] == 'radar_alternative')
  assert primary['triangle'][0] and alt['triangle'][0]
  assert primary['triangle'][4][3] == markers.AMBIGUOUS_PRIMARY_SIZE[1]
  assert alt['triangle'][4][3] == markers.GENERAL_MARKER_SIZE[1]
  assert primary['label'][2] == '?04' and alt['label'][2] == '?05'
  assert primary['numbers'][2].startswith('?04 ')
  assert alt['numbers'][1] == 'PRIMARY_READOUT_ONLY'
  assert record['lead_distance_comparison']['radar_distance_m'] == primary['target']['distance']
  assert (scene.sm['radarState'].leadOne.dRel, scene.sm['radarState'].leadOne.vRel) == original
  # Same snapshot/cache must retain the distinct roles and tips.
  draw(scene)
  assert next(i for i in bounded_record(w._journal_pending)['render']['latest']['items'] if i['role'] == 'radar_alternative')['triangle'][0]
  w.suppress('ALERT_PRIORITY')
  assert not bounded_record(w._journal_pending)['render']['latest']['items']


def test_alternative_vacancy_does_not_replace_primary_readout(scene, monkeypatch):
  core = receiver_scene(monkeypatch)
  proof = core.qualification()
  proof['selection_validation']['valid_slots'] = (4,)
  proof['selection_validation']['ambiguous_pair'] = False
  scene.widget._snapshot = (*core.snapshot(NOW), (*core.epoch, 0), proof)
  scene.widget._motion = core.motion
  draw(scene)
  items = bounded_record(scene.widget._journal_pending)['render']['latest']['items']
  assert not [i for i in items if i['role'] == 'radar_alternative']
  assert next(i for i in items if i['role'] == 'radar')['triangle'][4][3] == markers.LEAD_MARKER_SIZE[1]


def test_all_40_mode_deduplicates_both_candidates_and_keeps_41_item_bound(scene, monkeypatch):
  from openpilot.selfdrive.ui.onroad.defender_radar import SlotObservation, SlotLifecycle
  from openpilot.selfdrive.ui.landrover.marker_stability import observation_key

  core = receiver_scene(monkeypatch)
  w = scene.widget
  base = (*core.snapshot(NOW), (*core.epoch, 0), core.qualification())
  a, b = base[0]
  all_targets = tuple(a if i == 4 else b if i == 5 else a._replace(slot=i, distance=40.0 + i, lateral=3.0 + i * 0.1) for i in range(40))
  observations = tuple(SlotObservation(t.slot, 'occupied', None, t, base[1].get(t.slot)) for t in all_targets)
  lifecycle = tuple(next((l for l in base[7] if l.slot == i), SlotLifecycle(i, 1, None, i + 1, 7, False, True, 6)) for i in range(40))
  w._snapshot = (all_targets, base[1], (('occupied', None),) * 40, base[3], base[4], base[5], observations, lifecycle, *base[8:])
  # Existing proof still belongs to exactly the current same-generation accepted members.
  assert observation_key(w._snapshot, a) == base[10]['key']
  w._motion = core.motion
  draw(scene, all_slots=True)
  record = bounded_record(w._journal_pending)
  items = record['render']['latest']['items']
  assert len(items) == 41
  assert len([i for i in items if i['role'] == 'radar']) == 1
  assert len([i for i in items if i['role'] == 'radar_alternative']) == 1
  assert len([i for i in items if i['role'] == 'surrounding']) == 38
  assert not {4, 5}.intersection(i['target']['slot'] for i in items if i['role'] == 'surrounding')
  assert w._render_diagnostics.failures == 0


def test_alternative_reuse_requires_new_normal_membership_not_old_slot_number(monkeypatch):
  from openpilot.selfdrive.ui.landrover import marker_receiver

  core = receiver_scene(monkeypatch)
  at = [NOW]
  monkeypatch.setattr(marker_receiver.time, 'monotonic_ns', lambda: at[0])
  saw_vacant = False
  new_count = []
  observation_counts = []
  for i in range(7, 18):
    at[0] = NOW + (i - 6) * PERIOD
    core.set_motion(Motion(time_ns=at[0], car_ns=at[0], sensor_ns=at[0], checked_ns=at[0], speed=20.0, curvature_error=0.005, reason=None))
    f = frames(core, i, second=i not in (7, 8))
    core.consume(NS(valid=True, logMonoTime=at[0], can=[NS(address=a, dat=d, src=b) for a, d, b in f]), at[0])
    proof = core.qualification()
    if i == 9:
      assert not proof['alternatives']
      saw_vacant = True
    if saw_vacant and 5 in core.observation_qualifiers:
      observation_counts.append(core.observation_qualifiers[5].count)
    if i > 9 and proof['alternatives']:
      new_count.append(proof['alternatives'][0]['count'])
  # The new generation reuses its own first normal accepted scan, never the
  # pre-vacancy tracker. Native continuity proves the second normal receipt.
  assert saw_vacant and observation_counts[0] == observation_counts[-1] == 2
  assert new_count and new_count[0] == new_count[-1] == 2


@pytest.mark.parametrize(
  'revision,source,basis',
  [
    (2, 'normal_accepted_ranked_candidates', 'consecutive_accepted_candidate_membership'),
    (3, 'normal_accepted_receiver_scans', 'consecutive_accepted_candidate_membership'),
    (3, 'normal_accepted_ranked_candidates', 'draw_count'),
  ],
)
def test_wrong_ranked_evidence_never_qualifies(revision, source, basis):
  from openpilot.selfdrive.ui.landrover.marker_stability import EmphasisTracker

  target, snap = observation()
  proof = {
    'revision': revision,
    'source': source,
    'qualification_basis': basis,
    'count': 2,
    'candidate_slot': target.slot,
    'key': (snap[9], target.slot, 1),
    'publication': tuple((snap[3].start_ns, snap[3].counter, snap[3].closed_ns)),
    'first_eligible_ns': NOW - 100,
    'first_emphasized_ns': NOW - 1,
  }
  assert EmphasisTracker().update(target, snap, NOW, evidence=proof) is None


def test_unknown_stationary_residual_is_not_invented_as_zero_or_scored():
  target, _ = observation()
  row = {
    'slot': target.slot,
    'stable': True,
    'consecutive_publication': True,
    'reinitialized': False,
    'lifecycle_boundary': None,
    'host_generation': 1,
    'motion_residual_m': None,
    'order_error_m': 0.3,
    'reason': 'STATIONARY_CONTINUITY',
    'aligned_x_m': target.distance,
    'uncertainty_envelope_m': None,
  }
  selected, ranking = CandidateRanker().evaluate(
    (target,), (row,), None, NOW, accept=False, half_width=1.15, allowance=0.25, legacy_target=target, legacy_reason='STATIONARY_TRACK_CONTINUITY'
  )
  assert selected is target and ranking['state'] == 'unavailable' and ranking['scores'] == ()


def test_farther_prior_history_cannot_override_clearly_closer_in_path_order():
  ranker = CandidateRanker()
  for i in range(3):
    choose(ranker, i)
  selected, decision = choose(ranker, 3, far=26.0)
  assert selected.slot == 5
  assert decision['candidate_ranking']['slots'][0] == 5


def test_real_writer_preserves_distinct_roles_and_primary_numeric_source(scene, monkeypatch, tmp_path):
  import gzip, json
  from openpilot.selfdrive.ui.landrover.tests.test_marker_journal import writer, ROUTE

  core = receiver_scene(monkeypatch)
  w = scene.widget
  w._snapshot = (*core.snapshot(NOW), (*core.epoch, 0), core.qualification())
  w._motion = core.motion
  draw(scene)
  journal = writer(tmp_path)
  journal._accept(w._journal_pending)
  journal._finish_file(True)
  rows = [json.loads(line) for line in gzip.open(next((tmp_path / ROUTE).glob('*.jsonl.gz')), 'rt')]
  sample = next(row for row in rows if row.get('kind') == 'sample')
  assert journal.counts['oversize_records'] == 0 and journal.counts['serialization_errors'] == 0
  assert sample['context']['colors_rgba']['radar_alternative'] == sample['context']['colors_rgba']['surrounding']
  items = sample['render']['latest']['items']
  assert next(i for i in items if i['role'] == 'radar')['target']['slot'] == 4
  assert next(i for i in items if i['role'] == 'radar_alternative')['target']['slot'] == 5
  assert sample['lead_distance_comparison']['radar_distance_m'] == 30.0


def test_new_supported_raw_track_nearer_than_old_track_cannot_be_delayed_by_history_bonus():
  ranker = CandidateRanker()
  for i in range(3):
    choose(ranker, i)
  selected, decision = choose(ranker, 3, far=26.0, second_gen=2)
  assert selected.slot == 5
  assert decision['candidate_ranking']['primary_reason'] == 'NEAREST_SEPARATED_PATH_ORDER'
  rows = {r[0]: r for r in decision['candidate_ranking']['scores']}
  assert rows[4][3] == 3 and rows[5][3] == 1


def test_dual_readout_imperial_conversion_does_not_change_original_radar_values(scene, monkeypatch):
  core = receiver_scene(monkeypatch)
  w = scene.widget
  w._snapshot = (*core.snapshot(NOW), (*core.epoch, 0), core.qualification())
  w._motion = core.motion
  draw(scene, metric=False)
  record = bounded_record(w._journal_pending)
  primary = next(i for i in record['render']['latest']['items'] if i['role'] == 'radar')
  assert primary['numbers'][2] == '?04 82.6'
  assert primary['target']['distance'] == 30.0
  assert record['lead_distance_comparison']['radar_distance_m'] == 30.0
  assert record['render']['latest']['distance_unit'] == 'ft'


def ranking_rows(stamp, residuals=(0.,.1,.2), *, generation=1):
  targets = tuple(observation(stamp, 6, slot=4+i, distance=30.+i*.2, generation=generation)[0] for i in range(3))
  rows = [dict(slot=t.slot,stable=True,consecutive_publication=True,reinitialized=False,lifecycle_boundary=None,
               host_generation=generation,motion_residual_m=residuals[i],order_error_m=.5,
               uncertainty_envelope_m=1.,aligned_x_m=t.distance,reason='ELIGIBLE') for i,t in enumerate(targets)]
  return targets,rows


def supported_ranker():
  ranker = CandidateRanker()
  for i in range(3):
    stamp = NOW+i*PERIOD
    targets,rows = ranking_rows(stamp)
    pub = NS(start_ns=stamp-90_000_000,counter=i,closed_ns=stamp)
    target, report = ranker.evaluate(targets,rows,pub,stamp,accept=True,half_width=1.15,allowance=.25,
                                      legacy_target=targets[0],legacy_reason='NEAREST_STABLE_MOTION_CANDIDATE')
    assert target.slot == 4
  return ranker,targets,rows,pub


def test_same_publication_close_third_score_keeps_current_accepted_primary():
  ranker,targets,rows,pub = supported_ranker()
  rows[0]['motion_residual_m']=.2
  rows[1]['motion_residual_m']=0.
  rows[2]['motion_residual_m']=.01
  old = dict(ranker.tracks)
  selected,report=ranker.evaluate(targets,rows,pub,pub.closed_ns+1,accept=False,half_width=1.15,allowance=.25,
                                legacy_target=targets[1],legacy_reason='NEAREST_STABLE_MOTION_CANDIDATE')
  assert selected.slot == 4 and report['accepted_primary_revalidated']
  assert report['primary_reason']=='ACCEPTED_PRIMARY_WITHIN_CURRENT_AMBIGUITY'
  assert report['state']=='ambiguous_pair' and 4 in report['slots']
  assert ranker.tracks == old  # A motion poll never becomes an accepted scan.


@pytest.mark.parametrize('change', ('outside','generation','closer','score'))
def test_current_accepted_preference_does_not_cover_a_real_veto(change):
  ranker,targets,rows,pub = supported_ranker()
  rows[0]['motion_residual_m']=.2
  rows[1]['motion_residual_m']=0.
  rows[2]['motion_residual_m']=.01
  if change=='outside':
    rows[0].update(reason='OUTSIDE_MOTION_CORRIDOR',motion_residual_m=1.5)
  elif change=='generation':
    rows[0]['host_generation']=2
  elif change=='closer':
    rows[1]['aligned_x_m']=20.
  else:
    rows[0]['motion_residual_m']=1.
  selected,report=ranker.evaluate(targets,rows,pub,pub.closed_ns+1,accept=False,half_width=1.15,allowance=.25,
                                legacy_target=targets[1],legacy_reason='NEAREST_STABLE_MOTION_CANDIDATE')
  assert selected is None or selected.slot != 4
  assert not report.get('accepted_primary_revalidated',False)
