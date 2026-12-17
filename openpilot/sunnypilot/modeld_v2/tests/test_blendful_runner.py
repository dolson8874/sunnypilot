from functools import partial
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log, messaging
from openpilot.selfdrive.modeld.constants import ModelConstants as StockConstants
from openpilot.selfdrive.modeld.modeld import get_action_from_model as stock_action
from openpilot.selfdrive.modeld.parse_model_outputs import Parser as StockParser
from openpilot.sunnypilot.modeld_v2.blendful import Blendful
from openpilot.sunnypilot.modeld_v2.blendful_runner import (
  BlendfulContract, BlendfulRunner, CONTRACT_REVISION, SUPPORT_PARAM, cached_support,
  model_key, verify_parser_contract,
)
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
from openpilot.sunnypilot.modeld_v2.modeld import ModelState
from openpilot.sunnypilot.modeld_v2.parse_model_outputs import Parser
from openpilot.sunnypilot.modeld_v2.tests.test_blendful import frame

SLICES = {'plan': slice(0, 990), 'lane_lines': slice(990, 1518), 'lane_lines_prob': slice(1518, 1526)}


class Parameters:
  def __init__(self, enabled=True):
    self.values = {'Blendful': enabled, 'BlendfulLanePreferenceStep': 0}
    self.writes = 0

  def get(self, key, **kwargs):
    return self.values.get(key)

  def get_bool(self, key):
    return bool(self.values.get(key))

  def put(self, key, value):
    self.writes += 1
    self.values[key] = value


class Streams(dict):
  def __init__(self):
    super().__init__(carState=SimpleNamespace(vEgo=20., canValid=True, steeringPressed=False, leftBlinker=False, rightBlinker=False,
                                             steerFaultTemporary=False, steerFaultPermanent=False),
                     carControl=SimpleNamespace(latActive=True),
                     extrinsicsCalibration=SimpleNamespace(calStatus=log.ExtrinsicsCalibration.Status.calibrated))
    self.alive = self.freq = self.valid = True

  def all_alive(self, _): return self.alive
  def all_freq_ok(self, _): return self.freq
  def all_valid(self, _): return self.valid


def output(**kwargs):
  data = frame(**kwargs)
  plan = np.zeros((1, 33, 15))
  plan[..., :3] = data['plan']
  plan[..., 3] = 20.
  data['plan'] = plan
  return data


def model(runner='stock', ref=None):
  parser, constants = (StockParser, StockConstants) if runner == 'stock' else (Parser, ModelConstants)
  return SimpleNamespace(blendful_key=model_key(runner, False, ref),
                         blendful_contract=verify_parser_contract(parser, SLICES, constants))


def action_values(action):
  return action.desiredCurvature, action.desiredAcceleration, action.shouldStop


def prepare(bridge, source, data, sm, tick=1, **kw):
  bridge.prepare(source, data, sm, log.Desire.none, log.LaneChangeState.off, True,
                 1_000_000_000 + tick * 50_000_000, now_ns=1_075_000_000 + tick * 50_000_000, **kw)


@pytest.mark.parametrize('parser,constants', [(StockParser, StockConstants), (Parser, ModelConstants)])
def test_reviewed_parser_contracts(parser, constants):
  assert verify_parser_contract(parser, SLICES, constants) == BlendfulContract(True, 'compatible')
  for missing in SLICES:
    assert not verify_parser_contract(parser, {k:v for k,v in SLICES.items() if k != missing}, constants).supported
  assert not verify_parser_contract(parser, SLICES | {'plan': slice(0, 2)}, constants).supported
  bad_axis = SimpleNamespace(PLAN_WIDTH=15, LANE_LINES_WIDTH=2, MODEL_FREQ=10,
                             X_IDXS=constants.X_IDXS, T_IDXS=constants.T_IDXS)
  assert verify_parser_contract(parser, SLICES, bad_axis).detail == 'axisContract'
  bad_axis.MODEL_FREQ, bad_axis.X_IDXS = 20, list(np.arange(33))
  assert verify_parser_contract(parser, SLICES, bad_axis).detail == 'axisContract'
  assert verify_parser_contract(SimpleNamespace(__module__='unknown'), SLICES, constants).detail == 'parserContract'


@pytest.mark.parametrize('runner', ['stock', 'tinygrad'])
@pytest.mark.parametrize('direct_action', [False, True])
@pytest.mark.parametrize('speed', [0., .2, .3, 2., 20., 40.])
@pytest.mark.parametrize('accel', [-2., 0., 1.])
def test_off_preserves_each_runners_action(runner, direct_action, speed, accel):
  data, sm, params = output(), Streams(), Parameters(False)
  sm['carState'].vEgo = speed
  if direct_action:
    data['action'] = np.array([[.2, accel]], dtype=np.float32)
  data['plan'][..., 6] = accel
  data['plan'][..., 12] = .003
  data['plan'][..., 11] = .02
  bridge, source = BlendfulRunner(params, ''), model(runner)
  prepare(bridge, source, data, sm)
  previous = log.ModelDataV2.Action(desiredCurvature=.001, desiredAcceleration=.1)
  if runner == 'stock':
    action = partial(stock_action, data, previous, .3, .5, speed)
  else:
    state = SimpleNamespace(constants=ModelConstants, PLANPLUS_CONTROL=1., LONG_SMOOTH_SECONDS=.3,
                            LAT_SMOOTH_SECONDS=.1, MIN_LAT_CONTROL_SPEED=.3, generation=10, mlsim=False)
    action = partial(ModelState.get_action_from_model, state, data, previous, .3, .5, speed)
  assert action_values(action(blendful=bridge)) == action_values(action())
  assert bridge.controller.curvature == 0
  assert bridge.controller.reason == 'disabled'


@pytest.mark.parametrize('runner', ['stock', 'tinygrad'])
def test_existing_controller_applied_once_and_reported(runner):
  params, sm, data = Parameters(), Streams(), output(center=.5)
  bridge, source, legacy = BlendfulRunner(params, ''), model(runner), Blendful(True)
  previous = log.ModelDataV2.Action()
  state = SimpleNamespace(constants=ModelConstants, PLANPLUS_CONTROL=1., LONG_SMOOTH_SECONDS=.3,
                          LAT_SMOOTH_SECONDS=0., MIN_LAT_CONTROL_SPEED=.3, generation=10, mlsim=False)
  for tick in range(1, 101):
    prepare(bridge, source, data, sm, tick)
    fn = stock_action if runner == 'stock' else partial(ModelState.get_action_from_model, state)
    actual = fn(data, previous, .3, .5, 20., blendful=bridge)
    expected = fn(data, previous, .3, .5, 20., blendful=partial(legacy.update, data, 20., True))
    assert action_values(actual) == action_values(expected)
    assert bridge(0.) == 0.  # A second callback cannot add another correction.
  assert actual.desiredCurvature != 0
  message = messaging.new_message('modelDataV2SP')
  bridge.fill(message.modelDataV2SP)
  assert message.modelDataV2SP.blendfulReason == 'correcting'
  assert message.modelDataV2SP.blendfulCurvature == pytest.approx(bridge.controller.curvature)
  assert message.modelDataV2SP.modelCurvature == bridge.base_curvature
  assert params.writes == 1
  assert cached_support(params, source.blendful_key).supported
  assert not cached_support(params, model_key('tinygrad', False, 'different')).supported


@pytest.mark.parametrize('block,reason', [
  ('alive','inputStale'), ('freq','inputFrequency'), ('valid','inputInvalid'), ('can','inputInvalid'),
  ('calibration','uncalibrated'), ('lat','inactive'), ('pressed','inactive'), ('left','inactive'), ('right','inactive'),
  ('fault','inactive'), ('speed','lowSpeed'), ('nan','inputInvalid'), ('missing','inputInvalid'), ('shape','inputInvalid'),
])
def test_blocks_clear_stored_correction(block, reason):
  params, sm, data = Parameters(), Streams(), output(center=.5)
  bridge, source = BlendfulRunner(params, ''), model()
  for tick in range(1, 60):
    prepare(bridge, source, data, sm, tick); bridge(0.)
  assert bridge.controller.curvature != 0
  if block in ['alive','freq','valid']: setattr(sm,block,False)
  elif block == 'can': sm['carState'].canValid = False
  elif block == 'calibration': sm['extrinsicsCalibration'].calStatus = log.ExtrinsicsCalibration.Status.uncalibrated
  elif block == 'lat': sm['carControl'].latActive = False
  elif block == 'pressed': sm['carState'].steeringPressed = True
  elif block == 'left': sm['carState'].leftBlinker = True
  elif block == 'right': sm['carState'].rightBlinker = True
  elif block == 'fault': sm['carState'].steerFaultTemporary = True
  elif block == 'speed': sm['carState'].vEgo = 4.
  elif block == 'nan': data['lane_lines'][0,1,0,0] = np.nan
  elif block == 'missing': del data['lane_lines_stds']
  elif block == 'shape': data['lane_lines'] = np.zeros((1,4,32,2))
  prepare(bridge, source, data, sm, 61)
  assert bridge(0.) == 0 and bridge.controller.curvature == 0
  assert bridge.controller.reason == reason
  assert bridge.controller.center_frames == 0 and bridge.controller.preferred_offset == 0


def test_timestamp_and_model_change_reset():
  params, sm, data = Parameters(), Streams(), output(center=.5)
  bridge, first = BlendfulRunner(params, ''), model('tinygrad', 'one')
  for tick in range(1,60):
    prepare(bridge, first, data, sm, tick); bridge(0.)
  assert bridge.controller.curvature
  prepare(bridge, model('tinygrad', 'two'), data, sm, 61)
  assert bridge(0.) == 0 and bridge.controller.center_frames <= 1
  for eof, now in [(0,4_200_000_000), (4_000_000_000,4_300_000_000), (5_000_000_000,4_200_000_000)]:
    bridge.prepare(bridge._model,data,sm,log.Desire.none,log.LaneChangeState.off,True,eof,now_ns=now)
    assert bridge(0.) == 0 and bridge.controller.reason == 'inputStale'
  prepare(bridge, bridge._model, data, sm, 70)
  bridge(0.)
  assert bridge.controller.reason != 'inputStale'  # Bad future timestamps do not poison recovery.


def test_desire_lane_change_and_unsupported_contract():
  bridge, source, sm, data = BlendfulRunner(Parameters(), ''), model(), Streams(), output()
  for desire, change in [(log.Desire.laneChangeLeft,log.LaneChangeState.off), (log.Desire.none,log.LaneChangeState.laneChangeStarting)]:
    bridge.prepare(source,data,sm,desire,change,True,1_000_000_000,now_ns=1_050_000_000)
    assert bridge(0.) == 0 and bridge.controller.reason == 'inactive'
  source = SimpleNamespace(blendful_contract=BlendfulContract(False,'axisContract'),blendful_key='other')
  prepare(bridge,source,data,sm)
  assert bridge(0.) == 0 and bridge.controller.reason == 'inputInvalid'
  assert not cached_support(bridge.params,'other').supported


def test_cache_failure_does_not_kill_action_path():
  params = Parameters()
  def fail(*args): raise OSError('disk full')
  params.put = fail
  bridge, sm, data, source = BlendfulRunner(params,''), Streams(), output(), model()
  prepare(bridge,source,data,sm)
  assert bridge(0.) == 0
  for malformed in [None, [], {'revision':CONTRACT_REVISION,'models':[]}]:
    params.values[SUPPORT_PARAM] = malformed
    assert not cached_support(params,source.blendful_key).supported


def test_exact_scarab_artifact_metadata_layout():
  # Required slices from the tracked ONNX SHA256 586696c9...; not a model-name gate.
  slices = {'lane_lines':slice(0,528), 'lane_lines_prob':slice(528,536), 'plan':slice(917,1907)}
  assert verify_parser_contract(StockParser,slices,StockConstants).supported


def complete_output(parser):
  sizes = {'lane_lines':528, 'lane_lines_prob':8, 'road_edges':264, 'meta':55, 'desire_pred':32,
           'pose':12, 'wide_from_device_euler':6, 'road_transform':12, 'plan':990, 'lead':144,
           'lead_prob':3, 'desire_state':8, 'action':4}
  data = parser().parse_outputs({k:np.zeros((1,n),dtype=np.float32) for k,n in sizes.items()})
  data.update(output(center=.5))
  return data


@pytest.mark.parametrize('runner', ['stock','tinygrad'])
def test_correction_reaches_final_published_actions(runner):
  from openpilot.selfdrive.modeld.fill_model_msg import fill_model_msg as stock_fill, fill_driving_model_data, PublishState
  from openpilot.sunnypilot.modeld_v2.fill_model_msg import fill_model_msg as custom_fill, PublishState as CustomPublishState
  from openpilot.sunnypilot.modeld_v2.constants import Meta
  data = complete_output(StockParser if runner == 'stock' else Parser)
  bridge, source, sm = BlendfulRunner(Parameters(),''), model(runner), Streams()
  previous = log.ModelDataV2.Action()
  state = SimpleNamespace(constants=ModelConstants, PLANPLUS_CONTROL=1., LONG_SMOOTH_SECONDS=.3,
                          LAT_SMOOTH_SECONDS=.1, MIN_LAT_CONTROL_SPEED=.3, generation=10, mlsim=False)
  fn = stock_action if runner == 'stock' else partial(ModelState.get_action_from_model,state)
  for tick in range(1,101):
    prepare(bridge,source,data,sm,tick)
    action = fn(data,previous,.3,.5,20.,blendful=bridge)
  assert action.desiredCurvature > 0
  assert action.desiredAcceleration == fn(data,previous,.3,.5,20.).desiredAcceleration
  mv, driving, extra = (messaging.new_message(s) for s in ['modelV2','drivingModelData','modelDataV2SP'])
  if runner == 'stock':
    stock_fill(mv,data,action,PublishState(),1,1,1,0.,6_000_000_000,.02,True)
    fill_driving_model_data(driving,mv)
  else:
    custom_fill(driving,mv,data,action,CustomPublishState(),1,1,1,0.,6_000_000_000,.02,True,Meta)
  bridge.fill(extra.modelDataV2SP)
  for event, service in [(mv,'modelV2'),(driving,'drivingModelData')]:
    with log.Event.from_bytes(event.to_bytes()) as decoded:
      assert action_values(getattr(decoded,service).action) == action_values(action)
  assert extra.modelDataV2SP.blendfulCurvature > 0
  # The legacy diagnostic delta is BEFORE this runner's smoothing, not a new final-action field.
  assert extra.modelDataV2SP.modelCurvature == 0


def test_preference_toggles_camera_sync_and_invalid_values(monkeypatch):
  params, sm, source, data = Parameters(), Streams(), model(), output()
  bridge=BlendfulRunner(params,'')
  monkeypatch.setattr('openpilot.sunnypilot.modeld_v2.blendful_runner.time.monotonic',lambda:10.)
  bridge._read_at=0.
  params.values['BlendfulLanePreferenceStep']=-10
  bridge.refresh(60)
  assert bridge.controller.preference == -10
  for tick in range(1,80):
    prepare(bridge,source,data,sm,tick);bridge(0.)
  assert bridge.controller.curvature < 0
  prepare(bridge,source,data,sm,81,frames_synced=False)
  assert bridge(0.)==0 and bridge.controller.reason=='inputInvalid'
  params.values['Blendful']=False
  bridge.refresh(120);prepare(bridge,source,data,sm,82)
  assert bridge(0.)==0 and bridge.controller.reason=='disabled'
  params.values['Blendful']=True
  params.values['BlendfulLanePreferenceStep']=10
  bridge._read_at=0;bridge.refresh(180)
  for tick in range(83,163):
    prepare(bridge,source,data,sm,tick);bridge(0.)
  assert bridge.controller.curvature > 0
  for tick, value in enumerate([np.nan,np.inf], 164):
    sm['carState'].vEgo=value
    prepare(bridge,source,data,sm,tick)
    assert bridge(0.)==0 and bridge.controller.reason=='inputInvalid'


@pytest.mark.parametrize('failure', [float('nan'),float('inf'),ValueError('bad fit')])
def test_bad_correction_does_not_replace_the_original_action(failure):
  bridge, source, sm, data = BlendfulRunner(Parameters(),''), model(), Streams(), output()
  prepare(bridge,source,data,sm)
  def bad(*args):
    if isinstance(failure,Exception): raise failure
    return failure
  bridge.controller.update=bad
  previous=log.ModelDataV2.Action()
  before=stock_action(data,previous,.3,.5,20.)
  after=stock_action(data,previous,.3,.5,20.,blendful=bridge)
  assert action_values(before)==action_values(after)
  assert bridge.controller.curvature==0 and bridge.controller.reason=='inputInvalid'


@pytest.mark.parametrize('key', ['action','desired_curvature'])
def test_invalid_action_head_blocks_correction(key):
  bridge, source, sm, data = BlendfulRunner(Parameters(),''), model(), Streams(), output()
  data[key] = np.array([[np.nan]],dtype=np.float32)
  prepare(bridge,source,data,sm)
  assert bridge(0.) == 0 and bridge.controller.reason == 'inputInvalid'


def test_actual_submaster_20hz_conflation_keeps_frequency_guard():
  sm = messaging.SubMaster(['carState','carControl','extrinsicsCalibration'],frequency=20)
  bridge, source, data = BlendfulRunner(Parameters(),''), model(), output(center=.5)
  for tick in range(150):
    now=1_000_000_000+tick*50_000_000
    cs=messaging.new_message('carState');cs.carState.canValid=True;cs.carState.vEgo=20.
    cc=messaging.new_message('carControl');cc.carControl.latActive=True
    events=[cs,cc]
    if tick%5 == 0:
      calib=messaging.new_message('extrinsicsCalibration')
      calib.extrinsicsCalibration.calStatus=log.ExtrinsicsCalibration.Status.calibrated
      events.append(calib)
    for event in events:event.valid=True;event.logMonoTime=now
    sm.update_msgs(now/1e9,events)
    bridge.prepare(source,data,sm,log.Desire.none,log.LaneChangeState.off,True,now-30_000_000,now_ns=now)
    bridge(0.)
  assert sm.all_freq_ok()
  assert bridge.controller.reason=='correcting' and bridge.controller.curvature > 0
  # Missing controls still expires; frequency guarding was configured, not bypassed.
  sm.update_msgs(20.,[])
  bridge.prepare(source,data,sm,log.Desire.none,log.LaneChangeState.off,True,19_970_000_000,now_ns=20_000_000_000)
  assert bridge(0.)==0 and bridge.controller.reason=='inputStale'


@pytest.mark.parametrize('keys', [('offPolicy','onPolicy'),('onPolicy','offPolicy')])
def test_multi_policy_support_matches_existing_runtime_selection(keys):
  from openpilot.sunnypilot.modeld_v2.blendful_runner import effective_output_slices
  vision = {k:v for k,v in SLICES.items() if k != 'plan'}
  on, off = {'plan':SLICES['plan']}, {'plan':slice(0,2)}
  policies = [on if name=='onPolicy' else off for name in keys]
  merged = effective_output_slices(vision,policies,list(keys))
  assert merged['plan'] == on['plan']
  assert verify_parser_contract(Parser,merged,ModelConstants).supported


def test_repeated_bad_frames_have_bounded_error_logs(monkeypatch):
  messages=[]
  monkeypatch.setattr('openpilot.sunnypilot.modeld_v2.blendful_runner.cloudlog.warning',lambda *args:messages.append(args))
  bridge,source,sm,data=BlendfulRunner(Parameters(),''),model(),Streams(),output()
  for tick in range(1,21):
    data['lane_lines'][0,1,0,0] = np.nan if tick%2 else -1.75
    prepare(bridge,source,data,sm,tick);bridge(0.)
  assert len(messages)==1


def test_support_requires_actual_output_and_can_recover_while_off():
  params=Parameters(False)
  bridge,source,sm,data=BlendfulRunner(params,''),model(),Streams(),output()
  del data['lane_lines_stds']
  prepare(bridge,source,data,sm,1)
  assert not cached_support(params,source.blendful_key).supported
  prepare(bridge,source,data,sm,2)
  assert params.writes==1
  prepare(bridge,source,output(),sm,3)
  assert cached_support(params,source.blendful_key).supported and params.writes==2
  assert bridge(0.)==0 and bridge.controller.reason=='disabled'


def test_older_native_registry_keeps_ui_unavailable_without_crashing():
  from openpilot.common.params import UnknownKeyName
  params=Parameters()
  def missing(key, **kwargs):raise UnknownKeyName(key)
  params.get=missing
  result=cached_support(params,model_key('stock',False))
  assert not result.supported and result.detail=='cacheUnavailable'
