"""Local RPC/storage checks only: no account, websocket, USB or firmware writes."""
import base64
from contextlib import contextmanager
import gzip
import json
import time
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from opendbc.car.landrover.values import CAR
from openpilot.cereal import custom, messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.modeld_v2.blendful_runner import CONTRACT_REVISION, SUPPORT_PARAM, model_key
from openpilot.sunnypilot.modeld_v2.constants import PREFERENCE_PARAM, read_lane_preference
from openpilot.sunnypilot.sunnylink.athena import sunnylinkd
from openpilot.sunnypilot.sunnylink import capabilities, settings_policy as policy


def encode(value, compressed=False):
  value = str(value).encode()
  return base64.b64encode(gzip.compress(value) if compressed else value).decode()


@pytest.fixture
def context(monkeypatch):
  with OpenpilotPrefix():
    params = Params()
    monkeypatch.setattr(sunnylinkd, 'params', params)
    monkeypatch.setattr(capabilities, 'HARDWARE', SimpleNamespace(get_device_type=lambda: 'tici'))
    sm = messaging.SubMaster(['deviceState','carState','carControl','selfdriveState','selfdriveStateSP','modelV2'], frequency=10)
    messages = []
    for service in sm.services:
      msg = messaging.new_message(service, valid=True)
      if service == 'deviceState':
        msg.deviceState.started = False
      if service == 'carState':
        msg.carState.canValid = True
        msg.carState.standstill = True
      messages.append(msg.as_reader())
    sm.update_msgs(time.monotonic(), messages)
    CP = car.CarParams(brand='landrover', carFingerprint=CAR.LANDROVER_DEFENDER_2023)
    params.put('CarParamsPersistent', CP.to_bytes(), block=True)
    params.put('CarPlatformBundle', {'brand':'landrover','platform':CAR.LANDROVER_DEFENDER_2023}, block=True)
    params.put_bool('IsOffroad', True, block=True)
    params.put('ModelRunnerTypeCache', int(custom.ModelManagerSP.Runner.stock), block=True)
    params.put_bool('Blendful', True, block=True)
    params.put_bool('FlexrayLoggingEnabled', True, block=True)
    params.put(SUPPORT_PARAM, {'revision':CONTRACT_REVISION,'models':{model_key('stock',False):{'supported':True,'detail':'compatible'}}}, block=True)

    @contextmanager
    def current():
      yield sm

    monkeypatch.setattr(sunnylinkd, 'settings_context', current)
    yield params, sm


def test_generated_items_and_effective_legacy_value(context):
  params, sm = context
  assert policy.definitions().keys() == policy.REMOTE_KEYS
  assert params.get(PREFERENCE_PARAM) is None
  params.put('DefenderLanePreferenceStep', -3, block=True)
  response = sunnylinkd.getParams([PREFERENCE_PARAM])
  assert base64.b64decode(response[PREFERENCE_PARAM]) == b'-3'
  assert read_lane_preference(params, CAR.LANDROVER_DEFENDER_2023) == -3
  assert params.get(PREFERENCE_PARAM) is None  # Reading never migrates/resets stored settings.
  schema = json.loads(gzip.decompress(base64.b64decode(sunnylinkd.getParamsMetadata())))
  assert schema['capabilities']['blendful_supported']
  assert schema['capabilities']['flexray_logging_supported']
  assert {item['key'] for item in schema['vehicle_settings']['landrover']['items']} == policy.REMOTE_KEYS - {'Blendful',PREFERENCE_PARAM}
  assert 'custom_model_active' not in json.dumps(policy.definitions()['Blendful'])


@pytest.mark.parametrize('compressed', [False, True])
@pytest.mark.parametrize('level', [-10,0,10])
def test_rpc_writes_exact_preference_levels(context, level, compressed):
  params, _ = context
  sunnylinkd.saveParams({PREFERENCE_PARAM:encode(level,compressed)},compressed)
  assert params.get(PREFERENCE_PARAM) == level
  assert read_lane_preference(params, CAR.LANDROVER_DEFENDER_2023) == level


@pytest.mark.parametrize('value', [-11,11,'1.5','nan','1e1','+2','01','-0','true'])
def test_invalid_level_is_not_coerced_or_saved(context, value):
  params, _ = context
  sunnylinkd.saveParams({PREFERENCE_PARAM:encode(value)})
  assert params.get(PREFERENCE_PARAM) is None


@pytest.mark.parametrize('key', sorted(policy.REMOTE_KEYS - {PREFERENCE_PARAM,'UIRecordingMode'}))
def test_invalid_boolean_rejected(context, key):
  params, _ = context
  before = params.get(key)
  sunnylinkd.saveParams({key:encode('garbage')})
  assert params.get(key) == before


@pytest.mark.parametrize('key', ['DefenderVehicleTrialRequest','DefenderVehicleTrialStatus','DefenderVehicleTrialMenuTime','DefenderWarningRuntimeToken','DefenderByteSweepRequest','DefenderByteSweepToken',
                                  'DefenderFpgaFirmwareRelease','BlendfulModelSupport','ModelRunnerTypeCache','DefenderLkasIndependent','RR2017Mads',
                                  'DoReboot','DoShutdown','DoUninstall','IsOffroad','CarParamsPersistent'])
def test_rpc_cannot_forge_support_or_invoke_device_actions(context, key):
  params, _ = context
  before = params.get(key)
  sunnylinkd.saveParams({key:encode('1')})
  assert params.get(key) == before


def test_drops_stale_queued_state_and_unknown_model(context):
  params, sm = context
  sm.logMonoTime['deviceState'] -= 5_000_000_000
  sunnylinkd.saveParams({'DefenderLeadMarkers':encode(True)})
  assert params.get('DefenderLeadMarkers') is None
  sm.logMonoTime['deviceState'] += 5_000_000_000
  params.remove(SUPPORT_PARAM)
  # Unknown versions stay pending even if an old onroad result was present.
  params.put('ModelRunnerTypeCache', int(custom.ModelManagerSP.Runner.tinygrad), block=True)
  params.put('ModelManager_ActiveBundle', {'ref':'unreviewed'}, block=True)
  sunnylinkd.saveParams({'Blendful':encode(False),PREFERENCE_PARAM:encode(2)})
  assert params.get_bool('Blendful') and params.get(PREFERENCE_PARAM) is None


@pytest.mark.parametrize('device,platform,allowed', [('tici',CAR.LANDROVER_DEFENDER_2023,True),
                                                   ('mici',CAR.LANDROVER_DEFENDER_2023,False),
                                                   ('tici',CAR.RANGEROVER_VOGUE_2017,False),('tici','TOYOTA',False)])
def test_feature_and_vehicle_gates(context, monkeypatch, device, platform, allowed):
  params, _ = context
  monkeypatch.setattr(capabilities, 'HARDWARE', SimpleNamespace(get_device_type=lambda:device))
  params.put('CarPlatformBundle', {'brand':'landrover','platform':platform}, block=True)
  sunnylinkd.saveParams({'DefenderLeadMarkers':encode(True)})
  assert params.get_bool('DefenderLeadMarkers') == allowed


def test_parent_dependencies_and_source5_offroad_gate(context):
  params, sm = context
  params.put_bool('FlexrayLoggingEnabled', False, block=True)
  sunnylinkd.saveParams({'FlexrayShowStatus':encode(True),'FlexraySkipSource5Recording':encode(True)})
  assert params.get('FlexrayShowStatus') is None and params.get('FlexraySkipSource5Recording') is None
  params.put_bool('FlexrayLoggingEnabled', True, block=True)
  sm.data['deviceState'] = SimpleNamespace(started=True,chestnutPresent=False)
  sunnylinkd.saveParams({'FlexraySkipSource5Recording':encode(True)})
  assert params.get('FlexraySkipSource5Recording') is None
  sunnylinkd.saveParams({'DefenderSurroundingRadarMarkers':encode(True)})
  assert params.get('DefenderSurroundingRadarMarkers') is None
  sunnylinkd.saveParams({'DefenderLeadMarkers':encode(True),'DefenderAllRadarSlots':encode(True)})
  sunnylinkd.saveParams({'DefenderSurroundingRadarMarkers':encode(True)})
  assert params.get_bool('DefenderAllRadarSlots') and params.get('DefenderSurroundingRadarMarkers') is None


def test_recording_mode_is_explicit_and_device_refresh_reads_it(context):
  params, _ = context
  sunnylinkd.saveParams({'UIRecordingMode':encode('markers')})
  assert params.get('UIRecordingMode') is None
  sunnylinkd.saveParams({'UIRecordingMode':encode('on')})
  from openpilot.selfdrive.ui.landrover.recording_mode import explicit_recording_mode
  assert explicit_recording_mode(params).value == 'on'
  sunnylinkd.saveParams({'UIRecordingMode':encode('off')})
  assert explicit_recording_mode(params).value == 'off'


@pytest.mark.parametrize('violation', ['press','blinker','lane_change','override','stale','warning','can'])
def test_onroad_preference_shared_with_device_guards(context, violation):
  params, sm = context
  sm.data['deviceState'] = SimpleNamespace(started=True,chestnutPresent=False)
  cs, cc = sm['carState'].as_builder(), sm['carControl'].as_builder()
  cs.standstill=False;cs.vEgo=20;cc.latActive=True
  sm.data['carState'],sm.data['carControl']=cs,cc
  if violation=='press':cs.steeringPressed=True
  elif violation=='blinker':cs.rightBlinker=True
  elif violation=='lane_change':
    model=sm['modelV2'].as_builder();model.meta.laneChangeState='laneChangeStarting';sm.data['modelV2']=model
  elif violation=='override':
    ss=sm['selfdriveState'].as_builder();ss.state='overriding';sm.data['selfdriveState']=ss
  elif violation=='stale':sm.recv_time['carControl']-=1
  elif violation=='warning':
    ss=sm['selfdriveState'].as_builder();ss.alertSize='full';sm.data['selfdriveState']=ss
  elif violation=='can':cs.canValid=False
  sunnylinkd.saveParams({PREFERENCE_PARAM:encode(2)})
  assert params.get(PREFERENCE_PARAM) is None


def test_onroad_active_preference_and_stationary_edit(context):
  params, sm = context
  sm.data['deviceState'] = SimpleNamespace(started=True,chestnutPresent=False)
  cs, cc = sm['carState'].as_builder(), sm['carControl'].as_builder()
  cs.standstill=False;cs.vEgo=20;cc.latActive=True
  sm.data['carState'],sm.data['carControl']=cs,cc
  sunnylinkd.saveParams({PREFERENCE_PARAM:encode(-2)})
  assert params.get(PREFERENCE_PARAM) == -2
  cs.standstill=True;cs.vEgo=0;cc.latActive=False
  sunnylinkd.saveParams({PREFERENCE_PARAM:encode(0)})
  assert params.get(PREFERENCE_PARAM) == 0


def test_invalid_and_oversized_compression(context):
  params, _ = context
  for value in ['!!!',base64.b64encode(b'not gzip').decode(),encode('1'*5000,True)]:
    sunnylinkd.saveParams({PREFERENCE_PARAM:value},True)
  assert params.get(PREFERENCE_PARAM) is None


def test_json_rpc_dispatch_validates_transport_and_rechecks_values(context):
  params, _ = context
  from openpilot.system.athena.rpc import handle, dumps_call
  request = {'params_to_update':{PREFERENCE_PARAM:encode(-4)},'compression':False}
  result = json.loads(handle(dumps_call('saveParams',request,1)))
  assert 'result' in result and params.get(PREFERENCE_PARAM) == -4
  request['params_to_update'][PREFERENCE_PARAM] = encode(50)
  handle(dumps_call('saveParams',request,2))
  assert params.get(PREFERENCE_PARAM) == -4
  request['compression'] = 'false'
  assert json.loads(handle(dumps_call('saveParams',request,3)))['error']['code'] == -32602


def test_branch_feature_contract_and_model_identity(context, monkeypatch):
  params, sm = context
  from openpilot.selfdrive.ui.landrover import features
  monkeypatch.setattr(features, 'FEATURES', features.MenuFeatures())
  sunnylinkd.saveParams({'DefenderLeadMarkers':encode(True),'FlexrayLoggingEnabled':encode(False)})
  assert params.get('DefenderLeadMarkers') is None and params.get_bool('FlexrayLoggingEnabled')
  params.put('ModelRunnerTypeCache',int(custom.ModelManagerSP.Runner.tinygrad),block=True)
  params.put('ModelManager_ActiveBundle', {'ref':'different-model'},block=True)
  assert not capabilities.generate_capabilities(params,sm=sm)['blendful_supported']
  sunnylinkd.saveParams({PREFERENCE_PARAM:encode(3)})
  assert params.get(PREFERENCE_PARAM) is None


def test_backup_value_conversion_keeps_the_same_bounds_without_reset(context):
  params, _ = context
  from openpilot.sunnypilot.sunnylink.utils import save_param_from_base64_encoded_string
  save_param_from_base64_encoded_string(PREFERENCE_PARAM,encode(-7))
  assert params.get(PREFERENCE_PARAM) == -7
  for key,value in [(PREFERENCE_PARAM,15),('UIRecordingMode','markers'),('DefenderLeadMarkers','invalid')]:
    before=params.get(key)
    with pytest.raises(ValueError):
      save_param_from_base64_encoded_string(key,encode(value))
    assert params.get(key)==before


def test_existing_rpc_with_native_local_messaging_context(context, monkeypatch):
  params, fixture_sm = context
  monkeypatch.setattr(policy,'_sm',None)
  monkeypatch.setattr(sunnylinkd,'settings_context',policy.settings_context)
  pm=messaging.PubMaster(fixture_sm.services)
  with policy.settings_context():
    pass  # Connect subscribers before publishing; initial state must fail closed.
  sunnylinkd.saveParams({PREFERENCE_PARAM:encode(4)})
  assert params.get(PREFERENCE_PARAM) is None
  for service in fixture_sm.services:
    msg=messaging.new_message(service,valid=True)
    setattr(msg,service,fixture_sm[service])
    pm.send(service,msg)
  metadata=json.loads(gzip.decompress(base64.b64decode(sunnylinkd.getParamsMetadata())))
  assert metadata['capabilities']['lane_preference_edit_allowed']
  sunnylinkd.saveParams({PREFERENCE_PARAM:encode(-8)})
  assert params.get(PREFERENCE_PARAM)==-8


def test_offroad_settings_use_review_registry_without_an_onroad_cache(context):
  params, sm = context
  params.remove(SUPPORT_PARAM)
  assert not sm['deviceState'].started
  sunnylinkd.saveParams({'Blendful': encode(True), PREFERENCE_PARAM: encode(-4)})
  assert params.get_bool('Blendful') and params.get(PREFERENCE_PARAM) == -4
  schema = json.loads(gzip.decompress(base64.b64decode(sunnylinkd.getParamsMetadata())))
  assert schema['capabilities']['blendful_supported']
  assert schema['capabilities']['blendful_support_status'] == 'supported'
  assert schema['capabilities']['blendful_support_reason'] == 'compatible'
  assert params.get(SUPPORT_PARAM) is None
  params.put('ModelRunnerTypeCache', int(custom.ModelManagerSP.Runner.tinygrad), block=True)
  params.put('ModelManager_ActiveBundle', {'ref':'future', 'runner':'tinygrad','minimumSelectorVersion':21}, block=True)
  schema = json.loads(gzip.decompress(base64.b64decode(sunnylinkd.getParamsMetadata())))
  assert not schema['capabilities']['blendful_supported']
  assert schema['capabilities']['blendful_support_status'] == 'pending'
  assert 'pending' in schema['capability_labels']['blendful_supported']
  sunnylinkd.saveParams({PREFERENCE_PARAM: encode(8)})
  assert params.get(PREFERENCE_PARAM) == -4 and params.get_bool('Blendful')


def test_retired_distance_menu_is_absent_and_remote_save_preserves_legacy_value(context):
  params,_=context
  params.put_bool('DefenderDistanceComparison',True,block=True)
  assert 'DefenderDistanceComparison' not in policy.definitions()
  assert 'DefenderDistanceComparison' in sunnylinkd.BLOCKED_PARAMS
  sunnylinkd.saveParams({'DefenderDistanceComparison':encode(False)})
  assert params.get_bool('DefenderDistanceComparison')


def test_rpc_cannot_change_even_a_valid_device_firmware_choice(context):
  params, _ = context
  params.put('DefenderFpgaFirmwareRelease', 'build4', block=True)
  sunnylinkd.saveParams({'DefenderFpgaFirmwareRelease': encode('build3')})
  assert params.get('DefenderFpgaFirmwareRelease') == 'build4'
