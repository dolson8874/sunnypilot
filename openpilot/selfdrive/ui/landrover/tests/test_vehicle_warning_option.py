from opendbc.car.landrover.values import CAR
from opendbc.car.structs import car
from openpilot.selfdrive.car.landrover.warning_audio import ENABLED
from openpilot.selfdrive.ui.landrover.settings import LandRoverLayout
from openpilot.selfdrive.ui.landrover.tests.test_vehicle_settings import context as context, stored


def test_default_option_visible_only_for_defender_and_does_not_write_when_viewed(context):
  params, state = context
  before = stored(params)
  panel = LandRoverLayout()
  row = next(item for key, item in panel._bindings if key == ENABLED)
  assert not row.is_visible
  assert row.action_item.get_state() is True
  assert stored(params) == before
  state.CP = car.CarParams(brand='landrover', carFingerprint=CAR.LANDROVER_DEFENDER_2023)
  assert row.is_visible
  state.CP = car.CarParams(brand='landrover', carFingerprint=CAR.RANGEROVER_VOGUE_2017)
  assert not row.is_visible
  params.put_bool(ENABLED, False, block=True)
  panel._refresh_at = 0
  panel._update_state()
  assert row.action_item.get_state() is False
  assert params.get(ENABLED) is False


def test_stock_acc_option_has_its_own_persistent_param_and_defender_visibility(context):
  from openpilot.selfdrive.ui.landrover.stock_acc import DISPLAY_PARAM
  params, state = context
  panel = LandRoverLayout()
  row = next(item for key, item in panel._bindings if key == DISPLAY_PARAM)
  assert row.action_item.get_state() is True and params.get(DISPLAY_PARAM) is None
  state.CP = car.CarParams(brand='landrover', carFingerprint=CAR.LANDROVER_DEFENDER_2023)
  assert row.is_visible
  params.put_bool(DISPLAY_PARAM, False, block=True)
  panel._refresh_at = 0
  panel._update_state()
  assert row.action_item.get_state() is False
  state.CP = car.CarParams(brand='landrover', carFingerprint=CAR.RANGEROVER_VOGUE_2017)
  assert not row.is_visible
