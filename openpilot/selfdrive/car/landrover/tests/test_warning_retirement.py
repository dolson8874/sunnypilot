"""Production retirement of old Params/starts, preserving normal HUD output."""
import pytest

from opendbc.car import structs
from opendbc.car.landrover.interface import CarInterface
from opendbc.car.landrover.warning_test_modes import BUILD6, BUILD10_TRIAL, Mode, PENDING_MODES
from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW, setup
from openpilot.selfdrive.car.landrover.warning_test import WarningTestBridge, REQUEST, SEQUENCE, MENU_TIME, STATUS
from openpilot.selfdrive.ui.landrover.warning_test import WarningTestMenu


@pytest.mark.parametrize('firmware', [BUILD6, BUILD10_TRIAL])
@pytest.mark.parametrize('mode', list(Mode))
def test_fresh_old_request_and_heartbeat_cannot_execute_or_rearm(mode, firmware):
  cp, cs, sm, params, _ = setup()
  bridge = WarningTestBridge(params, now_ns=NOW)
  bridge.observe([(NOW, [(0x1fa, bytes((0x2f, *firmware[:3])) + firmware[3].to_bytes(4, 'little'), 1)])], NOW)
  old = dict(action='start', issuedNs=NOW + 1, request=7, controllerStartNs=NOW,
             mode=mode.value, firmwareIdentity=list(firmware))
  params[REQUEST], params[SEQUENCE], params[MENU_TIME] = old, 7, NOW + 1
  for t in (NOW + 1, NOW + 2, NOW + 1_000_000_001):
    assert bridge.update(cp, cs, sm, t) is None
    assert bridge.request.deadline is None and params[STATUS]['retired'] is True
    assert not params[STATUS]['supportedModes'] and not params[STATUS]['active']
  assert params[REQUEST] == old and params[SEQUENCE] == 7  # Not migrated to a new command.


def test_new_menu_has_current_and_pending_probes_without_legacy_param_io():
  _, _, _, params, _ = setup()
  params[REQUEST] = {'malformed': True}
  before = dict(params)
  menu = WarningTestMenu(params, clock=lambda: NOW)
  menu.show()
  assert tuple(dict(menu.choices())) == (*PENDING_MODES, menu.C1_BOTH, menu.C1_HANDS, menu.COORDINATE, menu.SWEEP, menu.ADAS)
  for mode in Mode:
    assert menu.select(mode) == (mode in PENDING_MODES)
    assert not menu.enabled() and not menu.mode_available()
    menu.click()
  for mode in (menu.C1_BOTH,menu.C1_HANDS,menu.COORDINATE):
    assert menu.select(mode) and not menu.enabled() and not menu.mode_available()
    menu.click()
  menu.hide()
  assert all(params.get(k) == v for k, v in before.items())
  assert not menu.enabled()


def test_retired_bridge_never_reads_executable_params_and_status_failure_cannot_escape():
  cp, cs, sm, params, _ = setup()
  def forbidden_get(*args, **kwargs):
    assert args[0] not in (REQUEST, SEQUENCE, MENU_TIME), 'Retired command Params must not be read'
    return False if args[0] == 'IsOffroad' else None
  params.get = forbidden_get
  bridge = WarningTestBridge(params, now_ns=NOW)
  assert bridge.update(cp, cs, sm, NOW) is None
  params.put = lambda *args, **kwargs: -1
  assert bridge.update(cp, cs, sm, NOW + 2_000_000_000) is None
  assert bridge.request.deadline is None


def test_controller_normal_steering_and_hud_match_baseline_and_legacy_fields_are_idle():
  cp, cs, sm, params, _ = setup()
  bridge = WarningTestBridge(params, now_ns=NOW)
  ci = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, cp.carFingerprint))
  baseline = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, cp.carFingerprint))
  ci.CS.out = baseline.CS.out = cs.as_reader()
  for n in range(12):
    now = NOW + n * 10_000_000
    params[REQUEST] = dict(action='start', request=n, mode=Mode.HANDS_FULL.value)
    ci.CC.set_warning_test(bridge.update(cp, cs, sm, now), now)
    _, actual = ci.apply(sm['carControl'].as_reader(), structs.CarControlSP(), now)
    _, original = baseline.apply(sm['carControl'].as_reader(), structs.CarControlSP(), now)
    assert actual == original
    for address, data, _ in actual:
      if address == 0x1f9:
        assert data[2] == data[4] == 0
