"""Pending C1 probes must never alias build10 cleanup or legacy M70."""
import pytest

from opendbc.car.landrover.oem_warning_test import WarningTestRequest, CANCEL
from opendbc.car.landrover.warning_test_modes import (
  Mode, BUILD6, BUILD10_TRIAL, PENDING_MODES, operation_for_mode, supported_modes, wire_operations,
)
from openpilot.selfdrive.car.landrover.tests.test_warning_trials import setup_trial
from openpilot.selfdrive.car.landrover.tests.test_warning_test import NOW, step
from openpilot.selfdrive.car.landrover.warning_test import enqueue, REQUEST, SEQUENCE, STATUS
from openpilot.selfdrive.ui.landrover.warning_test import WarningTestMenu


@pytest.mark.parametrize('mode', PENDING_MODES)
@pytest.mark.parametrize('firmware', [BUILD6, BUILD10_TRIAL])
def test_visible_separate_probe_unavailable_in_ui_request_writer_and_reader(mode, firmware, tmp_path):
  cp, cs, sm, params, bridge = setup_trial(firmware)
  menu = WarningTestMenu(params, clock=lambda: NOW + 1, directory=tmp_path)
  menu.show()
  assert mode in dict(menu.choices()) and menu.select(mode)
  assert not menu.mode_available() and not menu.enabled()
  menu.click()
  assert REQUEST not in params and SEQUENCE not in params
  assert 'Waiting for current vehicle/Panda status' in menu.description()  # Old status is not successor evidence.
  with pytest.raises(ValueError, match='FPGA support'):
    enqueue(params, 'start', NOW + 1, controller_start=NOW, mode=mode, firmware=firmware, directory=tmp_path)
  params[REQUEST] = dict(action='start', issuedNs=NOW + 1, request=5, controllerStartNs=NOW,
                         mode=mode.value, firmwareIdentity=list(firmware))
  command = step(cp, cs, sm, params, bridge, NOW + 110_000_000)
  assert command.operation == CANCEL and not bridge.request.deadline
  assert mode.value not in params[STATUS]['supportedModes']


def test_existing_twelve_wire_values_are_fixed_not_enum_length():
  # Independent published twelve values; adding menu probes cannot widen wire.
  assert tuple(wire_operations().values()) == tuple(range(0x11, 0x1d))
  assert len(supported_modes(BUILD10_TRIAL)) == 12
  assert supported_modes(BUILD6) == (Mode.HANDS_DISPLAY,)
  for pending in PENDING_MODES:
    with pytest.raises(ValueError, match='not assigned'):
      operation_for_mode(pending)
    r = WarningTestRequest()
    assert not r.start(10, supported=True, allowed=True, mode=pending)
    assert r.command(11, supported=True, allowed=True).operation == CANCEL
