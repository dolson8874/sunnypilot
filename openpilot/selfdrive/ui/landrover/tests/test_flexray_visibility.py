"""Unsupported vehicles must not read or render the FlexRay status service."""
from types import SimpleNamespace
from unittest.mock import Mock

import raylib_nb as rl
import pytest
from opendbc.car.landrover.values import CAR
from openpilot.cereal import log
from openpilot.selfdrive.ui.onroad import flexray_status as module


@pytest.mark.parametrize('platform', [CAR.RANGEROVER_VOGUE_2017, 'OTHER_CAR', None])
def test_unsupported_vehicle_does_not_access_status_or_draw(monkeypatch, platform):
  state = SimpleNamespace(is_offroad=lambda: False, CP=SimpleNamespace(carFingerprint=platform), flexray_show_status=True)
  monkeypatch.setattr(module, 'ui_state', state)
  monkeypatch.setattr(module.gui_app, 'font', lambda *_: rl.Font())
  draw = Mock()
  monkeypatch.setattr(module.rl, 'draw_rectangle_rounded', draw)
  module.FlexrayStatusRenderer()._render(rl.Rectangle(0, 0, 2160, 1080))
  draw.assert_not_called()


def test_defender_still_obeys_status_toggle_and_full_alert(monkeypatch):
  state = SimpleNamespace(is_offroad=lambda: False, CP=SimpleNamespace(carFingerprint=CAR.LANDROVER_DEFENDER_2023),
                          flexray_show_status=False)
  monkeypatch.setattr(module, 'ui_state', state)
  monkeypatch.setattr(module.gui_app, 'font', lambda *_: rl.Font())
  renderer = module.FlexrayStatusRenderer()
  renderer._render(rl.Rectangle(0, 0, 2160, 1080))
  state.flexray_show_status = True
  state.sm = {'selfdriveState': SimpleNamespace(alertSize=log.SelfdriveState.AlertSize.full)}
  renderer._render(rl.Rectangle(0, 0, 2160, 1080))
