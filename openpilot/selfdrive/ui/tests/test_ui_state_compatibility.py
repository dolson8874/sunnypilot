from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.ui_state import UIState
from openpilot.selfdrive.ui.sunnypilot.onroad import stock_cruise_gap


def test_overlay_trip_boundary_tracks_upstream_ui_state(monkeypatch):
  state = object.__new__(UIState)
  state._started_frame = 10
  state.CP = None
  state.has_longitudinal_control = False

  class Streams(dict):
    pass

  state.sm = Streams(carStateSP=SimpleNamespace(stockCruiseGap=3))
  state.sm.alive = {'carStateSP': True}
  state.sm.valid = {'carStateSP': True}
  state.sm.recv_frame = {'carStateSP': 10}
  monkeypatch.setattr(stock_cruise_gap, 'ui_state', state)
  assert state.started_frame == 10
  # Vehicle overlays accept the transition frame; upstream's method stays strict.
  assert stock_cruise_gap.stock_cruise_gap() == 3
  assert not state.received_since_started('carStateSP')
  state.sm.recv_frame['carStateSP'] = 11
  assert state.received_since_started('carStateSP')
  state._started_frame = 12
  assert state.started_frame == 12
  assert stock_cruise_gap.stock_cruise_gap() == 0
  assert not state.received_since_started('carStateSP')
  with pytest.raises(AttributeError):
    state.started_frame = 0
