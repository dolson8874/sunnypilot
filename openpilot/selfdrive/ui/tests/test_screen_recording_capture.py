"""The CPU UI capture boundary must remain optional and bounded."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from openpilot.system.ui.lib import application


def make_app(monkeypatch):
  app = object.__new__(application.GuiApplication)
  app._slow_captures, app._target_fps = 0, 20
  app._live_recorder = SimpleNamespace(accepting_frames=True, capture_due=Mock(return_value=True),
                                      width=2, height=2, submit=Mock(), fail=Mock())
  framebuffer = np.arange(4 * 4 * 4, dtype=np.uint8).reshape(4, 4, 4)
  screen = Mock(return_value=framebuffer)
  monkeypatch.setattr(application.rl.cpu, 'screen', screen)
  return app, screen, framebuffer


@pytest.mark.parametrize('state', ('absent', 'inactive', 'not_due'))
def test_json_only_or_inactive_capture_never_reads_the_framebuffer(monkeypatch, state):
  app, screen, _ = make_app(monkeypatch)
  if state == 'absent':
    app._live_recorder = None
  elif state == 'inactive':
    app._live_recorder.accepting_frames = False
  else:
    app._live_recorder.capture_due.return_value = False
  app._capture_screen_recording()
  screen.assert_not_called()


def test_requested_video_retains_bottom_up_rgba_contract_after_downsampling(monkeypatch):
  app, screen, framebuffer = make_app(monkeypatch)
  app._capture_screen_recording()
  screen.assert_called_once_with()
  stamp, pixels = app._live_recorder.submit.call_args.args
  assert stamp > 0
  assert pixels == framebuffer[::2, ::2].tobytes()
  app._live_recorder.fail.assert_not_called()


def test_capture_failure_is_reported_without_propagating_into_ui(monkeypatch):
  app, screen, _ = make_app(monkeypatch)
  screen.side_effect = RuntimeError('injected framebuffer failure')
  app._capture_screen_recording()
  app._live_recorder.submit.assert_not_called()
  app._live_recorder.fail.assert_called_once_with('UI recording capture failed')
