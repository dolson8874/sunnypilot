from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode


def recording_requested(mode, *, supported, onroad):
  return supported and RecordingMode.parse(mode) == RecordingMode.ON
