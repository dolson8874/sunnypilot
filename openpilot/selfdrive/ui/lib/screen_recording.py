from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode


def recording_requested(mode, *, supported, onroad, markers_enabled, marker_vehicle):
  if not supported:
    return False
  mode = RecordingMode.parse(mode)
  return mode == RecordingMode.ON or (mode == RecordingMode.MARKERS and onroad and markers_enabled and marker_vehicle)
