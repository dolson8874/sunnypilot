"""Land Rover UI recording migration; marker journals are independent."""
from openpilot.system.ui.sunnypilot.lib.screen_recorder import RecordingMode


def explicit_recording_mode(params):
  mode = RecordingMode.parse(params.get('UIRecordingMode', return_default=True))
  if mode == RecordingMode.MARKERS:
    # Retire the legacy automatic default. Keep an explicit manual ON choice.
    params.put('UIRecordingMode', RecordingMode.OFF.value, block=True)
    return RecordingMode.OFF
  return mode
