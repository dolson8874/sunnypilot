"""Explicit typed-message adapter for pre-existing envelope regression vectors."""
from openpilot.cereal import custom
from openpilot.selfdrive.car.landrover.warning_audio import ROUTE
from openpilot.selfdrive.car.landrover.warning_audio_transport import publish_audio_state


class LiveAudio(dict):
  def __init__(self, values, now, *, valid=True, stamp=None):
    state = custom.CarStateSP.new_message()
    try:
      publish_audio_state(state, dict.get(values, ROUTE) if isinstance(values, dict) else values.get(ROUTE), now)
    except Exception:
      valid = False
    super().__init__(carStateSP=state.as_reader())
    self.logMonoTime = {'carStateSP': now if stamp is None else stamp}
    self.valid = valid
    self.frame = 100

  def all_checks(self, _):
    return self.valid
