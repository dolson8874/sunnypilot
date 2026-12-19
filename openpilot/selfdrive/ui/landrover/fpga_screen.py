"""Keep a manually requested update/result visible without changing navigation."""


class UpdateScreenHold:
  def __init__(self, device):
    self.device = device
    self.previous = None
    self.active = False

  def update(self, requested):
    if not requested:
      if self.active and self.device.interactive_timeout_override[1] is self:
        self.device.set_override_interactive_timeout(self.previous[0], owner=self.previous[1])
      self.previous, self.active = None, False
      return
    if not self.active:
      self.previous = self.device.interactive_timeout_override
      self.active = True
    elif self.device.interactive_timeout_override[1] is not self:
      return  # Another screen took ownership; never steal or clear its override.
    # Refresh through the existing Device API, including its wakefulness timer.
    self.device.set_override_interactive_timeout(30, owner=self)
