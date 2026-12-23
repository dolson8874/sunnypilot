"""Small cached presentation of the existing per-core deviceState report."""

CPU_MAX_AGE_NS = 2_000_000_000
MAX_CPU_CORES = 64
CPU_FONT_SIZE = 52
CPU_NUMBER_SIZE = 64
CPU_ROW_HEIGHT = CPU_NUMBER_SIZE + 16
CPU_TOP_OFFSET = 180
CPU_MAX_TEXT_WIDTH = 360


def cpu_summary_reservation(rect):
  """Above the right debug Rel Dist label; includes text and background padding."""
  width = min(CPU_MAX_TEXT_WIDTH + 32, rect.width)
  return (rect.x + rect.width - width, rect.y + CPU_TOP_OFFSET - 4, width, CPU_ROW_HEIGHT)


class CpuUsageSummary:
  def __init__(self):
    self.reset()

  def reset(self):
    self.stamp = None
    self.text = "CPU --"
    return self.text

  def update(self, values, stamp):
    if type(stamp) is not int or stamp <= 0:
      return self.reset()
    if self.stamp == stamp:
      return self.text
    if not 1 <= len(values) <= MAX_CPU_CORES:
      return self.reset()
    cores = tuple(values)
    if any(type(value) is not int or not 0 <= value <= 100 for value in cores):
      return self.reset()
    self.stamp = stamp
    # Maximum core in this report, not a historical peak or an averaging window.
    self.text = f"CPU {max(cores)}"
    return self.text
