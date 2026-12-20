"""Small cached presentation of the existing per-core deviceState report."""

CPU_MAX_AGE_NS = 2_000_000_000
MAX_CPU_CORES = 64


class CpuUsageSummary:
  def __init__(self):
    self.reset()

  def reset(self):
    self.stamp = None
    self.text = "CPU --/--"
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
    self.text = f"CPU {round(sum(cores) / len(cores))}/{max(cores)}"
    return self.text
