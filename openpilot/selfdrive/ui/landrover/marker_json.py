"""Bounded worker-side scalar conversion, without changing received observations."""
import math

import numpy as np

JSON_VALUE_REVISION = 1
MAX_DEPTH = 32
MAX_NODES = 65536


class JsonValueError(ValueError):
  def __init__(self, path, reason):
    self.path, self.reason = path[:192], reason[:96]
    super().__init__(f'{self.path}: {self.reason}')


def json_ready(value, *, path='$'):
  """Copy bounded containers; preserve numeric types and unknown nonfinite values.

  Arrays, arbitrary objects and deep/cyclic input are rejected. Never expand an
  array or stringify an unknown value to conceal a broken record.
  """
  remaining = MAX_NODES
  fields = []

  def fail(reason, *, key=False):
    # Build diagnostic strings only on failure, not for every numeric leaf of
    # every 40-slot record. The path stack is bounded by MAX_DEPTH.
    at = path+''.join(f'[{name}]' if index else '.'+str(name)[:48] for name, index in fields)
    raise JsonValueError(at+('.<key>' if key else ''), reason)

  def clean(v, depth):
    nonlocal remaining
    remaining -= 1
    if remaining < 0 or depth > MAX_DEPTH:
      fail('JSON node/depth limit exceeded')
    t = type(v)
    if v is None or t in (bool, int, str):
      return v
    if t is float:
      return v if math.isfinite(v) else None
    if isinstance(v, np.bool_):
      return bool(v)
    if isinstance(v, np.integer):
      return int(v)
    if isinstance(v, np.floating) and v.dtype.itemsize <= 8:
      number = float(v)
      return number if math.isfinite(number) else None
    if isinstance(v, dict):
      result = {}
      for key, item in v.items():
        if key is not None and type(key) not in (str, int, bool, float):
          fail('Unsupported JSON key type', key=True)
        if type(key) is float and not math.isfinite(key):
          fail('Nonfinite JSON key', key=True)
        fields.append((key, False))
        result[key] = clean(item, depth+1)
        fields.pop()
      return result
    if isinstance(v, (tuple, list)):
      result = []
      for index, item in enumerate(v):
        fields.append((index, True))
        result.append(clean(item, depth+1))
        fields.pop()
      return result
    fail('Unsupported JSON value type '+t.__name__)

  return clean(value, 0)
