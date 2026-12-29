"""Compatibility entry point for existing C3 transition installations."""
import sys

try:
  from . import tici_agnos as policy
except ImportError:
  import tici_agnos as policy

if __name__ == '__main__':
  policy.main()
else:
  # Existing import/patch users share one policy, never a second implementation.
  sys.modules[__name__] = policy
