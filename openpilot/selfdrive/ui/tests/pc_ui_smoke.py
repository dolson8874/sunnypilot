"""PC-only full UI smoke with explicit graphics settings and verified LFS assets.

Run under Xvfb with the branch's Python environment. Optional --asset-source is
an existing clone containing real assets. Nothing is downloaded or overwritten.
"""
import argparse
from functools import partial
import hashlib
import os
from pathlib import Path
import time
from unittest.mock import patch


class AssetResolver:
  def __init__(self, root, sources=(), *, object_path=None):
    self.root = Path(root).resolve()
    self.sources = tuple(Path(p).resolve() for p in sources)
    self.object_path = object_path
    self.resolved = {}

  def resolve(self, filename):
    import lfs
    path = Path(filename).resolve()
    if path in self.resolved:
      return self.resolved[path]
    if not path.is_file():
      raise RuntimeError(f'Missing UI asset: {path}')
    pointer = lfs.parse_pointer(path.read_bytes()) if path.stat().st_size <= 1024 else None
    if pointer is None:
      return str(path)
    oid, size = pointer
    relative = path.relative_to(self.root)
    candidates = [source / relative for source in self.sources]
    candidates.append((self.object_path or lfs.object_path)(oid))
    for candidate in candidates:
      if (candidate.is_file() and candidate.stat().st_size == size
          and hashlib.sha256(candidate.read_bytes()).hexdigest() == oid):
        self.resolved[path] = str(candidate)
        print(f'UI asset verified: {relative}', flush=True)
        return str(candidate)
    raise RuntimeError(f'UI asset is an unresolved LFS pointer: {relative}; prepare assets with lfs.py pull '
                       'in a test copy or supply --asset-source with matching content')


def _launch(proc, name, *, root, sources):
  import raylib_nb as rl
  from openpilot.system.manager.process import launcher
  resolver = AssetResolver(root, sources)
  load = rl.load_image
  with patch.object(rl, 'load_image', lambda path: load(resolver.resolve(path))):
    launcher(proc, name)


def smoke(duration, sources):
  from openpilot.common.hardware import COMMA_HARDWARE
  if COMMA_HARDWARE:
    raise RuntimeError('This startup fixture is for a PC, not a comma device')
  from openpilot.common.basedir import BASEDIR
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.cereal import messaging
  from openpilot.system.manager.process_config import managed_processes
  with OpenpilotPrefix():
    process = managed_processes['ui']
    original = process.launcher
    process.launcher = partial(_launch, root=BASEDIR, sources=sources)
    subscriber = messaging.SubMaster(['uiDebug'])
    frames = 0
    try:
      process.start()
      deadline = time.monotonic() + duration
      while time.monotonic() < deadline and process.proc.exitcode is None:
        subscriber.update(100)
        # ui.py's debug publisher does not set Event.valid. A fresh update on
        # this isolated prefix is the render-loop receipt, not a driving input.
        frames += bool(subscriber.updated['uiDebug'])
      code = process.proc.exitcode
      if code is not None or frames < 10:
        raise RuntimeError(f'UI startup/render failed: exit={code}, render_messages={frames}')
      print(f'UI_STARTUP_PASS render_messages={frames} duration_s={duration}; PC offroad only', flush=True)
      return frames
    finally:
      process.stop()
      process.launcher = original


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--asset-source', type=Path, action='append', default=[])
  parser.add_argument('--duration', type=float, default=4.)
  parser.add_argument('--backend', choices=('desktop', 'headless'), default='desktop')
  args = parser.parse_args()
  if not 2 <= args.duration <= 30:
    parser.error('--duration must be between 2 and 30 seconds')
  # Set before importing UI/raylib: avoid the PC monitor-probe window lifecycle.
  os.environ.update(SCALE='1', BIG='1', RAYLIB_BACKEND=args.backend,
                    LIBGL_ALWAYS_SOFTWARE='1', RECORD='0')
  smoke(args.duration, args.asset_source)


if __name__ == '__main__':
  main()
