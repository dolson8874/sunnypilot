"""Pair actual MCU text with the actual native parser/cache; no device access."""
from pathlib import Path
import os
import subprocess

import pytest

from panda.tests.board.test_can_irq_debug_replay import replay_binaries as replay_binaries

ROOT = Path(__file__).resolve().parents[4]


@pytest.fixture(scope='module')
def paired(tmp_path_factory, replay_binaries):
  root = tmp_path_factory.mktemp('irq-debug-pair')
  raw = subprocess.check_output([str(replay_binaries['f4']), '10'])
  vector = root / 'firmware.txt'
  vector.write_bytes(raw)
  binary = root / 'host'
  r = subprocess.run([os.getenv('CXX', 'g++'), '-std=c++17', '-Wall', '-Wextra', '-Werror',
                      '-fsanitize=undefined', '-fno-sanitize-recover=undefined', '-I', str(ROOT), '-I', str(ROOT / 'openpilot'),
                      str(Path(__file__).with_suffix('.cc')), '-o', str(binary)], capture_output=True, text=True)
  assert r.returncode == 0, r.stderr
  return binary, vector


@pytest.mark.parametrize('case', range(9))
def test_firmware_to_host_replay_provenance_invalid_duplicate_epoch_and_logging(paired, case):
  binary, vector = paired
  r = subprocess.run([str(binary), str(case), str(vector)], capture_output=True, text=True)
  assert r.returncode == 0, r.stderr
