"""Pair the real MCU formatter and host context joiner without USB access."""
from pathlib import Path
import os
import subprocess

import pytest

from panda.tests.board.test_can_irq_debug_replay import replay_binaries as replay_binaries

ROOT = Path(__file__).resolve().parents[4]


@pytest.fixture(scope='module')
def context_pair(tmp_path_factory, replay_binaries):
  root = tmp_path_factory.mktemp('irq-context')
  vector = root / 'pair.txt'
  vector.write_bytes(subprocess.check_output([str(replay_binaries['f4']), '11']))
  binary = root / 'test'
  build = subprocess.run([os.getenv('CXX', 'g++'), '-std=c++17', '-Wall', '-Wextra', '-Werror',
                          '-fsanitize=undefined', '-fno-sanitize-recover=undefined', '-I', str(ROOT), '-I', str(ROOT / 'openpilot'),
                          str(Path(__file__).with_suffix('.cc')), '-o', str(binary)], capture_output=True, text=True)
  assert build.returncode == 0, build.stderr
  return binary, vector


@pytest.mark.parametrize('case', range(5))
def test_same_observation_join_partial_duplicate_conflict_epoch_and_bounded_loss(context_pair, case):
  binary, vector = context_pair
  result = subprocess.run([str(binary), str(case), str(vector)], capture_output=True, text=True)
  assert result.returncode == 0, result.stderr
