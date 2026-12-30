"""Bounded debug retention and real snapshot monitor; no Panda/USB connection."""
from pathlib import Path
import os
import re
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[4]


@pytest.fixture(scope="module")
def native(tmp_path_factory):
  binary = tmp_path_factory.mktemp("irq-capture-gaps") / "test"
  result = subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                           "-fsanitize=undefined", "-fno-sanitize-recover=undefined", "-I", str(ROOT),
                           "-I", str(ROOT / "openpilot"), str(Path(__file__).with_suffix(".cc")), "-o", str(binary)],
                          text=True, capture_output=True)
  assert result.returncode == 0, result.stderr
  return binary


@pytest.mark.parametrize("case", range(17))
def test_initial_output_late_fault_epoch_and_bounded_recovery(native, case):
  run = subprocess.run([str(native), str(case)], text=True, capture_output=True)
  assert run.returncode == 0, run.stderr


def test_host_irq_map_matches_the_actual_f4_cmsis_and_driver():
  cmsis = (ROOT / "panda/board/stm32f4/inc/stm32f413xx.h").read_text()
  actual = [int(re.search(rf"CAN{bus}_{kind}_IRQn\s*=\s*(\d+)", cmsis)[1])
            for bus in range(1, 4) for kind in ("TX", "RX0", "SCE")]
  host = (ROOT / "openpilot/selfdrive/pandad/can_irq_diagnostics.h").read_text()
  assert [int(v) for v in re.search(r"f4_irqs\{([^}]+)\}", host)[1].split(",")] == actual


@pytest.fixture(scope="module")
def reader_native(tmp_path_factory):
  from openpilot.selfdrive.pandad.tests.test_can_irq_diagnostics import function

  path = tmp_path_factory.mktemp("panda-debug-reader")
  source = (ROOT / "openpilot/selfdrive/pandad/panda.cc").read_text()
  bodies = [function(source, signature) for signature in ("std::string Panda::serial_read(",
            "void Panda::forward_debug_logs(", "void Panda::finish_debug_logs(")]
  (path / "debug_reader_under_test.h").write_text("\n".join(bodies))
  binary = path / "test"
  result = subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                           "-fsanitize=undefined", "-fno-sanitize-recover=undefined", "-I", str(ROOT),
                           "-I", str(ROOT / "openpilot"), "-I", str(path),
                           str(Path(__file__).with_name("test_panda_debug_reader.cc")), "-o", str(binary)],
                          text=True, capture_output=True)
  assert result.returncode == 0, result.stderr
  return binary


@pytest.mark.parametrize("case", range(7))
def test_actual_debug_reader_bounded_partial_failure_and_c3_only_forwarding(reader_native, case):
  result = subprocess.run([str(reader_native), str(case)], text=True, capture_output=True)
  assert result.returncode == 0, result.stderr
