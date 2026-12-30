"""Real diagnostic monitor and optional USB read against deterministic mocks."""
from pathlib import Path
import os
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[4]


def function(source, signature):
  start = source.index(signature)
  pos = source.index("{", start) + 1
  depth = 1
  while depth:
    depth += (source[pos] == "{") - (source[pos] == "}")
    pos += 1
  return source[start:pos]


@pytest.fixture(scope="module")
def native(tmp_path_factory):
  path = tmp_path_factory.mktemp("can-irq-reader")
  source = (ROOT / "openpilot/selfdrive/pandad/panda_usb.cc").read_text()
  (path / "usb_diagnostic_under_test.h").write_text(function(source, "int PandaUsbHandle::can_irq_diagnostic_read("))
  binary = path / "test"
  build = subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                          "-fsanitize=undefined", "-fno-sanitize-recover=undefined", "-I", str(path),
                          "-I", str(ROOT), "-I", str(ROOT / "openpilot"),
                          str(Path(__file__).with_name("test_can_irq_diagnostics.cc")), "-o", str(binary)],
                         text=True, capture_output=True)
  assert build.returncode == 0, build.stderr
  return binary


@pytest.mark.parametrize("case", range(25))
def test_optional_diagnostic_retention_reader_bounds_failure_isolation_and_reset(native, case):
  run = subprocess.run([str(native), str(case)], text=True, capture_output=True)
  assert run.returncode == 0, run.stderr


@pytest.fixture(scope="module")
def lifecycle_native(tmp_path_factory):
  path = tmp_path_factory.mktemp("can-irq-lifecycle")
  sources = {
    "panda_usb.cc": ["void PandaUsbHandle::mark_failed(", "int PandaUsbHandle::control_read(",
                     "int PandaUsbHandle::can_irq_diagnostic_read("],
    "panda.cc": ["std::optional<health_t> Panda::get_state(", "std::optional<can_health_t> Panda::get_can_state(",
                 "std::optional<bool> Panda::diagnostic_ignition(", "void Panda::poll_can_irq_diagnostics("],
    "pandad.cc": ["std::optional<bool> process_panda_state("],
  }
  bodies = []
  for filename, signatures in sources.items():
    source = (ROOT / "openpilot/selfdrive/pandad" / filename).read_text()
    bodies.extend(function(source, signature) for signature in signatures)
  (path / "irq_lifecycle_under_test.h").write_text("\n".join(bodies))
  binary = path / "test"
  build = subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                          "-fsanitize=undefined", "-fno-sanitize-recover=undefined", "-I", str(path),
                          "-I", str(ROOT), "-I", str(ROOT / "openpilot"),
                          str(Path(__file__).with_name("test_can_irq_lifecycle.cc")), "-o", str(binary)],
                         text=True, capture_output=True)
  assert build.returncode == 0, build.stderr
  return binary


@pytest.mark.parametrize("case", [*range(14), 15, 16, 18])
def test_optional_guard_health_failure_and_new_connection(lifecycle_native, case):
  run = subprocess.run([str(lifecycle_native), str(case)], text=True, capture_output=True)
  assert run.returncode == 0, run.stderr
