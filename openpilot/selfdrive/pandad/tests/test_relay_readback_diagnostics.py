"""Production optional monitor, isolated CPU/USB mocks, no device access."""
from pathlib import Path
import subprocess
import pytest

ROOT = Path(__file__).resolve().parents[4]


@pytest.fixture(scope="module")
def binary(tmp_path_factory):
  out = tmp_path_factory.mktemp("relay-readback") / "test"
  built = subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-fsanitize=undefined",
                          "-fno-sanitize-recover=undefined", "-I", str(ROOT), "-I", str(ROOT / "openpilot"),
                          str(Path(__file__).with_suffix(".cc")), "-o", str(out)], capture_output=True, text=True)
  assert built.returncode == 0, built.stderr
  return out


@pytest.mark.parametrize("case", range(9))
def test_offroad_only_retention_recovery_old_firmware_and_failure_bounds(binary, case):
  run = subprocess.run([str(binary), str(case)], capture_output=True, text=True)
  assert run.returncode == 0, run.stderr
