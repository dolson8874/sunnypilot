"""Failure provenance without an FTDI device or any USB access."""
import subprocess
import sys
from contextlib import contextmanager

import pytest

from openpilot.system.flexray_logd.native_capture import NativeCaptureLog


@contextmanager
def stderr_log(text):
  child = subprocess.Popen([sys.executable, '-c', 'import sys; sys.stderr.write(sys.argv[1]); sys.exit(1)', text],
                           stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
  native = NativeCaptureLog(child)
  child.wait(timeout=5)
  native.finish()
  assert native.eof
  yield native


@pytest.mark.parametrize('summary', [
  'flexray: socket dropped=0 bytes, unsent=0 bytes',
  'flexray: socket dropped=4096 bytes, unsent=100 bytes',
  'flexray: recorded=4096 bytes, queue_dropped=0 bytes, unwritten=0 bytes',
  'flexray: recording /tmp/example.raw',
  'flexray: raw gap metadata /tmp/example.gaps',
  'flexray: input=4471680 frames=0 header_crc=0',
  'flexray_stats: {"raw_failed_bytes":0,"socket_errno":0}',
])
def test_normal_summary_is_not_a_capture_failure(summary):
  with stderr_log(summary) as native:
    assert native.first_error is native.last_error is None
    assert native.health()['first_failure'] is None


def test_stats_and_cleanup_do_not_replace_stream_timeout():
  failure = ('native stage=bulk_read failed rc=-6 error_domain=ftdispi cause=stream_timeout pending=50304 ' +
             'errno=0 errno_valid=0 observed_errno=19 monotonic_ns=25300000000 ' +
             'last_usb_code=-7 last_usb_valid=1 last_usb_monotonic_ns=25290000000 libftdi=none')
  with stderr_log('\n'.join([
    'SPI: configured_clock=7500000Hz last_read_monotonic=24.273685249 delivered=4471680 error=-6',
    failure,
    'flexray: input read: Input/output error',
    'SPI: aborting undrained response=50304 bytes',
    'flexray: socket dropped=0 bytes, unsent=0 bytes',
    'flexray: input close/incomplete SPI response: Input/output error',
  ])) as native:
    health = native.health()
    assert health['first_actual_error'] == health['last_actual_error'] == failure
    assert health['stream_error_status']['error'] == -6
    assert health['last_successful_read_monotonic'] == 24.273685249
    record = health['first_failure']
    assert record['error_domain'] == 'ftdispi' and record['rc'] == -6
    assert record['errno'] is None and record['errno_valid'] is False and record['observed_errno'] == 19
    assert record['monotonic_ns'] == 25300000000
    assert record['host_observed_monotonic_ns'] > 0
    assert record['last_usb_code'] == -7 and record['last_usb_valid'] is True
    assert health['first_usb_failure'] is None  # A soft timeout is not a fatal USB failure.
    assert health['cleanup_error'].startswith('flexray: input close/')
    assert health['followup_error'].startswith('flexray: input read:')


def test_fatal_usb_prefix_is_preserved_before_wrapper_and_cleanup():
  first = 'native stage=usb_bulk_read failed libusb_code=-4 libusb=LIBUSB_ERROR_NO_DEVICE monotonic_ns=1234'
  wrapper = 'native stage=bulk_read failed rc=-1 errno=0 errno_valid=0 observed_errno=0 last_usb_code=-4 last_usb_valid=1'
  with stderr_log(first + '\n' + wrapper + '\nSPI: could not restore idle GPIO on close') as native:
    health = native.health()
    assert health['first_actual_error'] == first
    assert health['last_actual_error'] == wrapper
    assert health['first_usb_failure']['libusb_code'] == -4
    assert health['first_usb_failure']['monotonic_ns'] == 1234
    assert health['first_usb_failure']['errno_valid'] is None


@pytest.mark.parametrize('line', [
  'native stage=command_write rc=2 expected=6 errno=0 errno_valid=0 observed_errno=19',
  'native stage=usb_open_claim failed rc=-5 errno=13 errno_valid=1',
  'flexray: recording failed directory=/unwritable errno=13 (Permission denied)',
  'flexray: recording startup: Permission denied',
  'flexray: input read: Input/output error',
])
def test_real_failures_survive_without_a_more_specific_record(line):
  with stderr_log(line) as native:
    assert native.first_error == native.last_error == line
    if 'errno_valid=1' in line:
      assert native.health()['first_failure']['errno'] == 13


def test_legacy_errno_is_unverified_without_a_validity_flag():
  record = NativeCaptureLog._failure('native stage=bulk_read failed rc=-6 errno=19 strerror=No such device')
  assert record['errno'] is None and record['errno_valid'] is None and record['reported_errno'] == 19


def test_stats_only_failure_retains_observation_without_inventing_cause():
  with stderr_log('SPI: configured_clock=7500000Hz delivered=100 error=-6') as native:
    health = native.health()
    assert health['first_actual_error'] is None
    assert health['stream_error_status']['error'] == -6


def test_long_flood_does_not_displace_first_failure():
  first = 'native stage=command_write rc=2 expected=6 errno=0 errno_valid=0 observed_errno=0'
  with stderr_log(first + '\n' + 'x' * 65536 + '\nflexray: socket dropped=0 bytes, unsent=0 bytes') as native:
    assert native.first_error == native.last_error == first
    assert len(native.lines) <= native.MAX_LINES and len(native.tail) <= 8
    assert native.dropped > 0
    assert max(map(len, native.tail)) <= native.MAX_LINE
