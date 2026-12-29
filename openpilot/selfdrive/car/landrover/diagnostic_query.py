"""Current CAN1 protocol observation before diagnostic queries; no vehicle ID override."""
import os
import time

from opendbc.car.car_helpers import get_fw_query_policy
from opendbc.car.fw_query_definitions import DEFAULT_DIAGNOSTIC_QUERY_POLICY
from opendbc.car.landrover.cruise_hud import CruiseHud, BUS, TIMEOUT_NS
from opendbc.car.landrover.diagnostic_query import get_fw_query_policy as landrover_policy
from opendbc.car.landrover.values import CAR
from openpilot.common.swaglog import cloudlog
from openpilot.system.flexray_logd.diagnostics import decode_firmware, DIAGNOSTIC_ID

RESERVED = 'DefenderCan1Reserved'
PROBE_NS = 1_250_000_000
IDENTITY_NS = 1_500_000_000
MAX_PACKETS = 8192
MAX_FRAMES = 65536


class LiveCan1Probe:
  def __init__(self, epoch_ns):
    self.epoch = epoch_ns
    self.hud = CruiseHud('landrover_defender_2023')
    self.identity = None
    self.identity_stamp = 0
    self.hud_samples = 0

  def receive(self, address, bus, data, stamp, now, *, valid=True):
    if bus != BUS or type(stamp) is not int or not self.epoch <= stamp <= now:
      return
    if not valid:
      self.hud_samples = 0
      return
    identity = decode_firmware(address, bus, data, BUS)
    if identity is not None and self.identity_stamp <= stamp and 0 <= now - stamp < IDENTITY_NS:
      # Reviewed diagnostic family, not an automatic runtime feature permission.
      if identity.major in (1, 2) and identity.minor == identity.patch == 0 and identity.build_id > 0:
        if self.identity is not None and identity != self.identity:
          self.hud = CruiseHud('landrover_defender_2023')
          self.hud_samples = 0
        self.identity, self.identity_stamp = identity, stamp
    if address == self.hud.message.address and now - stamp < TIMEOUT_NS:
      before = self.hud.received_ns
      if before and stamp - before >= TIMEOUT_NS:
        self.hud_samples = 0
      self.hud.receive(data, stamp)
      if not self.hud.transport_valid:
        self.hud_samples = 0
      elif self.hud.received_ns != before:
        self.hud_samples += 1

  def confirmed(self, now):
    return (self.identity is not None and 0 <= now - self.identity_stamp < IDENTITY_NS
            and self.hud_samples >= 3 and self.hud.transport_valid
            and 0 <= now - self.hud.received_ns < TIMEOUT_NS)


def _reserve(params, value):
  params.put_bool(RESERVED, value, block=True)
  if params.get_bool(RESERVED) != value:
    raise RuntimeError('CAN1 query-port reservation was not stored; VIN/FW query stopped')


def prepare_query_policy(params, fixed_fingerprint, receive_one, set_normal, *, epoch_ns,
                         clock_ns=time.monotonic_ns, sleep=time.sleep, logger=cloudlog.event):
  """Reserve only a live FPGA CAN1 port; never turn it into a fixed fingerprint.

  Unknown platforms get a bounded passive normal-port observation phase. Explicit
  non-Defender selections retain their original query path. No diagnostic CAN
  requests or extra CAN publisher are used by this probe.
  """
  _reserve(params, False)
  candidate = fixed_fingerprint or os.environ.get('FINGERPRINT', '')
  if candidate:
    policy = get_fw_query_policy(candidate)
    logger('defender_can1_diagnostic_policy', source='explicit_platform', reserved=policy.obd_multiplexing is False)
    return policy
  set_normal(False)  # A stale OBD ON must not make passive observation impossible.
  probe = LiveCan1Probe(epoch_ns)
  deadline = clock_ns() + PROBE_NS
  packets = frames = 0
  while clock_ns() < deadline and packets < MAX_PACKETS and frames < MAX_FRAMES:
    message = receive_one()
    now = clock_ns()
    if message is None:
      sleep(0.005)
      continue
    packets += 1
    if len(message.can) > 2048:
      break
    frames += len(message.can)
    if frames > MAX_FRAMES:
      break
    for frame in message.can:
      if frame.src == BUS and frame.address in (DIAGNOSTIC_ID, probe.hud.message.address):
        probe.receive(frame.address, frame.src, bytes(frame.dat), int(message.logMonoTime), now, valid=bool(message.valid))
    if probe.confirmed(now):
      _reserve(params, True)
      logger('defender_can1_diagnostic_policy', source='live_can1_protocol', reserved=True,
             identity=[probe.identity.major, probe.identity.minor, probe.identity.patch, probe.identity.build_id],
             identityObservedNs=probe.identity_stamp, hudObservedNs=probe.hud.received_ns,
             hudSamples=probe.hud_samples, vehicleIdentityOverride=False)
      return landrover_policy(CAR.LANDROVER_DEFENDER_2023)
  logger('defender_can1_diagnostic_policy', source='no_live_confirmation', reserved=False,
         identityObserved=probe.identity is not None, packets=packets, frames=frames)
  if probe.identity is not None:
    # A recognized FPGA identity without its current HUD transport is not permission
    # to reroute the occupied port or to declare a vehicle. Leave the port normal.
    raise RuntimeError('FPGA CAN1 identity received but current HUD transport was not confirmed; VIN/FW query stopped')
  return DEFAULT_DIAGNOSTIC_QUERY_POLICY
