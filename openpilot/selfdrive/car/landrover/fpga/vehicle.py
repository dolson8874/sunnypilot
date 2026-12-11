"""Read-only maintenance evidence from existing Panda CAN and manager services."""
import time
import math
from dataclasses import dataclass, field

MAINTENANCE_MODES = ('vehicle', 'usb')
USB_QUIET_SECONDS = 1.


@dataclass
class Evidence:
  now: float
  offroad: bool
  manual_offroad: bool
  manager_time: float = 0.
  processes: dict[str, bool] = field(default_factory=dict)
  panda_time: float = 0.
  controls_allowed: tuple[bool, ...] = ()
  power_time: float = 0.
  voltage: float = 0.
  gear_time: float = 0.
  park: bool = False
  wheel_time: float = 0.
  wheels: tuple[float, ...] = ()
  monitored_since: float = 0.
  vehicle_can_seen: bool = False

  def details(self, mode: str = 'vehicle') -> dict:
    return {'voltage_mV': self.voltage if math.isfinite(self.voltage) else None, 'power_source': 'peripheralState.voltage',
            'voltage_check_enabled': False,
            'maintenance_mode': mode, 'offroad': self.offroad, 'manual_offroad': self.manual_offroad,
            'vehicle_checks_required': mode == 'vehicle', 'vehicle_can_seen': self.vehicle_can_seen,
            'gear_age_seconds': self.now - self.gear_time if self.gear_time else None,
            'wheel_age_seconds': self.now - self.wheel_time if self.wheel_time else None,
            'power_age_seconds': max(0., self.now - self.power_time) if math.isfinite(self.now - self.power_time) else None,
            'park': self.park if mode == 'vehicle' else None,
            'stationary': len(self.wheels) == 4 and all(0 <= v <= .05 for v in self.wheels) if mode == 'vehicle' else None}

  def require(self, mode: str = 'vehicle') -> None:
    if mode not in MAINTENANCE_MODES:
      raise ValueError('Unsupported FPGA maintenance mode')
    if not self.offroad:
      raise RuntimeError('The comma device must be Offroad before FPGA maintenance')
    if mode == 'vehicle' and not self.manual_offroad:
      raise RuntimeError('Select manual Offroad mode before FPGA maintenance')
    freshness = [('manager', self.manager_time, 2.5), ('Panda', self.panda_time, 2.5)]
    if mode == 'vehicle':
      freshness += [('gear', self.gear_time, .5), ('wheels', self.wheel_time, .5)]
    for name, stamp, limit in freshness:
      if not 0 <= self.now - stamp < limit:
        raise RuntimeError(f'Fresh {name} evidence is required for FPGA maintenance')
    required = ('card', 'controlsd', 'selfdrived', 'flexray_logd')
    if any(name not in self.processes or self.processes[name] for name in required):
      raise RuntimeError('Vehicle control and FlexRay capture processes must be stopped')
    if not self.controls_allowed or any(self.controls_allowed):
      raise RuntimeError('Panda controls must be disabled')
    if mode == 'vehicle' and (not self.park or len(self.wheels) != 4 or any(not 0 <= v <= .05 for v in self.wheels)):
      raise RuntimeError('Fresh Park and stationary wheel signals are required')
    if mode == 'usb':
      if self.vehicle_can_seen:
        raise RuntimeError('Vehicle CAN traffic detected. Use vehicle-connected maintenance.')
      if not 0 < self.monitored_since <= self.now - USB_QUIET_SECONDS:
        raise RuntimeError('Checking for vehicle CAN traffic before USB-only maintenance')
    # Voltage and its reception age are diagnostics only. The user maintains
    # stable power; an unavailable DOS voltage report does not block this job.


class LiveGuard:
  def __init__(self, params, diagnostic_bus: int, mode: str = 'vehicle'):
    from openpilot.cereal import messaging, log
    from opendbc.can.parser import CANParser
    from opendbc.can.dbc import DBC
    from opendbc.car.landrover.values import CAR, DBC as LANDROVER_DBC
    from opendbc.car import Bus
    if mode not in MAINTENANCE_MODES:
      raise ValueError('Unsupported FPGA maintenance mode')
    self.mode = mode
    self.monitored_since = time.monotonic()
    self.vehicle_can_seen = False
    self.messaging, self.params = messaging, params
    self.unknown_panda = log.PandaState.PandaType.unknown
    self.sm = messaging.SubMaster(['deviceState', 'managerState', 'pandaStates', 'peripheralState'])
    self.can = messaging.sub_sock('can', timeout=0)
    dbc_name = LANDROVER_DBC[CAR.LANDROVER_DEFENDER_2023][Bus.pt]
    layout = DBC(dbc_name)
    self.addresses = {name: layout.name_to_msg[name].address for name in ('GearPRND', 'WheelSpeedFront', 'WheelSpeedRear')}
    self.parser = CANParser(dbc_name, [('GearPRND', 20), ('WheelSpeedFront', 100), ('WheelSpeedRear', 100)], 0)
    self.seen = {}
    self.firmware = None
    self.diagnostic_bus = diagnostic_bus
    self.last_evidence = None

  def poll(self) -> None:
    self.sm.update(0)
    now = time.monotonic()
    for _ in range(64):
      msg = self.messaging.recv_one_or_none(self.can)
      if msg is None:
        break
      stamp = msg.logMonoTime / 1e9
      # A quiet subscription supplements the explicit cable-disconnection
      # confirmation; absence of CAN alone never selects USB maintenance.
      if 0 <= now - stamp < .5 and any(0 <= f.src < 128 for f in msg.can):
        self.vehicle_can_seen = True
      if not msg.valid or not 0 <= now - stamp < .5:
        continue
      frames = [(f.address, bytes(f.dat), f.src) for f in msg.can]
      updated = self.parser.update([(msg.logMonoTime, frames)])
      for address in updated:
        self.seen[address] = stamp
      for address, data, bus in frames:
        if bus == self.diagnostic_bus and address == 0x1FA and len(data) == 8 and data[0] == 0x2F:
          self.firmware = (stamp, tuple(data[1:4]), int.from_bytes(data[4:8], 'little'))

  def check(self) -> None:
    self.poll()
    sm, cp = self.sm, self.parser
    def stamp(service):
      return sm.logMonoTime[service] / 1e9 if sm.valid[service] and sm.alive[service] else 0.
    fronts = cp.vl['WheelSpeedFront']
    rears = cp.vl['WheelSpeedRear']
    evidence = Evidence(
      now=time.monotonic(), offroad=self.params.get_bool('IsOffroad') and bool(stamp('deviceState')) and not sm['deviceState'].started,
      manual_offroad=self.params.get_bool('OffroadMode'), manager_time=stamp('managerState'),
      processes={p.name: p.running for p in sm['managerState'].processes}, panda_time=stamp('pandaStates'),
      controls_allowed=tuple(p.controlsAllowed for p in sm['pandaStates'] if p.pandaType != self.unknown_panda),
      power_time=stamp('peripheralState'), voltage=sm['peripheralState'].voltage,
      gear_time=self.seen.get(self.addresses['GearPRND'], 0.),
      park=cp.can_valid and cp.vl['GearPRND']['PRND'] == 0 and cp.vl['GearPRND']['PRND_POS'] == 0,
      wheel_time=min(self.seen.get(self.addresses['WheelSpeedFront'], 0.), self.seen.get(self.addresses['WheelSpeedRear'], 0.)),
      wheels=(fronts['SpeedLeft'], fronts['SpeedRight'], rears['SpeedLeft'], rears['SpeedRight']),
      monitored_since=self.monitored_since, vehicle_can_seen=self.vehicle_can_seen,
    )
    self.last_evidence = evidence.details(self.mode)
    self.last_evidence.update(panda_type=str(sm['peripheralState'].pandaType),
                              panda_voltage_mV=[p.voltage for p in sm['pandaStates'] if p.pandaType != self.unknown_panda])
    evidence.require(self.mode)

  def boot_matches(self, after: float, version: tuple[int, int, int], build: int) -> bool:
    self.poll()
    return self.firmware is not None and self.firmware[0] > after and self.firmware[1:] == (version, build)
