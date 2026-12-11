"""Read-only maintenance evidence from existing Panda CAN and manager services."""
import time
import math
from dataclasses import dataclass, field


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

  def details(self) -> dict:
    return {'voltage_mV': self.voltage if math.isfinite(self.voltage) else None, 'power_source': 'peripheralState.voltage',
            'voltage_check_enabled': False,
            'power_age_seconds': max(0., self.now - self.power_time) if math.isfinite(self.now - self.power_time) else None,
            'park': self.park, 'stationary': len(self.wheels) == 4 and all(0 <= v <= .05 for v in self.wheels)}

  def require(self) -> None:
    if not self.offroad or not self.manual_offroad:
      raise RuntimeError('Select manual Offroad mode before FPGA maintenance')
    for name, stamp, limit in (('manager', self.manager_time, 2.5), ('Panda', self.panda_time, 2.5),
                               ('gear', self.gear_time, .5), ('wheels', self.wheel_time, .5)):
      if not 0 <= self.now - stamp < limit:
        raise RuntimeError(f'Fresh {name} evidence is required for FPGA maintenance')
    required = ('card', 'controlsd', 'selfdrived', 'flexray_logd')
    if any(name not in self.processes or self.processes[name] for name in required):
      raise RuntimeError('Vehicle control and FlexRay capture processes must be stopped')
    if not self.controls_allowed or any(self.controls_allowed):
      raise RuntimeError('Panda controls must be disabled')
    if not self.park or len(self.wheels) != 4 or any(not 0 <= v <= .05 for v in self.wheels):
      raise RuntimeError('Fresh Park and stationary wheel signals are required')
    # Voltage and its reception age are diagnostics only. The user maintains
    # stable power; an unavailable DOS voltage report does not block this job.


class LiveGuard:
  def __init__(self, params, diagnostic_bus: int):
    from openpilot.cereal import messaging, log
    from opendbc.can.parser import CANParser
    self.messaging, self.params = messaging, params
    self.unknown_panda = log.PandaState.PandaType.unknown
    self.sm = messaging.SubMaster(['deviceState', 'managerState', 'pandaStates', 'peripheralState'])
    self.can = messaging.sub_sock('can', timeout=0)
    self.parser = CANParser('landrover_defender_2023', [('GearPRND', 20), ('WheelSpeedFront', 100), ('WheelSpeedRear', 100)], 0)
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
      gear_time=self.seen.get(264, 0.), park=cp.can_valid and cp.vl['GearPRND']['PRND'] == 0 and cp.vl['GearPRND']['PRND_POS'] == 0,
      wheel_time=min(self.seen.get(237, 0.), self.seen.get(240, 0.)),
      wheels=(fronts['SpeedLeft'], fronts['SpeedRight'], rears['SpeedLeft'], rears['SpeedRight']),
    )
    self.last_evidence = evidence.details()
    self.last_evidence.update(panda_type=str(sm['peripheralState'].pandaType),
                              panda_voltage_mV=[p.voltage for p in sm['pandaStates'] if p.pandaType != self.unknown_panda])
    evidence.require()

  def boot_matches(self, after: float, version: tuple[int, int, int], build: int) -> bool:
    self.poll()
    return self.firmware is not None and self.firmware[0] > after and self.firmware[1:] == (version, build)
