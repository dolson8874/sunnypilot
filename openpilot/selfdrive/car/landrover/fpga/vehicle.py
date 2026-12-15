"""Read-only Offroad and process checks; vehicle CAN is not an update prerequisite."""
import time
import math
from dataclasses import dataclass, field


@dataclass
class Evidence:
  now: float
  offroad: bool
  manager_time: float = 0.
  processes: dict[str, bool] = field(default_factory=dict)
  panda_time: float = 0.
  controls_allowed: tuple[bool, ...] = ()
  power_time: float = 0.
  voltage: float = 0.

  def details(self) -> dict:
    return {'offroad': self.offroad, 'vehicle_can_required': False,
            'voltage_mV': self.voltage if math.isfinite(self.voltage) else None,
            'power_source': 'peripheralState.voltage', 'voltage_check_enabled': False,
            'power_age_seconds': max(0., self.now - self.power_time) if math.isfinite(self.now - self.power_time) else None}

  def require(self) -> None:
    if not self.offroad:
      raise RuntimeError('Switch to Offroad before updating the FPGA.')
    if not 0 < self.manager_time <= self.now or self.now - self.manager_time >= 2.5:
      raise RuntimeError('Fresh manager evidence is required for FPGA maintenance')
    required = ('card', 'controlsd', 'selfdrived') + ("flexray_logd",)
    if any(name not in self.processes or self.processes[name] for name in required):
      raise RuntimeError('Vehicle control and FlexRay capture processes must be stopped')
    # A missing Panda/CAN report is not a vehicle-connection test. If a fresh
    # Panda explicitly reports active control, do not start maintenance.
    if 0 <= self.now - self.panda_time < 2.5 and any(self.controls_allowed):
      raise RuntimeError('Panda controls must be disabled')


class LiveGuard:
  def __init__(self, params):
    from openpilot.cereal import messaging, log
    self.params = params
    self.unknown_panda = log.PandaState.PandaType.unknown
    self.sm = messaging.SubMaster(['deviceState', 'managerState', 'pandaStates', 'peripheralState'])
    self.last_evidence = None

  def check(self) -> None:
    self.sm.update(0)
    sm = self.sm
    now = time.monotonic()
    def stamp(service):
      return sm.logMonoTime[service] / 1e9 if sm.valid[service] and sm.alive[service] else 0.
    evidence = Evidence(
      now=now, offroad=self.params.get_bool('IsOffroad') and 0 < stamp('deviceState') <= now
                       and now - stamp('deviceState') < 2.5 and not sm['deviceState'].started,
      manager_time=stamp('managerState'), processes={p.name: p.running for p in sm['managerState'].processes},
      panda_time=stamp('pandaStates'),
      controls_allowed=tuple(p.controlsAllowed for p in sm['pandaStates'] if p.pandaType != self.unknown_panda),
      power_time=stamp('peripheralState'), voltage=sm['peripheralState'].voltage,
    )
    self.last_evidence = evidence.details()
    self.last_evidence.update(panda_type=str(sm['peripheralState'].pandaType),
                             panda_voltage_mV=[p.voltage for p in sm['pandaStates'] if p.pandaType != self.unknown_panda])
    evidence.require()
