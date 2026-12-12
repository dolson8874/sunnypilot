"""Job-wide maintenance progress; stages measure work, never estimated time."""
import math
from uuid import uuid4

PLANS = {
  'program': ('prepare', 'helper', 'erase', 'write', 'tool_verify', 'readback', 'reboot'),
  'verify': ('prepare', 'helper', 'readback', 'reboot'),
  'reboot': ('prepare', 'helper', 'reboot'),
  'preflight': ('prepare',),
}
SCOPE_STEPS = {'probe': ('helper',), 'program': ('erase', 'write', 'tool_verify'),
               'readback': ('readback',), 'reboot': ('reboot',)}
TOOL_STEPS = {'loading_helper': 'helper', 'erasing': 'erase', 'writing': 'write',
              'tool_verify': 'tool_verify', 'readback': 'readback'}
STEP_LABELS = {'prepare': 'Preparing files and USB', 'helper': 'Checking FPGA helper', 'erase': 'Erasing flash',
               'write': 'Writing firmware', 'tool_verify': 'Verifying written data',
               'readback': 'Comparing full readback', 'reboot': 'Rebooting FPGA'}


def number(value):
  return type(value) in (int, float) and math.isfinite(value)


class JobProgress:
  def __init__(self, operation):
    self.plan = PLANS[operation]
    self.job_id = uuid4().hex
    self.index = self.completed = self.generation = 0
    self.percent = self.overall = 0.
    self.scope = None
    self.finished = self.failed = False

  def _position(self, index, percent):
    self.index, self.percent = index, percent
    self.overall = max(self.overall, min(99.9, 100 * (index + percent / 100) / len(self.plan)))

  def prepare_done(self):
    self.completed = 1
    self._position(0, 100.)

  def begin(self, scope):
    if self.failed or self.finished or self.scope is not None:
      raise ValueError('FPGA progress scope is not available')
    steps = SCOPE_STEPS[scope]
    first = self.plan.index(steps[0])
    if first != self.completed:
      raise ValueError('FPGA progress scope is out of order')
    self.generation += 1
    self.scope = (self.job_id, self.generation, scope)
    self._position(first, 0.)
    return self.scope

  def feed(self, token, stage, percent):
    if self.failed or self.finished or token != self.scope or not number(percent) or not 0 <= percent <= 100:
      return False
    step = TOOL_STEPS.get(stage)
    if token is None or step not in SCOPE_STEPS[token[2]]:
      return False
    index = self.plan.index(step)
    # An older stream/call cannot move us backwards or skip an expected stage.
    if index < self.index or index > self.index + 1 or (index == self.index and percent <= self.percent):
      return False
    self._position(index, percent)
    return True

  def end(self, token):
    if self.failed or self.finished or token != self.scope:
      raise ValueError('FPGA progress scope cannot complete')
    index = self.plan.index(SCOPE_STEPS[token[2]][-1])
    self._position(index, 100.)
    self.completed = index + 1
    self.scope = None

  def finish(self):
    if self.failed or self.scope is not None or self.completed != len(self.plan):
      raise ValueError('FPGA local work has not finished')
    self.finished = True
    self.overall = 100.

  def fail(self):
    # Final receipt/exit is part of completion. The UI holds a candidate 100 at
    # 99.9 until exit=0, so a final persistence failure must retain that position.
    if self.finished:
      self.finished = False
      self.overall = 99.9
    self.failed = True
    self.scope = None

  def snapshot(self):
    return {'schema': 1, 'job_id': self.job_id, 'step': self.index + 1, 'total': len(self.plan),
            'stage': self.plan[self.index], 'step_percent': round(self.percent, 3),
            'overall_percent': round(self.overall, 3), 'completed_steps': self.completed,
            'finished': self.finished, 'failed': self.failed}


def read_progress(status):
  """Old or malformed receipts must not become an overall percentage."""
  value = status.get('progress')
  operation = status.get('operation')
  plan = PLANS.get(operation) if isinstance(operation, str) else None
  if not isinstance(value, dict) or not plan or type(value.get('schema')) is not int or value.get('schema') != 1:
    return None
  job = value.get('job_id')
  step, total, completed = (value.get(key) for key in ('step', 'total', 'completed_steps'))
  percent, overall = value.get('step_percent'), value.get('overall_percent')
  if (not isinstance(job, str) or len(job) != 32 or any(c not in '0123456789abcdef' for c in job)
      or type(step) is not int or not 1 <= step <= len(plan) or type(total) is not int or total != len(plan)
      or value.get('stage') != plan[step - 1] or type(completed) is not int or not 0 <= completed <= step
      or not number(percent) or not 0 <= percent <= 100 or not number(overall) or not 0 <= overall <= 100
      or type(value.get('finished')) is not bool or type(value.get('failed')) is not bool):
    return None
  if value['finished']:
    if completed != total or overall != 100 or status.get('local_update_complete') is not True or value['failed']:
      return None
  elif overall > 99.9:
    return None
  if not 100 * (step - 1) / total - .01 <= overall <= 100 * step / total + .01:
    return None
  return value
