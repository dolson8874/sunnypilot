#!/usr/bin/env python3
import os
import sys
import threading
import time

from openpilot.cereal import messaging
from openpilot.common.hardware import COMMA_HARDWARE, HARDWARE
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.main import MainLayout
from openpilot.selfdrive.ui.mici.layouts.main import MiciMainLayout
from openpilot.selfdrive.ui.ui_state import ui_state

BIG_UI = gui_app.big_ui()


def set_core_affinity(cores: set[int]):
  # every thread follows the renderer: they take the GIL it needs, and on its core they only run while it waits for vsync.
  # on another core, that core's realtime processes can preempt one holding the GIL, stalling the renderer for a frame
  os.sched_setaffinity(0, cores)
  for thread in threading.enumerate():
    try:
      if thread.native_id is not None:  # None until it's started
        os.sched_setaffinity(thread.native_id, cores)
    except ProcessLookupError:  # it's already gone
      pass


def main():
  reporter = None
  if HARDWARE.get_device_type() == 'tici':
    # Capture the existing background mask before renderer affinity is applied.
    from openpilot.selfdrive.ui.landrover.frame_costs import FrameCostReporter
    try:
      reporter = FrameCostReporter()
    except Exception:
      from openpilot.common.swaglog import cloudlog
      cloudlog.exception('UI cost diagnostics unavailable')
  cores = {5, }
  # the threads it starts don't inherit realtime priority, so they can't hold off the renderer
  config_realtime_process(0, Priority.CTRL_HIGH)
  if COMMA_HARDWARE:
    os.sched_setscheduler(0, os.SCHED_FIFO | os.SCHED_RESET_ON_FORK, os.sched_param(Priority.CTRL_HIGH))
    try:
      set_core_affinity(cores)
    except OSError:  # offline in power save, the render loop moves us once it's back
      pass
  # a thread waiting for the GIL takes it from the one holding it after this long
  sys.setswitchinterval(0.001)

  gui_app.init_window("UI")
  if BIG_UI:
    MainLayout()
  else:
    MiciMainLayout()

  pm = messaging.PubMaster(['uiDebug'])
  gui_app.render_observer = reporter
  try:
    for should_render, frame_time, cpu_time in gui_app.render():
      extra_start = time.monotonic()
      token = reporter.start() if reporter is not None else None
      ui_state.update()
      if reporter is not None:
        reporter.finish('ui_state', token)
        reporter.set_context(onroad=ui_state.started, developer_ui=bool(ui_state.developer_ui), target_fps=gui_app.target_fps)

      if should_render:
        token = reporter.start() if reporter is not None else None
        # reaffine after power save offlines our core
        if COMMA_HARDWARE and os.sched_getaffinity(0) != cores:
          try:
            set_core_affinity(cores)
          except OSError:
            pass

        extra_cpu = time.monotonic() - extra_start
        msg = messaging.new_message('uiDebug')
        msg.uiDebug.cpuTimeMillis = (cpu_time + extra_cpu) * 1000
        msg.uiDebug.frameTimeMillis = frame_time * 1000
        pm.send('uiDebug', msg)
        if reporter is not None:
          reporter.finish('ui_publish', token)
  finally:
    if reporter is not None:
      reporter.close()


if __name__ == "__main__":
  main()
