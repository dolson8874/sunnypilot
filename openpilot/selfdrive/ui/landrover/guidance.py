"""Read-only guidance for the user's existing MADS configuration workflow."""
from opendbc.car.landrover.values import CAR
from openpilot.selfdrive.ui.landrover.steering import selected_platform
from openpilot.system.ui.lib.multilang import tr


def mads_settings_guidance(*, compact=False):
  rr2017 = selected_platform() == CAR.RANGEROVER_VOGUE_2017
  if compact:
    if rr2017:
      return tr("Set MADS in sunnylink.")
    return tr("Set MADS, UEM and brake behavior in sunnylink.")
  if rr2017:
    return tr("Set MADS under Settings > {steering}.").format(steering=tr("Steering"))
  return tr("Set MADS under Settings > {steering}. Set UEM and brake behavior under Settings > {steering} > {customize}.").format(
    steering=tr("Steering"), customize=tr("Customize MADS"),
  )
