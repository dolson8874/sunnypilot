"""Small host-output receipt, not an FPGA/cluster audio acknowledgement."""
from opendbc.car.landrover.warning_runtime import Sound, desired_rule
from opendbc.car.landrover.warning_runtime_can import supported, extended_supported

ENABLED = 'DefenderVehicleHandsWarningEnabled'
ROUTE = 'DefenderVehicleWarningAudioRoute'
LEASE_NS = 200_000_000


def automatic_enabled(params):
  # Missing means the default ON; an explicit false remains false.
  value = params.get(ENABLED)
  return value is None or value is True


def replacement_supported(identity, selected_type):
  rule = desired_rule(selected_type)
  # Reuse the observed A/B patterns with the exact build15 selection contract.
  # Older three-pulse profiles are not the long A/M95+M97 contract.
  return (supported(identity) and all(type(n) is int for n in identity)
          and rule is not None and rule.sound != Sound.NONE
          and (extended_supported(identity) or rule.sound == Sound.A_ONCE))
