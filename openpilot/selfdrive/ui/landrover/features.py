"""UI capabilities for this branch; this does not activate vehicle features."""
from dataclasses import dataclass


@dataclass(frozen=True)
class MenuFeatures:
  flexray: bool = False
  radar: bool = False
  gear: bool = False
  recording: bool = False
  fpga_info: bool = False


FEATURES = MenuFeatures(flexray=True, radar=True, gear=True, recording=True, fpga_info=True)
