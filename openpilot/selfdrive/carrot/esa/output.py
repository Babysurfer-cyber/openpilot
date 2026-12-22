"""What ESA would ask the car to do, and the gate in front of it.

Real control stays closed in this release: the work order limits verification to log replay and simulation, and opens
it only after a closed-course safety review. The gate is a constant of the source. Neither a setting nor the web can
open it, and no controller reads the requested values. Panda and every existing safety check are untouched.

Hooks for that later step (none of them exists in the code yet):
  right_blinker      modelV2.meta.remoteBlinker, which CanfdBlinkerKick already lights through the SPAS / Panda path
  lane_change_right  RemoteSignal's one-touch request into DesireHelper: torque, BSD, lines and HumanLike unchanged
  target_speed       an additional upper cap in carrot_serv's speed arbitration (min with every existing cap)
  lateral_offset, stop_request, stop_hold   need new, separately verified lateral and standstill paths
  suspend            read by atc_*, auto_overtake and cruise auto mode
P gear and the parking brake are deliberately absent: the port has no verified command for either.
"""
from dataclasses import dataclass
import math

CONTROL_OUTPUT_ENABLED = False


@dataclass(frozen=True)
class Command:
  right_blinker: bool = False
  lane_change_right: bool = False
  target_speed: float = math.nan      # m/s upper cap, nan: none
  target_accel: float = 0.0           # the deceleration the cap follows, m/s2
  lateral_offset: float = math.nan    # wanted car centre, m right of the outer lane line, nan: none
  stop_request: bool = False
  stop_hold: bool = False
  suspend_atc: bool = False           # ATC lane changes and turn deceleration
  suspend_overtake: bool = False      # auto overtake and its return
  suspend_auto_speed: bool = False    # auto mode set-speed changes

  @property
  def requested(self) -> bool:
    return (self.right_blinker or self.lane_change_right or math.isfinite(self.target_speed) or math.isfinite(self.lateral_offset) or
            self.stop_request or self.stop_hold or self.suspend_atc or self.suspend_overtake or self.suspend_auto_speed)


NEUTRAL = Command()


class ControlGate:
  """The only way from a decision to the car. Closed: the command is recorded, never applied."""
  def __init__(self):
    self.blocked = False

  def apply(self, command: Command) -> Command:
    if CONTROL_OUTPUT_ENABLED:
      # Opening the gate needs the hooks above, their own tests and a closed-course review.
      raise NotImplementedError("ESA has no real control path")
    self.blocked = command.requested
    return NEUTRAL

