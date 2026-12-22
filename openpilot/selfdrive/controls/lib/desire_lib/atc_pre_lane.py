"""Freeway pre-lane move toward an ATC fork/exit within 1 km (carrot-wip _atc_pre_lane_direction).

AtcPreLaneChange, default off: not to be enabled on public roads before simulation and closed-course validation.

carrot-wip signals toward the fork side up to ATC_PRE_LANE_MAX_DIST_M before a freeway fork or exit and moves one lane
at a time, stopping in the last lane (stock lane position, else the model's lane geometry). This fork has no lane
position on the EV6 (carrotNavi laneCurrent has no lane count or current lane): the model's geometry is the only
"last lane" check (a lane-wide space must be seen on that side), and the pre-lane signal is shown only while the
target-side line is a known dashed line (white or blue, fresh OEM lane data) with no solid line in the last
ATC_SOLID_HOLD_S. A shoulder or a solid line next to the car is never signaled toward.

Every start keeps the existing ATC lane change gates in desire_helper (BSD and its hold, BSD data validity,
side-object, real lamp confirmation, LaneChangeDelay, solid-line hold, LaneChangeNeedTorque). In addition:
- Right: a torque-free start only through a fresh sustained right admission (atc_admission.right_admission_clear,
  ADMISSION_CONFIRM_S counted from the waiting state, so each lane gets a new confirmation). Without a known dashed
  line there is no torque-free start.
- Left: the existing left ATC policy is unchanged (always the driver's torque). carrot-wip's automatic left ATC
  move is not taken over.
- Only before the ATC window (carrotMan.atcType "... prepare"); inside the window the existing ATC request and its
  gates are unchanged. The request continues into the window as the same type, so there is no one-frame gap.
- A pre-lane move canceled before the ATC window (driver torque, BSD, BSD data loss) ends pre-lane moves for that
  guidance item only; the ATC request inside the window keeps its own policy.
- The auto overtake already stays out of the way within 2 km of a route maneuver (auto_overtake ROUTE_MANEUVER_BLOCK_M)
  and an ATC request has priority over its request.
"""
import math

from openpilot.selfdrive.carrot.atc_speed_policy import road_class
from openpilot.selfdrive.controls.lib.desire_lib.atc_admission import ADMITTED_DASHED_LINES
from openpilot.selfdrive.controls.lib.desire_lib.atc_request import ATC_HOLD_NONE, ATC_LANE_CHANGE_TYPES
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT

ATC_PRE_LANE_MAX_DIST_M = 1000.0
ATC_PRE_LANE_ON_S = 1.0
# A canceled pre-lane move stays canceled up to its guidance point (plus the passed margin).
ATC_PRE_LANE_CANCEL_TRAVEL_M = 2100.0  # Keep the existing cancellation horizon independent of the start distance.


def freeway_confirmed(carrot_man, carstate, now_ns) -> bool:
  """The same freeway rule as carrot_serv's ATC speed (atc_speed_policy.road_class)."""
  try:
    highway, _ = road_class(carrot_man.roadCategory, carrot_man.roadCategoryValid, carrot_man.roadCategoryMonoTimeNanos,
                            now_ns * 1e-9, getattr(carstate, "navLinkClass", 0), getattr(carstate, "navDataValid", False))
    return highway
  except (AttributeError, TypeError, ValueError):
    return False


def target_lane_seen(side) -> bool:
  """The model shows a lane-wide space on that side (SideState lane_available or edge_available, 2.5 m).

  Stricter than carrot-wip's _is_last_lane (outer line not seen and no geometric space): a detected outer line next
  to a narrow shoulder is not a lane to move into.
  """
  return bool(side.lane_available or side.edge_available)


def pre_lane_direction(*, enabled, lateral_active, carrot_man, carrot_man_fresh, carstate, left_side, right_side,
                       line_hold, now_ns) -> int:
  """Side to move toward ahead of a freeway fork/exit, or BLINKER_NONE."""
  if not (enabled and lateral_active and carrot_man_fresh):
    return BLINKER_NONE
  try:
    atc_type = str(carrot_man.atcType).strip()
    if atc_type.endswith(" canceled") or int(carrot_man.atcHoldReason) != ATC_HOLD_NONE:
      return BLINKER_NONE
    # Only before the ATC window ("... prepare"): inside it the existing ATC request and its gates own the change.
    if not atc_type.endswith(" prepare"):
      return BLINKER_NONE
    base = atc_type[:-len(" prepare")]
    if base not in ATC_LANE_CHANGE_TYPES:
      return BLINKER_NONE
    dist = float(carrot_man.xDistToTurn)
    if not (math.isfinite(dist) and 0.0 < dist <= ATC_PRE_LANE_MAX_DIST_M):
      return BLINKER_NONE
    if not freeway_confirmed(carrot_man, carstate, now_ns):
      return BLINKER_NONE
    left = base in ("fork left", "atc left")
    direction, side = (BLINKER_LEFT, left_side) if left else (BLINKER_RIGHT, right_side)
    if not target_lane_seen(side):
      return BLINKER_NONE
    if not (carstate.canValid and carstate.laneLineInfoValid and side.lane_line_info_raw in ADMITTED_DASHED_LINES):
      return BLINKER_NONE
    if line_hold.held(direction):
      return BLINKER_NONE
    return direction
  except (AttributeError, TypeError, ValueError, OverflowError):
    return BLINKER_NONE


class AtcPreLaneSignal:
  """The pre-lane direction is signaled only after ATC_PRE_LANE_ON_S of unbroken conditions toward the same side
  (no lamp flicker from a briefly read dashed line); any failed condition ends it at once."""

  def __init__(self):
    self.direction = BLINKER_NONE
    self.timer = 0.0

  def reset(self):
    self.direction = BLINKER_NONE
    self.timer = 0.0

  def update(self, candidate: int, dt: float) -> int:
    if candidate == BLINKER_NONE or candidate != self.direction:
      self.direction = candidate
      self.timer = 0.0
    else:
      self.timer += dt
    return self.direction if self.direction != BLINKER_NONE and self.timer >= ATC_PRE_LANE_ON_S else BLINKER_NONE


def effective_atc_type(atc_type: str) -> str:
  """The ATC lane change type a pre-lane move requests ("fork right prepare" -> "fork right")."""
  atc_type = str(atc_type).strip()
  return atc_type[:-len(" prepare")] if atc_type.endswith(" prepare") else atc_type
