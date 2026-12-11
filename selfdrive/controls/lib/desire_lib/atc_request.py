"""Which route maneuver an ATC lane-change request belongs to, and whether a canceled one may run again.

An ATC lane change that was canceled for safety (BSD or BSD data loss before crossing) or by the driver must not
start again for the same guidance item just because the cancel condition cleared. carrotMan.atcType alone cannot
tell a new maneuver from the same one: "fork right" -> "fork right prepare" -> "fork right" (start distance
moving with a GPS correction or a speed limit change) or "atc right" -> "turn right" (the same turn getting closer)
looked like a new maneuver and re-enabled the request.

A guidance item is identified by carrotMan.xTurnInfo and the odometer position of its guidance point
(odometer + xDistToTurn). The same item stays canceled until it is passed, a different maneuver is announced,
a new ATC command arrives or the driver asks for that side with the lever.
"""
from dataclasses import dataclass
import math

from openpilot.selfdrive.controls.lib.desire_lib.constants import LaneChangeDirection

# One guidance point may move this much (navigation distance vs. odometer, GPS correction) and stay the same item.
ATC_ITEM_MATCH_M = 100.0
# carrot_serv keeps a guidance item until 50 m past its point.
ATC_ITEM_PASSED_M = 50.0
# The ATC start window is at most 350 m: a canceled item is always over after this distance.
ATC_ITEM_MAX_TRAVEL_M = 1000.0
ATC_ROUTE_DIST_MAX_M = 1_000_000.0


# carrotMan.atcType values that make an ATC request; the lane change ones end at their guidance point.
ATC_LANE_CHANGE_TYPES = ("fork left", "fork right", "atc left", "atc right")
ATC_REQUEST_TYPES = ("turn left", "turn right") + ATC_LANE_CHANGE_TYPES

# Cancels of an ATC lane change for the rear side (BSD, BSD data lost before crossing): the lane change stays canceled,
# but the turn of the same item is a different maneuver whose turn signal is judged on its own (DesireHelper).
ATC_BSD_CANCEL_REASONS = ("BSD: lane change cancelled before crossing",  # codespell:ignore cancelled
                          "ATC BSD data lost before crossing")

# carrotMan.atcHoldReason (selfdrive/carrot/atc_guidance.py)
ATC_HOLD_NONE = 0


@dataclass(frozen=True)
class AtcItem:
  turn_info: int
  anchor: float | None  # odometer (m) at the guidance point; None when the distance is unusable


NO_ITEM = AtcItem(-1, None)


def atc_item(carrot_man, odometer: float) -> AtcItem:
  try:
    turn_info = int(getattr(carrot_man, "xTurnInfo", -1))
  except (TypeError, ValueError, OverflowError):
    return NO_ITEM
  if turn_info <= 0:
    return AtcItem(turn_info, None)
  try:
    dist = float(getattr(carrot_man, "xDistToTurn", math.nan))
  except (TypeError, ValueError, OverflowError):
    dist = math.nan
  usable = math.isfinite(dist) and -ATC_ITEM_PASSED_M <= dist <= ATC_ROUTE_DIST_MAX_M
  return AtcItem(turn_info, odometer + dist if usable else None)


def atc_guidance_block(carrot_man, fresh: bool) -> str:
  """Why carrotMan's ATC guidance must not start a new ATC request: "" when it may.

  carrot_serv keeps the guidance (HUD, deceleration) until 50 m past the point; a lane change toward a fork is
  only valid before it. A carrotMan that stopped arriving is not current guidance (SubMaster keeps the last one),
  and a distance carrot_serv could not count down on a known odometer is not a position.
  """
  atc_type = str(getattr(carrot_man, "atcType", ""))
  if atc_type not in ATC_REQUEST_TYPES:
    return ""
  if not fresh:
    return "navigation data not current"
  try:
    hold = int(getattr(carrot_man, "atcHoldReason", ATC_HOLD_NONE))
  except (TypeError, ValueError, OverflowError):
    hold = -1
  if hold != ATC_HOLD_NONE:
    return "guidance distance not verified"
  # The point belongs to a guidance item (xTurnInfo > 0, as atc_item()); carrot_serv publishes no ATC type without one.
  item = atc_item(carrot_man, 0.0)
  if atc_type in ATC_LANE_CHANGE_TYPES and item.turn_info > 0:
    try:
      dist = float(getattr(carrot_man, "xDistToTurn", math.nan))
    except (TypeError, ValueError, OverflowError):
      dist = math.nan
    if not (math.isfinite(dist) and dist > 0.0):
      return "guidance point passed"
  return ""


def same_item(a: AtcItem, b: AtcItem) -> bool:
  if a.turn_info != b.turn_info:
    return False
  if a.anchor is None or b.anchor is None:
    return a.anchor is None and b.anchor is None
  return abs(a.anchor - b.anchor) <= ATC_ITEM_MATCH_M


class CanceledAtcRequest:
  def __init__(self, max_travel_m: float = ATC_ITEM_MAX_TRAVEL_M):
    # A record also ends after this much travel; a pre-lane record (atc_pre_lane.py) covers its 2 km range.
    self.max_travel_m = max_travel_m
    self.reset()

  def reset(self):
    self.item: AtcItem | None = None
    self.direction = LaneChangeDirection.none
    self.odometer = 0.0
    self.reason = ""

  @property
  def active(self) -> bool:
    return self.item is not None

  @property
  def bsd(self) -> bool:
    """The lane change was canceled for the rear side (BSD or its data), not by the driver."""
    return self.item is not None and self.reason in ATC_BSD_CANCEL_REASONS

  def record(self, item: AtcItem, direction, odometer: float, reason: str):
    self.item, self.direction, self.odometer, self.reason = item, direction, odometer, reason

  def update(self, item_now: AtcItem, odometer: float) -> bool:
    """Expire the record when its item is over; return True while the current ATC item is the canceled one."""
    if self.item is None:
      return False
    passed = self.item.anchor is not None and odometer > self.item.anchor + ATC_ITEM_PASSED_M
    different = item_now.turn_info > 0 and not same_item(item_now, self.item)
    if passed or different or odometer - self.odometer > self.max_travel_m:
      self.reset()
      return False
    # Missing guidance (turn_info <= 0) neither expires the record nor has anything to suppress.
    return item_now.turn_info > 0

  def driver_asked(self, direction):
    """A lever input toward the canceled side is a new driver request and releases the record."""
    if self.item is not None and direction == self.direction:
      self.reset()
