"""How far carrot_serv can trust its distance to the ATC guidance point, and when a guidance item's ATC window is open.

carrot_serv counts the distance to the current guidance point down with selfdriveState.distanceTraveled between
navigation updates (xDistToTurn -= travel). That odometer is not continuous: selfdrived restarts it at 0, and
carrot_serv itself starts from 0 (its first delta used to be the whole odometer, which threw the first guidance item
away). A reset or a jump means the travel since the last sample is unknown: the counted-down distance is not
verified again until the navigation source sends a new distance for the item.

The ATC window (carrotMan.atcType without " prepare") opens when the item is within its start distance
(CarrotServ.atc_guide_start_distance: 160-350 m from the road speed limit). The start distance moves with the speed
limit and the distance moves with GPS and navigation corrections, so near the boundary the window used to open and
close repeatedly for one item ("fork right" <-> "fork right prepare"): the lamp, the lane change request and the
announcement restarted each time. Once open, the window stays open for the same item, unless the item moves more
than the hysteresis back out of the largest start distance it opened with.

A turn the car has already made ends here too (AtcTurnBlinkerOff 1): DesireHelper's turn tracker publishes the side of
a completed turn (modelV2.meta.atcTurnDone) and the current turn item of that side becomes "turn left/right done":
no ATC turn state (no turn signal, no turn desire) and no turn deceleration for the rest of its guidance, and the
UI no longer shows it (no turn icon, distance or route bar marker: vehicle_navi_hud.h atc_turn_done). carrotMan keeps
xTurnInfo and xDistToTurn as they are: the turn tracker and the route guards identify the item by them.
"""
import math

# selfdriveState.distanceTraveled only grows; anything below this is a restart.
ODOMETER_RESET_TOLERANCE_M = 1.0
# A real gap between two samples (a late or missing selfdriveState) is caught up, a jump faster than this is not.
ODOMETER_MAX_SPEED_MS = 70.0
ODOMETER_JUMP_MARGIN_M = 5.0

# A guidance point that moves less than this is the same item (desire_lib/atc_request.py ATC_ITEM_MATCH_M).
ATC_ITEM_MATCH_M = 100.0
# An open window closes again only if the same item moves this much beyond the start distance it opened with.
ATC_WINDOW_HYSTERESIS_M = 50.0

# carrotMan.atcType of a current turn item whose turn is over (atc_turn_done_type)
ATC_TURN_DONE_SUFFIX = " done"
# xTurnInfo of the turns -> modelV2.meta.atcTurnDone side (desire_lib/constants BLINKER_LEFT/RIGHT) and its name
ATC_TURN_SIDES = {1: (1, "left"), 2: (2, "right")}

# carrotMan.atcHoldReason
ATC_HOLD_NONE = 0
ATC_HOLD_DISTANCE_UNVERIFIED = 1


class GuidanceOdometer:
  """selfdriveState.distanceTraveled -> travel since the previous sample, and whether that travel is known."""

  def __init__(self):
    self.last_distance: float | None = None
    self.last_time = 0.0
    self.total = 0.0  # validated travel (m), for guidance item positions

  def update(self, distance, now: float, available: bool) -> tuple[float, bool]:
    """Return (travel in m, known). known is False for a gap (no sample) and for a reset or a jump.

    A gap keeps the last sample: when the same odometer comes back, its catch-up is plausible and is applied.
    A reset or a jump starts a new base: the travel in between is lost.
    """
    if not available:
      return 0.0, False
    try:
      distance = float(distance)
    except (TypeError, ValueError, OverflowError):
      return 0.0, False
    if not math.isfinite(distance) or distance < 0.0:
      return 0.0, False
    last_distance, last_time = self.last_distance, self.last_time
    self.last_distance, self.last_time = distance, now
    if last_distance is None:
      return 0.0, True  # the first sample is the base: nothing travelled yet
    delta = distance - last_distance
    elapsed = max(0.0, now - last_time)
    if delta < -ODOMETER_RESET_TOLERANCE_M or delta > ODOMETER_MAX_SPEED_MS * elapsed + ODOMETER_JUMP_MARGIN_M:
      return 0.0, False
    delta = max(0.0, delta)
    self.total += delta
    return delta, True


class AtcActivationWindow:
  """Per guidance item: is the ATC window open (atcType without " prepare")."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.item: tuple[int, float] | None = None  # (xTurnInfo, odometer position of the guidance point)
    self.start = 0.0
    self.paused = False  # the driver canceled this item's fork ATC (carrot_serv atc_paused)

  def same_item(self, turn_info: int, anchor: float) -> bool:
    return self.item is not None and self.item[0] == turn_info and abs(self.item[1] - anchor) <= ATC_ITEM_MATCH_M

  def update(self, turn_info: int, distance: float, start: float, odometer: float) -> bool:
    if turn_info <= 0 or not math.isfinite(distance):
      # No guidance item: nothing to latch, the plain comparison stands ("none" stays "none").
      self.reset()
      return math.isfinite(distance) and distance <= start
    anchor = odometer + distance
    if self.same_item(turn_info, anchor):
      start = max(start, self.start)
      if distance <= start + ATC_WINDOW_HYSTERESIS_M:
        self.item, self.start = (turn_info, anchor), start
        return True
      self.reset()
      return False
    self.reset()
    if distance <= start:
      self.item, self.start = (turn_info, anchor), start
      return True
    return False


def atc_turn_done_type(atc_type: str, x_turn_info: int, done_side: int) -> str:
  """carrotMan.atcType for a turn item DesireHelper saw completed ("turn left/right done"), or "" to keep atc_type.

  Only a turn item (xTurnInfo 1/2) of the completed side inside its ATC window ("turn ..." or "atc ..."): a far
  "prepare", a fork, another side or no guidance is never ended here."""
  side = ATC_TURN_SIDES.get(x_turn_info)
  if side is None or side[0] != done_side:
    return ""
  name = side[1]
  if atc_type not in (f"turn {name}", f"atc {name}"):
    return ""
  return f"turn {name}{ATC_TURN_DONE_SUFFIX}"
