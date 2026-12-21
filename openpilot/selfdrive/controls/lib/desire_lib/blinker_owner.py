"""Who lit the turn signal lamp that carState reports on each side.

carState.leftBlinker / rightBlinker (CAN-FD: the lamp seen within the last 0.5 s, carstate update_blinker_from_lamp)
say only that a lamp flashes, not who lit it. DesireHelper used to treat any lamp opposite to a new ATC request as the
driver's: after ATC lit the right lamp for one maneuver, the left ATC guidance that followed was taken for a driver
conflict (atc_active = 2) and stayed canceled for that guidance (log 00000db9: no left request until the driver's
lever).

An episode starts when a side's lamp comes on (carState, debounced, so the dark phase of a flash is not an end) and
ends when it goes off. Its owner:

  ATC         modeld requested that side for ATC (modelV2.meta.atcBlinker) within REQUEST_WINDOW_S before it came
              on, the lamp feedback was valid and no lever input came before or during it
  OVERTAKE    the same for the automatic overtake / return lamp
  ONE_TOUCH   a lever tap (stalk count change, lever position 1) before or during it
  LEVER       the lever fully latched (position 2) before or during it
  HAZARD      both lamps on
  UNKNOWN     none of the above can be shown (no request, lamp feedback missing, ...)

A driver input during an episode makes it the driver's for the rest of it; a lamp feedback loss makes it UNKNOWN.
Only ATC is treated as ATC's own lamp: everything else keeps the existing conflict handling.
"""
from enum import IntEnum

from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_RIGHT

# From modeld's request to the lit lamp: the car side starts once both lamps are off, then the APRK / SPAS kick lights
# the lamp 20..46 ms after its first frame (blinker_kick.py). A lamp that comes on later than this is not the request's.
REQUEST_WINDOW_S = 2.0
# A lever press this long before the lamp came on still makes the driver its owner.
PRESS_WINDOW_S = 1.0


class LampOwner(IntEnum):
  NONE = 0
  ATC = 1
  OVERTAKE = 2
  ONE_TOUCH = 3
  LEVER = 4
  HAZARD = 5
  UNKNOWN = 6


SOURCE_ATC = "atc"
SOURCE_OVERTAKE = "overtake"

_SIDES = (BLINKER_LEFT, BLINKER_RIGHT)


class BlinkerOwnership:
  def __init__(self):
    self.t = 0.0
    self.owner = {BLINKER_LEFT: LampOwner.NONE, BLINKER_RIGHT: LampOwner.NONE}
    self.on = {BLINKER_LEFT: False, BLINKER_RIGHT: False}
    self.last_request = {(side, source): -1e9 for side in _SIDES for source in (SOURCE_ATC, SOURCE_OVERTAKE)}
    self.last_press = -1e9
    self.last_press_level = 0

  def note_request(self, side: int, source: str) -> None:
    """What modeld asked the car to light on this frame (modelV2.meta.atcBlinker) and for whom."""
    if side in _SIDES and source in (SOURCE_ATC, SOURCE_OVERTAKE):
      self.last_request[(side, source)] = self.t

  def update(self, *, left_on: bool, right_on: bool, feedback_valid: bool, lever: int, stalk_pressed: bool,
             dt: float) -> None:
    self.t += dt
    lever = int(lever or 0)
    if stalk_pressed or lever:
      self.last_press = self.t
      self.last_press_level = max(lever, 1) if stalk_pressed and not lever else lever
    driver = LampOwner.LEVER if self.last_press_level == 2 else LampOwner.ONE_TOUCH
    hazard = left_on and right_on
    for side, on in ((BLINKER_LEFT, left_on), (BLINKER_RIGHT, right_on)):
      if not on:
        self.owner[side] = LampOwner.NONE
      elif not self.on[side]:
        self.owner[side] = self._owner_at_start(side, feedback_valid, driver)
      elif stalk_pressed or lever:
        self.owner[side] = driver  # the driver took over this lamp
      elif not feedback_valid and self.owner[side] in (LampOwner.ATC, LampOwner.OVERTAKE):
        self.owner[side] = LampOwner.UNKNOWN
      if on and hazard:
        self.owner[side] = LampOwner.HAZARD
      self.on[side] = on

  def _owner_at_start(self, side: int, feedback_valid: bool, driver: LampOwner) -> LampOwner:
    if self.t - self.last_press <= PRESS_WINDOW_S:
      return driver
    if not feedback_valid:
      return LampOwner.UNKNOWN
    if self.t - self.last_request[(side, SOURCE_ATC)] <= REQUEST_WINDOW_S:
      return LampOwner.ATC
    if self.t - self.last_request[(side, SOURCE_OVERTAKE)] <= REQUEST_WINDOW_S:
      return LampOwner.OVERTAKE
    return LampOwner.UNKNOWN

  def atc_owned(self, lamp_state: int) -> bool:
    """lamp_state: carState's lamps as DesireHelper reads them (1 left, 2 right, 3 both). True only for one side lit
    by ATC's own request with no driver input since."""
    return lamp_state in _SIDES and self.owner[lamp_state] == LampOwner.ATC

  def name(self, side: int) -> str:
    return self.owner.get(side, LampOwner.NONE).name.lower() if side in _SIDES else "none"
