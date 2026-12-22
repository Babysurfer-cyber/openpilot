"""Which side of a one-touch lane change has a car in its blind spot. Display only; it starts and stops nothing.

The cluster shows that side's lane in amber (modelV2.meta.oneTouchObstacleDirection, one_touch_bsd_warning.py on the
car side). It follows the driver's request rather than the lane-change FSM. The FSM forgets the request when BSD or
the driver's countersteer cancels it, or the third flash ends it, while the lamp still flashes with a car alongside.

- Starts once the lever use is known to be a one-touch, or with the remote's lane-change button, and the lamp is on.
- Ends when the lamp goes out, hazards or a latched lever replace it, or the car has crossed the line: from then on
  the sensors watch the lane after the target. A held lever asks for that lane too.
- BSD counts as in DesireHelper: detected now, or still within its hold. Solid lines, LaneChangeDelay, the torque
  setting and a start the lamp guard refuses do not matter: the car is there whichever condition refuses the start.
"""
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT


class OneTouchBsd:
  def __init__(self):
    self.request = None  # lever use counts of the request followed
    self.side = BLINKER_NONE
    self.lamp_seen = False
    self.ended = False

  def end(self, request):
    """The given lever use is over. A newer one, already made for the next lane, goes on."""
    if request == self.request:
      self.ended = True

  def update(self, request, *, one_touch, side, latched, left_lamp, right_lamp):
    """Side whose blind spot matters on this frame: BLINKER_LEFT, BLINKER_RIGHT or BLINKER_NONE."""
    if request != self.request:
      self.request, self.side, self.lamp_seen, self.ended = request, BLINKER_NONE, False, False
    if self.side == BLINKER_NONE and one_touch and side in (BLINKER_LEFT, BLINKER_RIGHT):
      self.side = side
    if self.side == BLINKER_NONE or self.ended:
      return BLINKER_NONE

    lamp_on = (left_lamp, right_lamp) == (self.side == BLINKER_LEFT, self.side == BLINKER_RIGHT)
    if latched or (left_lamp and right_lamp) or (self.lamp_seen and not lamp_on):
      self.ended = True
      return BLINKER_NONE
    self.lamp_seen = lamp_on
    return self.side if lamp_on else BLINKER_NONE
