"""ADRV_0x1ea LEFT/RIGHT_BLINK_HOLD during an openpilot lane change.

While a hold bit is set, the cluster keeps that turn lamp flashing. The hold follows the model's lane change
desire (modelV2.meta.desireState above 0.9), as it originally did. The lane change FSM bridges the start, before
the model reaches 0.9 (0cb324fc): from laneChangeStarting the hold no longer depends on a probability spike, so
the third stock flash of a one-touch tap cannot end while the car moves.

The hold is released when the model's desire has stayed above 0.9 for PEAK_MIN_S and then falls below it again,
which is when the car crosses into the new lane. If the model never gets there, it is released BRIDGE_MAX_S after
the lane change started (3.5 s, five 0.7 s flashes, the length the old 3.5 s lane change limit gave it), or later
once the desire falls below 0.9 if it is still above then. A released hold stays off for the rest of that lane
change, so a desire that wavers around 0.9 does not toggle the bit.

Without this end the bridge ran through laneChangeStarting and laneChangeFinishing until the model finished
centering in the new lane. Once the lane change limit became the shared 10 s cap, that took 5.2..6.0 s on drive
00000da7, 2.5..3.4 s after the car had crossed the line. The lamp kept flashing toward the next lane over, and
the stock BSD kept warning about it (right change at 736.8 s: right BSD from 3.2 s to 5.3 s, crossing at 2.75 s).
"""

DESIRE_HOLD = 0.9    # the model's lane change desire that holds the lamp (original rule)
PEAK_MIN_S = 0.5     # the desire must stay above DESIRE_HOLD this long before its drop ends the bridge
BRIDGE_MAX_S = 3.5   # the FSM bridge never lasts longer than this after laneChangeStarting

# log.LaneChangeState / log.LaneChangeDirection raw values
STARTING, FINISHING = 2, 3
LEFT, RIGHT = 1, 2
# lane_changing values used by hyundaicanfd (log.Desire laneChangeLeft / laneChangeRight)
HOLD_LEFT, HOLD_RIGHT = 3, 4


def _raw(value) -> int:
  return int(getattr(value, "raw", value))


def model_hold(desire_state) -> int:
  """HOLD_LEFT/HOLD_RIGHT while the model's desire for that lane change is above DESIRE_HOLD, else 0."""
  hold = 0
  if len(desire_state) > HOLD_RIGHT:
    if desire_state[HOLD_LEFT] > DESIRE_HOLD:
      hold = HOLD_LEFT
    if desire_state[HOLD_RIGHT] > DESIRE_HOLD:
      hold = HOLD_RIGHT
  return hold


class LaneChangeBlinkHold:
  """Which lamp the cluster should hold (0, HOLD_LEFT or HOLD_RIGHT), from one modelV2 per call.

  Time is the model's own timestampEof, so a repeated message does not advance it.
  """

  def __init__(self):
    self.reset()

  def reset(self):
    self.side = 0
    self.start_ns = 0
    self.above_since_ns = None
    self.peaked = False
    self.released = False

  def update(self, md) -> int:
    if md is None:
      self.reset()
      return 0
    meta = md.meta
    desire_state = meta.desireState
    hold = model_hold(desire_state)
    state, direction = _raw(meta.laneChangeState), _raw(meta.laneChangeDirection)
    if state not in (STARTING, FINISHING) or direction not in (LEFT, RIGHT):
      self.reset()
      return hold

    now = int(md.timestampEof)
    side = HOLD_LEFT if direction == LEFT else HOLD_RIGHT
    if side != self.side:
      self.reset()
      self.side, self.start_ns = side, now

    capped = now - self.start_ns >= BRIDGE_MAX_S * 1e9
    if len(desire_state) > side and desire_state[side] > DESIRE_HOLD:
      if self.above_since_ns is None:
        self.above_since_ns = now
      if now - self.above_since_ns >= PEAK_MIN_S * 1e9:
        self.peaked = True
    else:
      self.above_since_ns = None
      if self.peaked or capped:
        self.released = True
    return 0 if self.released else side
