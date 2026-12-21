"""When the ATC lane change voice (EventName.audioLaneChange) plays.

Before: it played when the navigation phase changed from "fork ... prepare" to "fork ...". The lane change starts
later than that or not at all: it waits for LaneChangeDelay and the turn signal to light, the right-side dashed-line
admission, the solid-line hold, a free target lane and BSD. An "atc left/right" lane change had no voice.

Now (re-evaluated from carrot-wip's update_atc_events): it plays once, on the model frame where a lane change
actually starts (modelV2.meta.laneChangeState off/preLaneChange -> laneChangeStarting), when the start is ATC's own:
- the current navigation request (carrotMan.atcType, " prepare" removed) is a fork, atc or turn in the direction of
  the change, and carrotMan is alive and valid;
- the ATC turn-signal request (modelV2.meta.atcBlinker) points in the direction of the change. desire_helper clears
  it when the driver's lever leads, so a driver's start is not announced as ATC's (carrot-wip has no such check).
A lost or invalid modelV2 forgets the previous state: a change already running when it comes back is not announced.
The "turn" voice (audioTurn) plays as before when a turn guidance appears after a non-turn one (atc_turn_audio).
A turn already made ("turn left/right done", carrot_serv with AtcTurnBlinkerOff 1) is not a turn guidance: ending a
turn is silent, and the next turn plays even when it follows the finished one directly.
"""
from openpilot.cereal import log

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

STARTS_FROM = (int(LaneChangeState.off), int(LaneChangeState.preLaneChange))
DIRECTION_NAMES = {int(LaneChangeDirection.left): "left", int(LaneChangeDirection.right): "right"}
# modelV2.meta.atcBlinker: 0 none, 1 left, 2 right
ATC_BLINKER = {"left": 1, "right": 2}


ATC_TURN_DONE_SUFFIX = " done"  # carrot/atc_guidance.py


def _is_turn(atc_type: str) -> bool:
  return "turn" in atc_type and not atc_type.endswith(ATC_TURN_DONE_SUFFIX)


def atc_turn_audio(atc_type: str, last: str) -> bool:
  """selfdrived's audioTurn condition for a changed carrotMan.atcType (after its "prepare" cases)."""
  return _is_turn(atc_type) and not _is_turn(last)


def as_int(value) -> int:
  # A received enum is a _DynamicEnum: it compares equal to its int but hashes by its name.
  return int(getattr(value, 'raw', value))


class AtcLaneChangeAnnouncer:
  def __init__(self):
    self.state_last = None

  def update(self, model_ok: bool, model_updated: bool, meta, carrot_ok: bool, atc_type: str) -> bool:
    """True on the model frame an ATC lane change starts.

    model_ok: modelV2 alive and valid; model_updated: a new modelV2 this cycle; carrot_ok: carrotMan alive and valid.
    """
    if not model_ok:
      self.state_last = None
      return False
    if not model_updated:
      return False
    state = as_int(meta.laneChangeState)
    started = state == int(LaneChangeState.laneChangeStarting) and self.state_last in STARTS_FROM
    self.state_last = state
    if not started or not carrot_ok:
      return False
    direction = DIRECTION_NAMES.get(as_int(meta.laneChangeDirection))
    if direction is None or as_int(meta.atcBlinker) != ATC_BLINKER[direction]:
      return False
    return atc_type.removesuffix(" prepare") in (f"fork {direction}", f"atc {direction}", f"turn {direction}")
