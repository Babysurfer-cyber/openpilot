"""One cue per torque request. Mode 2 keeps its per-side cooldown across brief gaps.
Ordinary and ATC requests use the final start gates reported by DesireHelper.
"""
from openpilot.common.realtime import DT_CTRL

REQUEST_STATES = {4: "left", 5: "right"}
REPEAT_MIN_S = 10.0


def as_int(value) -> int:
  return int(getattr(value, 'raw', value))


class OvertakeTorqueAnnouncer:
  def __init__(self, dt: float = DT_CTRL):
    self.dt = dt
    self.state_last: int | None = None
    self.pending_direction = 0
    self.since = {"left": REPEAT_MIN_S, "right": REPEAT_MIN_S}

  def update(self, model_ok: bool, model_updated: bool, meta, prompt: bool = True) -> bool:
    """Called every selfdrived cycle. True on the frame the prompt should sound."""
    for side in self.since:
      self.since[side] = min(REPEAT_MIN_S, self.since[side] + self.dt)
    if not model_ok:
      self.state_last = None
      self.pending_direction = 0
      return False
    if not model_updated:
      return False
    # log.LaneChangeState: 0 off, 1 preLaneChange. Keep the latch across temporary
    # waits in the same maneuver, including directionless preparation frames.
    phase = as_int(getattr(meta, "laneChangeState", 0))
    if phase != 1:
      self.pending_direction = 0
    if phase == 1 and prompt and getattr(meta, "laneChangeTorqueRequired", False):
      direction = as_int(meta.laneChangeDirection)
      if direction in (1, 2) and direction != self.pending_direction:
        self.pending_direction = direction
        self.state_last = None
        return True
    state = as_int(getattr(meta, "autoOvertakeState", 0)) if prompt and phase == 0 else 0
    entered = state in REQUEST_STATES and state != self.state_last
    self.state_last = state
    if not entered:
      return False
    side = REQUEST_STATES[state]
    if self.since[side] < REPEAT_MIN_S:
      return False
    self.since[side] = 0.0
    return True
