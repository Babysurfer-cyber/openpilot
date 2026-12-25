"""AutoOvertake mode 2: one prompt sound when the driver's steering torque is requested.

modelV2.meta.autoOvertakeState 4 (left torque request) and 5 (right torque request) are shown only while the request
waits for the driver's approval with every check passing. The turn signal stays off then (it lights only after the
approval) and the lane-change FSM stays off; the HUD label, the "Steer ... to Start" prompt and center steer icon
(lane_change_alert.overtake_request_event, auto_overtake_hud::waiting_steer_direction) and the cluster's blinking lane
show it. This adds the existing prompt sound (EventName.audioPrompt) once:
- on the model frame the state enters 4 or 5 (from any other value), and
- at most once per REPEAT_MIN_S per direction, so a request that drops and comes back (a car briefly in the gap,
  a withdrawn approval) does not sound again and again.
A lost or invalid modelV2 forgets the previous state, so a request still shown when it comes back counts as new
(the per-direction interval still applies). Display/sound only: nothing here feeds control.
Mode 3 (states 6/7) is a silent message and never sounds.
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
    self.since = {"left": REPEAT_MIN_S, "right": REPEAT_MIN_S}

  def update(self, model_ok: bool, model_updated: bool, meta) -> bool:
    """Called every selfdrived cycle. True on the frame the prompt should sound."""
    for side in self.since:
      self.since[side] = min(REPEAT_MIN_S, self.since[side] + self.dt)
    if not model_ok:
      self.state_last = None
      return False
    if not model_updated:
      return False
    state = as_int(getattr(meta, "autoOvertakeState", 0))
    entered = state in REQUEST_STATES and state != self.state_last
    self.state_last = state
    if not entered:
      return False
    side = REQUEST_STATES[state]
    if self.since[side] < REPEAT_MIN_S:
      return False
    self.since[side] = 0.0
    return True
