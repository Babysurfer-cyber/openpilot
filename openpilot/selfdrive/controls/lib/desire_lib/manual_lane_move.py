"""The driver crosses the line by hand while a one-touch lane change is still waiting to start.

One tap is one lane. A waiting one-touch (no start yet: solid line, blind spot, lane data ...) must end when the driver
makes the lane change alone, and must not start while the car is already on the line: the model then takes the request
from the new lane and changes a second one.

ManualBoundaryCrossing (desire_helper.py) needs a line probability over 0.5 on every frame. On the road the model
lines fall to 0.01-0.2 while the car straddles the line, so it saw none of the manual crossings in the logs of
229 one-touch taps: some taps started a change after the crossing or in the middle of it, and the car went on to a second
lane or the driver had to countersteer.

- crossing: the driver has steered toward the target line and the car is on it: within ON_LINE_M, or within NEAR_LINE_M
  after moving MOVED_M toward it (the line position stays usable at a low probability). It holds the start. HOLD_FRAMES
  in a row latch it, because the lines are relabeled around the crossing and the distance alone looks like a car back in
  its lane. A car that only runs close to the line, without the driver, is not held.
- crossed: the opposite line is confident again and close: it is the line the car went over. After a latch the car is then
  in the near half of the new lane; without one the line must be within CROSSED_M after having been FAR_M away.
- back in the lane: the car is still in the half on the target side, BACK_M from the line. This releases the latch.
"""
from collections import deque
import math

ON_LINE_M = 0.6      # the car body reaches about 0.95 m from its center: well over the line
NEAR_LINE_M = 0.9
MOVED_M = 0.3
HISTORY_FRAMES = 30  # 1.5 s at 20 Hz: the driver often steers first and taps next
HOLD_FRAMES = 2
FAR_M = 2.0          # the opposite line this far away: the car has moved toward the target lane
CROSSED_M = 1.0
HALF_LANE_M = 1.5    # after a latch: the crossed line this close and closer than the next one
CONFIRM_FRAMES = 2
MIN_LINE_PROB = 0.5
BACK_M = 1.0


class ManualLaneMove:
  def __init__(self):
    self.history = {"left": deque(maxlen=HISTORY_FRAMES), "right": deque(maxlen=HISTORY_FRAMES)}
    self.pushed = {"left": deque(maxlen=HISTORY_FRAMES), "right": deque(maxlen=HISTORY_FRAMES)}
    self.lines = None
    self.reset()

  def reset(self):
    """No waiting one-touch. The distance history goes on."""
    self.direction = None
    self.crossing = False
    self.latched = False
    self.armed = False
    self.hold_frames = 0
    self.crossed_frames = 0
    self.back_frames = 0

  def observe(self, modeldata, carstate):
    """Every frame: distances (m) and probabilities of the two lines of the ego lane, and the driver's steering."""
    self.lines = None
    lines, probs = getattr(modeldata, "laneLines", ()), getattr(modeldata, "laneLineProbs", ())
    if len(lines) > 2 and len(probs) > 2 and len(lines[1].y) and len(lines[2].y):
      left, right = -float(lines[1].y[0]), float(lines[2].y[0])
      p_left, p_right = float(probs[1]), float(probs[2])
      if all(math.isfinite(v) for v in (left, right, p_left, p_right)):
        self.lines = {"left": (left, p_left), "right": (right, p_right)}
    for side, distances in self.history.items():
      if self.lines is None:
        distances.clear()
      else:
        distances.append(self.lines[side][0])
    self.pushed["left"].append(bool(carstate.steeringPressed and carstate.steeringTorque > 0))
    self.pushed["right"].append(bool(carstate.steeringPressed and carstate.steeringTorque < 0))

  def update(self, direction):
    """A one-touch toward direction is waiting. Return True on the frame the driver's crossing is confirmed."""
    if direction != self.direction:
      self.reset()
      self.direction = direction
    if direction not in ("left", "right"):
      return False
    if self.lines is None:
      self.crossing = self.latched
      self.hold_frames = self.crossed_frames = self.back_frames = 0
      return False
    target, p_target = self.lines[direction]
    opposite, p_opposite = self.lines["right" if direction == "left" else "left"]

    moved = max(self.history[direction]) - target
    on_line = any(self.pushed[direction]) and (target < ON_LINE_M or (target < NEAR_LINE_M and moved >= MOVED_M))
    self.hold_frames = self.hold_frames + 1 if on_line else 0
    self.latched = self.latched or self.hold_frames >= HOLD_FRAMES
    self.armed = self.armed or self.latched or opposite >= FAR_M

    crossed = self.armed and 0.0 < opposite <= CROSSED_M
    if self.latched:
      crossed = 0.0 < opposite < min(target, HALF_LANE_M)
    self.crossed_frames = self.crossed_frames + 1 if crossed and p_opposite > MIN_LINE_PROB else 0
    back = BACK_M <= target <= opposite and min(p_target, p_opposite) > MIN_LINE_PROB
    self.back_frames = self.back_frames + 1 if back else 0
    if self.back_frames >= CONFIRM_FRAMES:
      self.latched = self.armed = False
    self.crossing = self.latched or on_line
    if self.crossed_frames >= CONFIRM_FRAMES:
      self.reset()
      self.direction = direction
      return True
    return False
