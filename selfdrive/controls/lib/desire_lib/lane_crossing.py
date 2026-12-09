"""Positive evidence that an executing lane change has crossed into the target lane.

ManualBoundaryCrossing (desire_helper.py) follows the crossed line continuously and needs a line probability over
0.5 on every frame. The driving model does not give that while the car straddles the line: the lane-line
probabilities fall to 0.01-0.15 and the lines are relabeled within 2-3 frames instead of moving through y = 0.
In log 00000da7 none of the four one-touch lane changes was detected that way.

What the model does show once it relabels the lines: the crossed line comes back, with confidence, close to the
car on the side opposite the lane change. For a left change laneLines[2] (the line right of the car) goes from
the original right line, left behind beyond FAR_M as the car moved left, to the crossed line within NEAR_M.

- Armed once that opposite-side line has been seen FAR_M or more away: the car has moved toward the target lane.
  Its probability is not required for arming, since it is low mid-change while the position stays continuous.
- Crossed after CONFIRM_FRAMES consecutive frames with that line within NEAR_M and a probability over
  MIN_LINE_PROB. A frame gap over MAX_FRAME_GAP_NS restarts the confirmation, not the arming.
- Log 00000da7, model time after laneChangeStarting: detected at 2.75 / 2.30 / 3.00 / 3.25 s; the blink hold
  (desire < 0.9) ended at 3.05 / 2.25 / 2.80 / 2.90 s.
"""
import math

FAR_M = 2.0
NEAR_M = 1.0
MIN_LINE_PROB = 0.5
CONFIRM_FRAMES = 2
MAX_FRAME_GAP_NS = 150_000_000


class LaneChangeCrossing:
  def __init__(self):
    self.reset()

  def reset(self):
    self.direction = None
    self.armed = False
    self.near_frames = 0
    self.timestamp_ns = 0
    self.crossed = False

  def begin(self, direction):
    """direction: 'left' or 'right'. Anything else leaves the detector idle."""
    self.reset()
    if direction in ("left", "right"):
      self.direction = direction

  def update(self, modeldata, direction):
    """Return True from the frame the crossing is confirmed until the next begin/reset."""
    if self.crossed or direction != self.direction or self.direction is None:
      return self.crossed

    try:
      timestamp = int(getattr(modeldata, "timestampEof", 0))
    except (TypeError, ValueError, OverflowError):
      timestamp = 0
    if not 0 < timestamp - self.timestamp_ns <= MAX_FRAME_GAP_NS:
      self.near_frames = 0
    self.timestamp_ns = timestamp

    # The line on the side opposite the change. Model coordinates: left negative, right positive.
    index, sign = (2, 1.0) if self.direction == "left" else (1, -1.0)
    lines = getattr(modeldata, "laneLines", ())
    probabilities = getattr(modeldata, "laneLineProbs", ())
    if len(lines) <= index or len(probabilities) <= index or not len(lines[index].y):
      self.near_frames = 0
      return False
    distance = sign * float(lines[index].y[0])
    probability = float(probabilities[index])
    if not (math.isfinite(distance) and math.isfinite(probability)):
      self.near_frames = 0
      return False

    if distance >= FAR_M:
      self.armed = True
    if self.armed and 0.0 < distance <= NEAR_M and probability > MIN_LINE_PROB:
      self.near_frames += 1
    else:
      self.near_frames = 0
    self.crossed = self.near_frames >= CONFIRM_FRAMES
    return self.crossed
