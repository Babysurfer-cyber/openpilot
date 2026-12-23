"""LaneChangeStrength: the model's lane-change steering, made stronger by the owner's percentage (100 = the model as is).

Models differ in how hard they pull into the next lane (Chronos 1.1 asks for about a quarter less lateral acceleration
than the earlier model) and no steering setting changes that. Only the lane-change part is scaled: the bend of the road
is taken from the shapes of the lane lines and road edges next to the car and is never scaled.

- Active only while the lane-change request runs (laneChangeStarting) and the driver is not steering.
- The lane-change part is not raised above MAX_LAT_ACCEL. This also bounds what a wrong road estimate can add.
- The usual curvature smoothing and the jerk and acceleration limits come after this and stay in force.
"""
import math

import numpy as np

from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.modeld.constants import ModelConstants

MAX_STRENGTH = 1.5
MAX_LAT_ACCEL = 1.0   # m/s^2, lane-change part only
GAIN_RATE = 1.5       # 1/s, on and off
ROAD_FIT_M = 30.      # the lines this far ahead matched the driven curvature best (logs)
MIN_SHAPES = 4        # of four lane lines and two road edges

LANE_CHANGE_DESIRES = (log.Desire.laneChangeLeft, log.Desire.laneChangeRight)


def _curvature_weights():
  """Least-squares weights that turn y(X_IDXS) into the curvature k of y = a + b*x + k*x^2/2."""
  x = np.array([x for x in ModelConstants.X_IDXS if x <= ROAD_FIT_M])
  return np.linalg.pinv(np.stack([np.ones_like(x), x, x ** 2 / 2], axis=1))[2]


ROAD_WEIGHTS = _curvature_weights()


def road_curvature(modeldata) -> float | None:
  """Curvature of the road at the car (1/m, same sign as desiredCurvature). The line shapes stay usable at the low
  probabilities seen while the car is on the line, and the median ignores a line that is drawn wrong."""
  shapes = []
  for line in (*modeldata.laneLines, *modeldata.roadEdges):
    y = np.array(list(line.y)[:len(ROAD_WEIGHTS)], dtype=float)
    if len(y) == len(ROAD_WEIGHTS) and np.all(np.isfinite(y)):
      shapes.append(float(ROAD_WEIGHTS @ y))
  return float(np.median(shapes)) if len(shapes) >= MIN_SHAPES else None


class LaneChangeStrength:
  def __init__(self):
    self.reset()

  def reset(self):
    self.gain = 1.
    self.road = None      # last good estimate
    self.road_seen = False

  def update(self, modeldata, new_model: bool, v_ego: float, driver_steering: bool, strength: float) -> float:
    """Every control frame with lateral control active: the desired curvature to follow."""
    target = modeldata.action.desiredCurvature
    changing = (modeldata.meta.laneChangeState == log.LaneChangeState.laneChangeStarting
                and modeldata.meta.desire in LANE_CHANGE_DESIRES and not driver_steering)
    goal = float(np.clip(strength, 1., MAX_STRENGTH)) if changing and math.isfinite(strength) else 1.
    if goal <= 1. and self.gain <= 1.:
      self.reset()
      return target

    if new_model or self.road is None:
      road = road_curvature(modeldata)
      self.road_seen = road is not None
      if road is not None:
        self.road = road
    if self.road is None:
      return target
    if not self.road_seen:
      goal = 1.

    step = GAIN_RATE * DT_CTRL
    self.gain = float(np.clip(goal, self.gain - step, self.gain + step))
    v_sq = max(v_ego, 1.) ** 2
    part = (target - self.road) * v_sq
    limit = max(abs(part), MAX_LAT_ACCEL)
    return target + (float(np.clip(part * self.gain, -limit, limit)) - part) / v_sq
