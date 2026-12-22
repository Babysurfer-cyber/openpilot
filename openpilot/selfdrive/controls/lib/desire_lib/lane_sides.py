"""How many same-direction lanes lie left and right of ego: a leaky sum of camera evidence per side.

LanePosition cuts every measurement at a fixed limit (line probability 0.5, lane width 2.5 / 3.0 m), so one short dip
of the outer line probability already loses the lane beside ego, and a lane number of 3 or more has no source at
all. Here each measurement only adds evidence for "no lane", "one lane" and "two or more lanes" on its side:

  space   between the ego line and the road edge of that side (driving model, 18.75 m ahead)
  outer   probability of the line beyond the ego line (driving model)
  line    color and type of the ego line (OEM front camera)

The evidence of a side is averaged with EVIDENCE_TAU_S: consecutive frames see the same picture, so a long look counts
as EVIDENCE_WEIGHT looks, not as hundreds. The stock navigation's lane count of the road (0x4B4 MAP_LANE_COUNT) then
weighs the pairs (left, right) by left + 1 + right. It never decides alone: it is wrong on 1 road in 5, mostly around
exits, pocket lanes and in the city. A confirmed line crossing moves one lane from one side to the other.

The tables are log likelihoods measured on 292 camera frames of 24 drives of this car (day, night, rain, highway,
national road, city) whose lanes were counted by eye. They are rounded, and 0 is the best explanation of a reading.
The estimate lags by about 2 s where a lane opens or ends (merges, gores, pocket lanes, intersections).

Outputs, each unknown unless its probability passes a limit:
  exists(side)   a same-direction lane beside ego on that side: True, False or None (SIDE_CONFIDENCE)
  lane           lane number from the left (1 = leftmost), 0 when unknown (LANE_CONFIDENCE)
  lane_min       the lane number is at least this (1..3), also when the number itself is unknown (SIDE_CONFIDENCE)
A shoulder, a gore area and oncoming lanes are not lanes. Every value is decision input only; nothing is actuated.
"""
import math

import numpy as np

from openpilot.common.realtime import DT_MDL

LEFT, RIGHT = 0, 1
MAX_SIDE_LANES = 5               # lanes counted per side; the last class is "this many or more"
EDGE_INDEX = 10                  # ModelConstants.X_IDXS[10] = 18.75 m
MIN_EGO_LINE_PROB = 0.3          # below this the ego line position is not used
MIN_SPEED_MS = 1.0               # evidence is neither added nor forgotten while standing
EVIDENCE_TAU_S = 2.0
EVIDENCE_WEIGHT = 2.0
SIDE_CONFIDENCE = 0.95
LANE_CONFIDENCE = 0.94           # two or more lanes on the left are told apart by the map count alone: 0.949 at most
LANE_AGREES = 0.5                # a lane number of another source is kept from this probability on
CROSSED_LINE_EVIDENCE = -4.0     # "no lane" on the side ego has just come from

# Rows: no lane, one lane, two or more lanes. Columns: bins of the reading.
SPACE_BINS_M = (1.5, 2.3, 3.2, 3.9, 4.6, 5.3, 6.0, 6.7, 7.4)
SPACE = {
  # Left: an undivided road has a yellow center line and a road edge beyond the oncoming lanes.
  LEFT: ((0.0, 0.0, -1.0, -2.0, -2.0, -1.5, -1.5, -1.5, -2.5, -3.0),
         (-4.5, -3.0, 0.0, 0.0, 0.0, 0.0, -0.5, -1.5, -2.0, -2.5),
         (-4.5, -3.5, -2.0, -2.5, -2.5, -1.5, 0.0, 0.0, 0.0, 0.0)),
  RIGHT: ((0.0, 0.0, 0.0, -1.0, -2.5, -3.0, -3.5, -3.5, -3.5, -3.5),
          (-4.5, -3.0, -1.0, 0.0, 0.0, 0.0, -0.5, -1.0, -1.5, -2.0),
          (-4.5, -3.5, -2.5, -2.0, -1.5, -1.0, 0.0, 0.0, 0.0, 0.0)),
}
OUTER_BINS = (0.05, 0.25, 0.5, 0.7)
OUTER = {
  LEFT: ((0.0, 0.0, -1.0, -1.0, -1.0), (-2.0, -0.5, 0.0, 0.0, 0.0), (-2.0, -0.5, 0.0, 0.0, 0.0)),
  RIGHT: ((0.0, -1.0, -1.0, -2.0, -2.0), (-2.0, 0.0, 0.0, 0.0, 0.0), (-2.0, 0.0, 0.0, 0.0, 0.0)),
}
# Columns: boundary (yellow and not dashed, road edge, barrier), dashed or blue, white solid, anything else.
LINE = {
  LEFT: ((0.0, -3.0, 0.0, 0.0), (-4.5, 0.0, 0.0, -1.0), (-4.5, 0.0, -1.5, -1.0)),
  RIGHT: ((0.0, -2.5, 0.0, 0.0), (-2.5, 0.0, -1.5, -1.0), (-2.5, 0.0, -3.0, -1.0)),
}
# P(map lane count - real lane count). Anything else: MAP_OTHER.
MAP_HIGHWAY = {0: 0.78, 1: 0.12, 2: 0.04, 3: 0.015, -1: 0.03, -2: 0.008}
MAP_GENERAL = {0: 0.72, 1: 0.08, 2: 0.02, -1: 0.12, -2: 0.02}
MAP_OTHER = 0.004

LINE_BOUNDARY, LINE_DASHED, LINE_SOLID, LINE_OTHER = range(4)


def _per_count(table) -> np.ndarray:
  """[reading bin][lanes on the side]: counts above two share the row "two or more"."""
  rows = np.array(table)
  return np.vstack([rows, np.repeat(rows[2:], MAX_SIDE_LANES - 2, axis=0)]).T


_SPACE = {side: _per_count(table) for side, table in SPACE.items()}
_OUTER = {side: _per_count(table) for side, table in OUTER.items()}
_LINE = {side: _per_count(table) for side, table in LINE.items()}
_TOTAL = np.arange(MAX_SIDE_LANES + 1)[:, None] + np.arange(MAX_SIDE_LANES + 1)[None, :] + 1


def _map_prior(count: int, highway: bool) -> np.ndarray:
  errors = MAP_HIGHWAY if highway else MAP_GENERAL
  return np.array([[errors.get(count - total, MAP_OTHER) for total in row] for row in _TOTAL.tolist()])


def line_class(raw: int) -> int:
  """raw: OEM color * 10 + type (lane_position.py), -1 when the camera has no line."""
  raw = int(raw)
  if raw < 0:
    return LINE_OTHER
  color, kind = raw // 10, raw % 10
  if kind in (3, 8):
    return LINE_BOUNDARY
  if color == 3 or (color > 0 and kind in (0, 5)):
    return LINE_DASHED
  if color == 2:
    return LINE_BOUNDARY
  return LINE_SOLID if color == 1 and kind == 1 else LINE_OTHER


class LaneSides:
  def __init__(self) -> None:
    self._priors: dict[tuple[int, bool], np.ndarray] = {}
    self._keep = math.exp(-DT_MDL / EVIDENCE_TAU_S)
    self.reset()

  def reset(self) -> None:
    self._evidence = [np.zeros(MAX_SIDE_LANES + 1), np.zeros(MAX_SIDE_LANES + 1)]
    self._map = (0, False)
    self._judge()

  def crossed(self, direction: str) -> None:
    """Ego has crossed the line toward direction ("left" or "right") into the next lane."""
    ahead, behind = (LEFT, RIGHT) if direction == "left" else (RIGHT, LEFT)
    gone, come = self._evidence[ahead], self._evidence[behind]
    self._evidence[ahead] = np.append(gone[1:], gone[-1])
    moved = np.append(come[0], come[:-1])
    moved[0] = come.max() + CROSSED_LINE_EVIDENCE
    self._evidence[behind] = moved
    self._judge()

  def update(self, modeldata, carstate, map_lane_count: int, highway: bool) -> None:
    """map_lane_count: 0x4B4 MAP_LANE_COUNT, 0 when not valid. highway: 0x4A3 navLinkClass 1..3."""
    if float(getattr(carstate, "vEgo", 0.0)) > MIN_SPEED_MS:
      for side, reading in enumerate(self._readings(modeldata, carstate)):
        self._evidence[side] = self._keep * self._evidence[side] + (1.0 - self._keep) * EVIDENCE_WEIGHT * reading
    self._map = (map_lane_count, highway)
    self._judge()

  def _judge(self) -> None:
    joint = self._evidence[LEFT][:, None] + self._evidence[RIGHT][None, :]
    joint = np.exp(joint - joint.max())
    if self._map[0] > 0:
      if self._map not in self._priors:
        self._priors[self._map] = _map_prior(*self._map)
      joint = joint * self._priors[self._map]
    joint /= joint.sum()
    self.probability = (joint.sum(axis=1), joint.sum(axis=0))  # P(number of lanes) per side
    best = int(self.probability[LEFT].argmax())
    self.lane = best + 1 if best < MAX_SIDE_LANES and self.probability[LEFT][best] >= LANE_CONFIDENCE else 0

  def exists(self, side: int) -> bool | None:
    none = float(self.probability[side][0])
    return True if none <= 1.0 - SIDE_CONFIDENCE else False if none >= SIDE_CONFIDENCE else None

  @property
  def lane_min(self) -> int:
    left = self.probability[LEFT]
    return next((lanes + 1 for lanes in (2, 1) if float(left[lanes:].sum()) >= SIDE_CONFIDENCE), 1)

  def agrees(self, lane: int) -> bool:
    return 1 <= lane <= MAX_SIDE_LANES and float(self.probability[LEFT][lane - 1]) >= LANE_AGREES

  @property
  def summary(self) -> str:
    return "L{:.0f}% R{:.0f}%".format(*(100.0 * (1.0 - float(p[0])) for p in self.probability))

  def _readings(self, modeldata, carstate) -> list[np.ndarray]:
    lines, probs = getattr(modeldata, "laneLines", ()), getattr(modeldata, "laneLineProbs", ())
    edges = getattr(modeldata, "roadEdges", ())
    model_ok = len(lines) >= 4 and len(probs) >= 4 and len(edges) >= 2
    oem_ok = bool(getattr(carstate, "laneLineInfoValid", False))
    readings = []
    # model y: left negative, right positive
    for side, sign, ego, outer, name in ((LEFT, -1.0, 1, 0, "leftLaneLine"), (RIGHT, 1.0, 2, 3, "rightLaneLine")):
      reading = np.zeros(MAX_SIDE_LANES + 1)
      if model_ok and float(probs[ego]) > MIN_EGO_LINE_PROB:
        space, beyond = sign * (_y(edges[side]) - _y(lines[ego])), float(probs[outer])
        if math.isfinite(space) and math.isfinite(beyond):
          reading = _SPACE[side][int(np.searchsorted(SPACE_BINS_M, space))] + \
            _OUTER[side][int(np.searchsorted(OUTER_BINS, beyond))]
      if oem_ok:
        reading = reading + _LINE[side][line_class(getattr(carstate, name, -1))]
      readings.append(reading - reading.max())
    return readings


def _y(line) -> float:
  ys = getattr(line, "y", ())
  return float(ys[EDGE_INDEX]) if len(ys) > EDGE_INDEX else math.nan
