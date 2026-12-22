"""Offline lane-topology evidence for ATC and automatic overtaking.

A two-lane layout can be visible even when the measured lanes fall below the
existing target-space checks. This module has no caller in the control loop.
"""
from copy import copy
from dataclasses import dataclass
import math

import numpy as np

from openpilot.selfdrive.controls.lib.desire_lib.lane_number import (
  MAP_LANE_COUNT_RANGE, BusLane, BusOperation, LaneNumber, line_is_white,
)
from openpilot.selfdrive.controls.lib.desire_lib.lane_position import (
  LANE_LINE_MIN_PROB, SAMPLE_T, BusLaneMonitor, LanePosition, line_is_dashed, line_is_lane1_boundary,
)
from openpilot.selfdrive.modeld.constants import ModelConstants


# Inspect a profile in vehicle x at both the near end and beyond the original
# width sample. All boundaries are compared at the same x on curves.
PROFILE_T = np.linspace(0.0, 2.0 * SAMPLE_T, 5)
ROADS = (0, 1, 2, 3, 5)


@dataclass(frozen=True)
class SideEvidence:
  shape: str  # lane, edge, margin, uncertain, or conflict
  reason: str
  width_m: float | None = None
  shoulder_m: float | None = None


@dataclass(frozen=True)
class Topology:
  left: SideEvidence
  right: SideEvidence
  road_width_m: float | None
  reason: str


def _profile(line, x: np.ndarray) -> np.ndarray | None:
  if len(line.y) != len(ModelConstants.X_IDXS):
    return None
  # For these model messages all four lane lines and both edges use X_IDXS.
  y = np.interp(x, ModelConstants.X_IDXS, line.y)
  return y if np.isfinite(y).all() else None


def _stds(values, count: int) -> np.ndarray | None:
  if len(values) != count:
    return None
  result = np.asarray(tuple(values), dtype=float)
  return result if (np.isfinite(result) & (result > 0)).all() else None


def _side(inner: np.ndarray, outer: np.ndarray | None, edge: np.ndarray, ego_width: np.ndarray, *,
          inner_std: float, outer_std: float, edge_std: float, ego_std: float) -> SideEvidence:
  # Use outward-positive coordinates on either side.
  space = edge - inner
  clearance_error = inner_std + edge_std
  # The edge is closer to this stripe than to the next lane's expected outer
  # stripe even with the uncertainty. This is an edge classification, never a
  # minimum drivable lane width.
  if (space >= -clearance_error).all() and (space + clearance_error < ego_width - ego_std).all():
    tight = (space + clearance_error < (ego_width - ego_std) / 2).all()
    if outer is not None and ((outer - edge) > (outer_std + edge_std)).any():
      return SideEvidence("conflict", "outer stripe crosses road edge")
    if tight:
      return SideEvidence("edge", "road edge close to ego stripe", shoulder_m=float(space[2]))
    if outer is None:
      # Beyond the close-edge region the OEM must corroborate this margin.
      return SideEvidence("margin", "space below a locally observed lane", shoulder_m=float(space[2]))
  if outer is None:
    return SideEvidence("uncertain", "outer stripe not observed")
  width = outer - inner
  shoulder = edge - outer
  width_error = inner_std + outer_std
  shoulder_error = outer_std + edge_std
  measured = float(width[2]), float(shoulder[2])
  if (width <= width_error).any() or (shoulder < -shoulder_error).any():
    return SideEvidence("conflict", "stripe order and road edge disagree", *measured)
  # Test a marked neighbor against the locally observed ego lane. A taper or a
  # merge can match at one point, so require agreement across the profile.
  # The model reports uncertainty for y at the origin. Use it as a tolerance
  # for this shape comparison, without treating it as a calibrated road-edge
  # probability at each distance.
  if (np.abs(width - ego_width) > width_error + ego_std + np.ptp(ego_width)).any():
    return SideEvidence("uncertain", "width profile differs from ego lane", *measured)
  if (shoulder + shoulder_error >= np.minimum(width - width_error, ego_width - ego_std)).any():
    return SideEvidence("uncertain", "space beyond outer stripe", *measured)
  return SideEvidence("lane", "marked lane bounded by road edge", *measured)


def observe(model, speed: float) -> Topology:
  unknown = SideEvidence("uncertain", "missing vision evidence")
  if (len(model.laneLines) != 4 or len(model.roadEdges) != 2 or len(model.laneLineProbs) != 4
      or not math.isfinite(speed) or speed <= 0.0):
    return Topology(unknown, unknown, None, "model geometry unavailable")
  x = speed * PROFILE_T
  if x[-1] > ModelConstants.X_IDXS[-1]:
    return Topology(unknown, unknown, None, "profile outside model horizon")

  line_stds, edge_stds = _stds(model.laneLineStds, 4), _stds(model.roadEdgeStds, 2)
  if line_stds is None or edge_stds is None:
    return Topology(unknown, unknown, None, "model uncertainty unavailable")
  lines = [_profile(line, x) if math.isfinite(prob) and LANE_LINE_MIN_PROB < prob <= 1.0 else None
           for line, prob in zip(model.laneLines, model.laneLineProbs, strict=True)]
  ego_left, ego_right = lines[1:3]
  left_edge, right_edge = (_profile(edge, x) for edge in model.roadEdges)
  if ego_left is None or ego_right is None or left_edge is None or right_edge is None:
    return Topology(unknown, unknown, None, "ego stripes or edges unavailable")
  width = ego_right - ego_left
  ego_error = line_stds[1] + line_stds[2]
  total_width = float(right_edge[2] - left_edge[2])
  if not ego_left[0] < 0 < ego_right[0] or (width <= ego_error).any() or ((right_edge - left_edge) <= (width - ego_error)).any():
    return Topology(unknown, unknown, total_width, "unordered ego stripes or road edges")
  left_outer = -lines[0] if lines[0] is not None else None
  left = _side(-ego_left, left_outer, -left_edge, width, inner_std=line_stds[1],
               outer_std=line_stds[0], edge_std=edge_stds[0], ego_std=ego_error)
  right = _side(ego_right, lines[3], right_edge, width, inner_std=line_stds[2],
                outer_std=line_stds[3], edge_std=edge_stds[1], ego_std=ego_error)
  return Topology(left, right, total_width, "")


class LaneFusion:
  """Candidate road numbering using the unchanged LaneNumber confirmation and bus policy."""

  def __init__(self) -> None:
    self.lanes = LaneNumber()
    self.left_blue = BusLaneMonitor()
    self.right_blue = BusLaneMonitor()
    self.context: tuple[int, int, BusOperation, bool] | None = None
    self.last_model_ns = 0

  def update(self, position: LanePosition, model, car, fsm_state, fsm_direction, *,
             model_ns: int, bus_operation: BusOperation, apply_schedule: bool) -> tuple[Topology, str]:
    left_blue = self.left_blue.update(car.leftLaneLine)
    right_blue = self.right_blue.update(car.rightLaneLine)
    map_count = car.vehicleNaviMapLaneCount if car.vehicleNaviMapLaneCountValid else 0
    road = car.navLinkClass if car.navDataValid else -1
    context = (road, map_count, bus_operation, apply_schedule)
    # A new layout or a discontinuous sequence cannot inherit a confirmed
    # number. LaneNumber retains the original confirmation and crossing rules.
    if context != self.context or model_ns <= self.last_model_ns:
      self.lanes.reset()
    self.context, self.last_model_ns = context, model_ns
    topology = observe(model, car.vEgo)
    reason = topology.reason
    if road not in ROADS or road in (2, 3):
      reason = "road class stale or IC/JC"
    elif not MAP_LANE_COUNT_RANGE[0] <= map_count <= MAP_LANE_COUNT_RANGE[1]:
      reason = "map count unavailable"
    elif not car.canValid or not car.laneLineInfoValid:
      reason = "OEM lane data unavailable"
    elif left_blue or right_blue:
      reason = "bus lane evidence"
    elif position.in_lane1:
      reason = "existing lane 1"
    elif not line_is_white(car.leftLaneLine) or not line_is_dashed(car.leftLaneLine):
      reason = "left divider not white dashed"
    elif map_count != 2:
      reason = "two-lane topology not verified by map"
    elif topology.left.shape != "lane":
      reason = reason or "left lane not corroborated"
    elif position.right_lane_exists:
      reason = "visible right lane conflicts with two-lane layout"
    elif topology.right.shape != "edge":
      right_line = car.rightLaneLine
      oem_boundary = line_is_lane1_boundary(right_line) or (line_is_white(right_line) and not line_is_dashed(right_line))
      if topology.right.shape != "margin" or not oem_boundary:
        reason = reason or "right road boundary not corroborated"
    if not reason:
      candidate = copy(position)
      candidate.in_lane2 = True
      candidate.right_lane_exists = False  # The independently observed right edge encloses ego.
      position = candidate
      reason = "two-lane topology corroborated"
    self.lanes.update(position, model, car, fsm_state, fsm_direction,
                      bus_operation=bus_operation, apply_schedule=apply_schedule)
    # A tracked bus layout still has the original numbering semantics.
    if self.lanes.bus_lane == BusLane.PRESENT:
      reason = "bus lane evidence"
    return topology, reason


def numbering_gate(lanes: LaneNumber, side: int) -> tuple[str, str]:
  """("hold" | "block" | "", reason) for an ATC lane change toward side (1 left, 2 right), from the lane number and
  the map lane count alone. The candidate's own rule: the car judges with LaneContext.atc_lane_gate."""
  count, physical = lanes.map_lane_count, lanes.physical_lane
  if count == 0:
    return "hold", "map lane count unavailable"
  if count == 1:
    return "hold", "one-lane road (map)" + (", merging space on the right" if lanes.right_lane_seen else "")
  if physical == 0:
    return "hold", "ego lane unknown"
  if lanes.mismatch:
    return "hold", lanes.mismatch
  if side == 1 and physical == 1:
    return "block", "lane 1: no lane on the left"
  if side == 2 and physical == count:
    return "block", (f"lane {physical} of {count}: merge/pocket lane suspected on the right" if lanes.right_lane_seen
                     else f"lane {physical} of {count}: last lane (map)")
  return "", ""
