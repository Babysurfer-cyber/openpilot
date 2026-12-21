from dataclasses import dataclass, field
from collections import deque

import numpy as np
from openpilot.common.realtime import DT_MDL

from openpilot.selfdrive.controls.lib.cutin_helpers import is_corner_track_id, is_stable_corner_track_id

from .lane_math import calculate_lane_width
from .hysteresis import ExistCounter


# A side radar object must stay away this long before the side counts as free again.
SIDE_OBJECT_RELEASE_S = 0.3

# ms-xy1.0: carrot-wip 759cb3f37. A vehicle that just left the blind spot can release the BSD hold early only when
# the same close corner-radar track is consistently pulling away and no other side object is unsafe.
SIDE_BSD_RECEDING_MIN_VREL = 3.0
SIDE_BSD_RECEDING_START_MAX_DREL = 6.0
SIDE_BSD_RECEDING_CLEAR_MIN_DREL = 5.0
SIDE_BSD_RECEDING_MIN_DREL_GAIN = 1.0
SIDE_BSD_RECEDING_CONFIRM_SEC = 0.25
SIDE_BSD_RECEDING_MAX_DREL_STEP_BACK = 0.25
SIDE_LEAD_CLOSE_DREL = 5.0
SIDE_LEAD_MIN_GAP_BASE = 6.0
SIDE_LEAD_MIN_GAP_TIME = 0.30
SIDE_LEAD_MIN_GAP_MAX = 12.0
SIDE_LEAD_PROJECT_SEC = 1.5
SIDE_LEAD_TTC_MIN_CLOSING = 0.5
SIDE_LEAD_TTC_NEAR_MARGIN = 6.0


def car_state_receipt_fresh(sm, now: float) -> bool:
  """Check the CarState transport independently of its per-sensor health."""
  received = sm.recv_time["carState"]
  return sm.all_valid(["carState"]) and 0.0 < received <= now < received + 0.1


def side_bsd_data_valid(carstate, side: str, *, car_state_fresh: bool = True) -> bool:
  """Whether the required sensors on the specified side can report a clear lane."""
  if not getattr(carstate, "bsdDataMonitorAvailable", False):
    return True
  if not car_state_fresh or not carstate.canValid:
    return False
  if side == "left":
    return bool(carstate.leftBsdStockValid and carstate.leftBsdCornerValid)
  return bool(carstate.rightBsdStockValid and carstate.rightBsdCornerValid)


@dataclass
class SideState:
  name: str  # "left" / "right"

  # lane/edge distances
  lane_width: float = 0.0
  lane_width_diff: float = 0.0
  dist_to_edge: float = 0.0
  dist_to_edge_far: float = 0.0

  # current lane prob (ego lane line prob on that side)
  cur_prob: float = 1.0
  current_lane_missing: bool = False

  # counters
  lane_exist_count: ExistCounter = field(default_factory=lambda: ExistCounter(0.2))
  lane_width_count: ExistCounter = field(default_factory=lambda: ExistCounter(0.2))
  edge_count: ExistCounter = field(default_factory=lambda: ExistCounter(0.2))

  # availability
  lane_available: bool = False
  edge_available: bool = False

  # smoothing
  lane_width_queue: deque = field(default_factory=lambda: deque(maxlen=int(1.0 / DT_MDL)))

  # lane line info
  lane_line_info_raw: int = 0
  lane_line_info_mod: int = 0
  last_lane_line_mod: int = 0
  lane_line_info_edge_detect: bool = False

  # transitions
  lane_available_last: bool = False
  edge_available_last: bool = False
  lane_available_trigger: bool = False
  lane_appeared: bool = False

  # obstacles
  object_detected_count: int = 0
  side_object_detected: bool = False

  # BSD hold (after detection)
  bsd_hold_counter: int = 0
  bsd_detected_now: bool = False
  bsd_receding_track_id: int = -1
  bsd_receding_frames: int = 0
  bsd_receding_start_d_rel: float = 0.0
  bsd_receding_last_d_rel: float = 0.0

  # computed lane change availability (includes BSD+object)
  lane_change_available_geom: bool = False
  lane_change_available: bool = False
  lane_change_available_last: bool = False
  lane_change_available_released: bool = False
  lane_width_sum: float = 0.0

  def update_lane_geometry(self,
                           lane_outer, lane_outer_prob,
                           lane_current,
                           road_edge,
                           cur_prob: float):
    lane_w, dist_edge, dist_edge_far, lane_valid = calculate_lane_width(
      lane_outer, lane_outer_prob, lane_current, road_edge
    )

    self.lane_exist_count.update(bool(lane_valid))

    # running mean (O(1))
    if len(self.lane_width_queue) == self.lane_width_queue.maxlen:
      self.lane_width_sum -= self.lane_width_queue.popleft()
    self.lane_width_queue.append(lane_w)
    self.lane_width_sum += lane_w
    self.lane_width = self.lane_width_sum / len(self.lane_width_queue)

    self.lane_width_diff = (self.lane_width_queue[-1] - self.lane_width_queue[0]) if len(self.lane_width_queue) >= 2 else 0.0

    self.dist_to_edge = float(dist_edge)
    self.dist_to_edge_far = float(dist_edge_far)

    min_lane_width = 2.5
    self.lane_width_count.update(self.lane_width > min_lane_width)
    self.edge_count.update(self.dist_to_edge > min_lane_width)

    available_count = int(0.2 / DT_MDL)
    self.lane_available = self.lane_width_count.counter > available_count
    self.edge_available = (self.edge_count.counter > available_count) and (self.dist_to_edge_far > min_lane_width)

    self.cur_prob = float(cur_prob)
    self.current_lane_missing = self.cur_prob < 0.3

  def update_lane_line_info(self, lane_line_info_raw: int):
    self.lane_line_info_raw = int(lane_line_info_raw)
    mod = self.lane_line_info_raw % 10
    # edge_detect: true on the transition into an allowed 0/5 lane-line type.
    self.lane_line_info_edge_detect = (mod in (0, 5)) and (self.last_lane_line_mod not in (0, 5))
    self.last_lane_line_mod = mod
    self.lane_line_info_mod = mod

  def update_obstacles(self,
                       v_ego: float,
                       radar_obj,           # radarState.leadLeft / leadRight
                       blindspot: bool,      # carstate.leftBlindspot/rightBlindspot
                       ignore_bsd: bool,
                       bsd_hold_sec: float = 2.0,
                       radar_objects=()):
    # object_detected from side radar.
    if radar_obj is not None and radar_obj.status:
      d = radar_obj.dRel
      v = radar_obj.vLead
      side_object_dist = d + v * 4.0
    else:
      side_object_dist = 255.0

    object_detected = side_object_dist < (v_ego * 3.0)
    if object_detected:
      self.object_detected_count = max(1, self.object_detected_count + 1)
    else:
      self.object_detected_count = min(-1, self.object_detected_count - 1)

    self.side_object_detected = self.object_detected_count > int(-SIDE_OBJECT_RELEASE_S / DT_MDL)

    # Hold BSD detection for a short period after it is observed.
    self.bsd_detected_now = bool(blindspot)
    if self.bsd_detected_now and not ignore_bsd:
      self.bsd_hold_counter = int(bsd_hold_sec / DT_MDL)
      self._reset_bsd_receding_track()
    else:
      self.bsd_hold_counter = max(0, self.bsd_hold_counter - 1)
      corner_objects = tuple(obj for obj in (radar_objects or ()) if self._is_corner_radar_object(obj))
      if not ignore_bsd and self.bsd_hold_counter > 0 and self._bsd_receding_release_ready(v_ego, corner_objects):
        self.bsd_hold_counter = 0
      elif self.bsd_hold_counter == 0:
        self._reset_bsd_receding_track()

  def _reset_bsd_receding_track(self):
    self.bsd_receding_track_id = -1
    self.bsd_receding_frames = 0
    self.bsd_receding_start_d_rel = 0.0
    self.bsd_receding_last_d_rel = 0.0

  @staticmethod
  def _lead_float(radar_obj, name: str, default: float = 0.0) -> float:
    try:
      return float(getattr(radar_obj, name))
    except (AttributeError, TypeError, ValueError):
      return default

  @classmethod
  def _is_corner_radar_object(cls, radar_obj) -> bool:
    if not bool(getattr(radar_obj, "status", False)):
      return False
    if str(getattr(radar_obj, "radarSource", "")).startswith("corner"):
      return True
    track_id = int(cls._lead_float(radar_obj, "radarTrackId", -1.0))
    return is_corner_track_id(track_id) or is_stable_corner_track_id(track_id)

  def _side_lead_is_unsafe(self, v_ego: float, radar_obj) -> bool:
    # carrot-wip side-lead check, used here only to keep the early BSD release conservative.
    if radar_obj is None or not getattr(radar_obj, "status", False):
      return False
    d_rel = self._lead_float(radar_obj, "dRel", 255.0)
    if not 0.1 < d_rel < 160.0:
      return False
    v_lead = self._lead_float(radar_obj, "vLead", v_ego)
    v_rel = self._lead_float(radar_obj, "vRel", v_lead - v_ego)
    v_ego = max(0.0, float(v_ego))
    if d_rel <= SIDE_LEAD_CLOSE_DREL:
      return True
    min_gap = float(np.clip(v_ego * SIDE_LEAD_MIN_GAP_TIME, SIDE_LEAD_MIN_GAP_BASE, SIDE_LEAD_MIN_GAP_MAX))
    closing_speed = max(0.0, -v_rel)
    if closing_speed > SIDE_LEAD_TTC_MIN_CLOSING:
      ttc = d_rel / closing_speed
      ttc_limit = float(np.interp(v_ego, [0.0, 15.0, 30.0], [2.0, 3.0, 3.5]))
      near_enough = d_rel < max(min_gap + SIDE_LEAD_TTC_NEAR_MARGIN, v_ego * 1.2)
      if near_enough and ttc < ttc_limit:
        return True
      if d_rel + v_rel * SIDE_LEAD_PROJECT_SEC < min_gap:
        return True
    return d_rel < min_gap and v_rel < 1.0

  def _bsd_receding_release_ready(self, v_ego: float, radar_objects) -> bool:
    candidates = []
    for radar_obj in radar_objects:
      track_id = int(self._lead_float(radar_obj, "radarTrackId", -1.0))
      d_rel = self._lead_float(radar_obj, "dRel", 255.0)
      v_rel = self._lead_float(radar_obj, "vRel", self._lead_float(radar_obj, "vLead", v_ego) - v_ego)
      continuing = track_id == self.bsd_receding_track_id
      if (track_id >= 0 and v_rel >= SIDE_BSD_RECEDING_MIN_VREL and 0.1 < d_rel < 160.0
          and (continuing or d_rel <= SIDE_BSD_RECEDING_START_MAX_DREL)):
        candidates.append((not continuing, d_rel, track_id, radar_obj))

    if not candidates:
      self._reset_bsd_receding_track()
      return False

    _, d_rel, track_id, selected = min(candidates, key=lambda candidate: candidate[:3])
    # Never use one receding vehicle to clear another unsafe side object.
    unsafe_other = any(int(self._lead_float(obj, "radarTrackId", -1.0)) != track_id and self._side_lead_is_unsafe(v_ego, obj)
                       for obj in radar_objects)
    distance_continuous = (track_id == self.bsd_receding_track_id
                           and d_rel >= self.bsd_receding_last_d_rel - SIDE_BSD_RECEDING_MAX_DREL_STEP_BACK)
    if unsafe_other or not distance_continuous:
      self.bsd_receding_track_id = track_id
      self.bsd_receding_frames = 1
      self.bsd_receding_start_d_rel = d_rel
    else:
      self.bsd_receding_frames += 1
    self.bsd_receding_last_d_rel = d_rel

    required_frames = 1 + int(SIDE_BSD_RECEDING_CONFIRM_SEC / DT_MDL)
    return (not unsafe_other and not self._side_lead_is_unsafe(v_ego, selected)
            and self.bsd_receding_frames >= required_frames
            and d_rel >= SIDE_BSD_RECEDING_CLEAR_MIN_DREL
            and d_rel - self.bsd_receding_start_d_rel >= SIDE_BSD_RECEDING_MIN_DREL_GAIN)

  def compute_lane_change_available(self, lane_line_info_lt_20: bool, ignore_bsd: bool):
    # geometric availability
    self.lane_change_available_geom = (self.lane_available or self.edge_available) and lane_line_info_lt_20

    # Include BSD/object checks in final lane-change availability.
    bsd_active = (self.bsd_hold_counter > 0) and (not ignore_bsd)
    self.lane_change_available = self.lane_change_available_geom and (not self.side_object_detected) and (not bsd_active)
    self.lane_change_available_released = self.lane_change_available and not self.lane_change_available_last

  def update_triggers(self):
    # Preserve the existing lane_available_trigger behavior.
    self.lane_available_trigger = False
    if self.lane_width_diff > 0.8 and (self.lane_width < self.dist_to_edge):
      self.lane_available_trigger = True

    # Use >= so the appeared state is not missed after the threshold.
    # Limit distant edges so intersections do not over-trigger lane_appeared.
    appeared_now = self.lane_exist_count.counter >= int(0.2 / DT_MDL)
    self.lane_appeared = (self.lane_appeared or appeared_now) and (self.dist_to_edge < 4.0)

  def commit_last(self):
    self.lane_available_last = self.lane_available
    self.edge_available_last = self.edge_available
    self.lane_change_available_last = self.lane_change_available
