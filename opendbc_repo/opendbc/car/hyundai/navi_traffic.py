"""Road traffic ahead from the EV6 stock navigation (0x4BA PROFILE SHORT, type 16, kind 3).

While CarrotNavi gives no congestion, the driving screen shows it and Auto Mode adjusts the set speed by it
(selfdrive/carrot/navi_congestion_cruise.py). One frame describes at most two sections of the road ahead:

  VALUE_1 bit 0     1: the current level holds to the end of the ~4 km horizon (OFFSET 4000, DISTANCE 0)
  VALUE_1 bits 1-2  level at the car
  VALUE_1 bits 3-4  level of the next section
  OFFSET            m from the car to the start of the next section
  DISTANCE * 5      m from the car to the END of the next section (4000: the horizon end), 0 when not given

Levels: 0 unknown, 1 free, 2 slow, 3 jam. Evidence is log analysis only, not a vehicle test (44 recorded EV6 drives,
765 km): DISTANCE * 5 was never smaller than OFFSET in 882 frames, so it is an end, not a length. The median speed on
motorways was 90 / 62 / 31 km/h at levels 1 / 2 / 3. Of the road announced as jam 1 km ahead with a known level on
arrival, 83 % was jam and 96 % slow or jam by then.

A frame comes about every 30 s (at times minutes apart), so its distances are carried by the odometer. Road beyond
what the last frame described is unknown, never guessed. A SEGMENT reset (rerouting, or the periodic horizon rebuild
on motorways) voids the last frame: what it announced may lie on a road the car no longer takes.
Reversing keeps the odometer counting up; those few meters do not matter on a 4 km scale.
"""
from dataclasses import dataclass
import math

from opendbc.car.hyundai.navi_turn import (INVALID_OFFSET, INVALID_PATHS, ODOMETER_JITTER_M, PADDING, PROFILE_SHORT,
                                           ROUTE_MPP, ROUTE_SELECTED, SEGMENT, accepted_navigation_batch,
                                           position_live)

FACILITY_PROFILE_TYPE = 16
TRAFFIC_KIND = 3
HORIZON_M = 4000.0
DISTANCE_UNIT_M = 5.0
UNKNOWN_END_M = 100.0  # shown length of a next section sent without its end
FRAME_TIMEOUT_NS = 600_000_000_000  # the longest gap between two frames of one recorded drive was 605 s

LEVEL_UNKNOWN, LEVEL_FREE, LEVEL_SLOW, LEVEL_JAM = 0, 1, 2, 3


@dataclass
class NaviTrafficOutput:
  valid: bool = False  # stock navigation live and at least one traffic frame received; the levels may be unknown
  level: int = LEVEL_UNKNOWN  # at the car
  level_end: float = 0.0  # m ahead up to which `level` is known
  next_level: int = LEVEL_UNKNOWN  # of the section from level_end to next_end
  next_end: float = 0.0  # m ahead, 0 without a next section


def decode_traffic(offset, distance_field, value):
  """[(start, end, level)] in m from the car for one kind 3 frame, None for an unusable one."""
  if not 0 <= offset <= HORIZON_M:
    return None
  same, level, next_level = value & 1, (value >> 1) & 3, (value >> 3) & 3
  if same:
    return [(0.0, HORIZON_M, level)]
  end = distance_field * DISTANCE_UNIT_M if distance_field > 0 else min(offset + UNKNOWN_END_M, HORIZON_M)
  if end < offset or end > HORIZON_M:
    return None
  return [(0.0, float(offset), level), (float(offset), float(end), next_level)]


class NaviTraffic:
  def __init__(self):
    self.seen = {SEGMENT: 0, PROFILE_SHORT: 0}
    self.horizon = None  # (route state, path) of the last SEGMENT, None before the first one
    self.horizon_valid = True  # False after a reset, until a SEGMENT names a path again
    self.reset_time = 0
    self.received = False
    self.sections = []  # (start, end, level) on the odometer axis
    self.sections_time = 0
    self.last_distance = None
    self.output = NaviTrafficOutput()

  def _reset(self, now):
    self.sections = []
    self.reset_time = max(self.reset_time, now)

  def update(self, cp, distance, *, hda_fresh):
    now = cp._last_update_nanos
    out = self.output = NaviTrafficOutput()
    live = hda_fresh and position_live(cp, now)[0]
    if (not math.isfinite(distance) or
        (self.last_distance is not None and distance < self.last_distance - ODOMETER_JITTER_M)):
      self._reset(now)
    if not math.isfinite(distance):
      return out
    self.last_distance = distance
    if not live:
      self.sections = []

    packets = []
    for address, key in ((SEGMENT, "BYTE_1"), (PROFILE_SHORT, "PROSHORT_OFFSET")):
      state, values = cp.message_states.get(address), cp.vl_all.get(address, {})
      count = len(values.get(key, ()))
      if count and (state is None or count > len(state.timestamps) or any(len(v) != count for v in values.values())):
        self._reset(now)  # a horizon reset can hide in a burst whose receipts cannot be told apart
        return self._publish(out, distance, now, live)
      packets += [(t, address, p) for t, p in accepted_navigation_batch(cp, address, key, now) if t > self.seen[address]]
    # SEGMENT first at equal receipts: a frame received together with a reset belongs to the old horizon.
    packets.sort(key=lambda item: (item[0], item[1] != SEGMENT))
    for timestamp, address, payload in packets:
      self.seen[address] = max(self.seen[address], timestamp)
      if address == SEGMENT:
        self._segment(timestamp, payload)
      elif live:
        self._profile(timestamp, payload, distance)
    return self._publish(out, distance, now, live)

  def _segment(self, timestamp, payload):
    data = bytes(int(payload[f"BYTE_{i + 1}"]) & 0xFF for i in range(8))
    if data == PADDING:
      return
    raw = int.from_bytes(data, "little")
    horizon = ((raw >> 22) & 3, (raw >> 13) & 63)
    self.horizon_valid = (horizon[0] in (ROUTE_MPP, ROUTE_SELECTED) and horizon[1] not in INVALID_PATHS and
                          raw & INVALID_OFFSET != INVALID_OFFSET)
    if not self.horizon_valid or (self.horizon is not None and horizon != self.horizon):
      self._reset(timestamp)
    self.horizon = horizon

  def _profile(self, timestamp, payload, distance):
    if (int(payload["PROSHORT_PROFILE_TYPE"]) != FACILITY_PROFILE_TYPE or
        int(payload["PROSHORT_VALUE_0"]) != TRAFFIC_KIND):
      return
    path = int(payload["PROSHORT_PATH_INDEX"])
    if timestamp <= self.reset_time or not self.horizon_valid or path in INVALID_PATHS:
      return
    if self.horizon is not None and path != self.horizon[1]:
      return
    # VALUE_1 carries a speed-limit code above bit 4 for other kinds.
    sections = decode_traffic(int(payload["PROSHORT_OFFSET"]), int(payload["PROSHORT_DISTANCE"]),
                              int(payload["PROSHORT_VALUE_1"]) & 0x1F)
    if sections is None:
      return
    self.received = True
    self.sections = [(distance + a, distance + b, level) for a, b, level in sections]
    self.sections_time = timestamp

  def _publish(self, out, distance, now, live):
    if not 0 <= now - self.sections_time <= FRAME_TIMEOUT_NS:
      self.sections = []
    out.valid = live and self.received
    if not out.valid:
      return out
    ahead = [(b - distance, level) for a, b, level in self.sections if b > distance]
    if ahead:
      out.level_end, out.level = ahead[0]
    if len(ahead) > 1:
      out.next_end, out.next_level = ahead[1]
    return out
