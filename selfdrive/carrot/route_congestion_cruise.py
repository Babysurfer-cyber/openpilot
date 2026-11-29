"""One-shot mode-5 set-speed actions at Naver route traffic transitions.

Traffic is a road-flow preview, not an obstacle sensor. A confirmed slow/jam
section may lower the cruise setpoint once. Entering a confirmed clear section
may restore the normal posted-limit-plus-offset mode-5 target once.
Camera, tollgate, lead and actuator safety paths remain authoritative.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Any

SLOW_TRIGGER_DISTANCE_M = 200
JAM_TRIGGER_DISTANCE_M = 300
SLOW_MAX_SET_SPEED_KPH = 90.0
JAM_MAX_SET_SPEED_KPH = 70.0
SERVICE_TIMEOUT_S = 1.0
ITEM_TIMEOUT_S = 3.0
MAX_SECTIONS = 128

TRAFFIC_CAPS = {
  2: (SLOW_TRIGGER_DISTANCE_M, SLOW_MAX_SET_SPEED_KPH),
  3: (JAM_TRIGGER_DISTANCE_M, JAM_MAX_SET_SPEED_KPH),
}


@dataclass(frozen=True)
class JamAhead:
  key: tuple[str, int, int, int, int]
  route_sequence: int
  distance_m: int
  cap_kph: float


@dataclass(frozen=True)
class TrafficSection:
  start_m: int
  length_m: int
  code: int

  @property
  def end_m(self) -> int:
    return self.start_m + self.length_m


@dataclass(frozen=True)
class RouteTrafficSnapshot:
  session_id: str
  total_m: int
  progress_m: int
  sequence: int
  sections: tuple[TrafficSection, ...]

  def key(self, section: TrafficSection) -> tuple[str, int, int, int, int]:
    return self.session_id, self.total_m, section.start_m, section.length_m, section.code


def _fresh(meta: Any, now_s: float) -> bool:
  if getattr(meta, "present", False) is not True:
    return False
  received = getattr(meta, "receivedMonoTimeNanos", 0)
  if type(received) is not int or received <= 0:
    return False
  age = now_s - received * 1e-9
  return 0 <= age <= ITEM_TIMEOUT_S


def _snapshot(sm: Any, now_s: float | None = None) -> RouteTrafficSnapshot | None:
  if now_s is None:
    now_s = time.monotonic()
  try:
    service = "carrotNavi"
    if not (sm.seen[service] and sm.alive[service] and sm.valid[service]):
      return None
    if not 0 <= now_s - sm.recv_time[service] <= SERVICE_TIMEOUT_S:
      return None
    nav = sm[service]
    if not (nav.connected and nav.sessionId):
      return None
    status, route = nav.navigationStatus, nav.route
    if not (_fresh(status.meta, now_s) and status.guidanceActive and not status.offRoute
            and status.routePresent and _fresh(route.meta, now_s) and route.trafficPresent):
      return None
    total, remaining = route.totalDistanceM, route.remainingDistanceM
    if (type(total) is not int or type(remaining) is not int
        or not 0 < total <= 2_000_000 or not 0 <= remaining <= total):
      return None
    raw_sections = route.trafficSections
    if not 1 <= len(raw_sections) <= MAX_SECTIONS:
      return None
    sections = []
    last_end = 0
    for section in raw_sections:
      start, length, code = section.startDistanceM, section.lengthM, section.congestionCode
      if (type(start) is not int or type(length) is not int or type(code) is not int
          or start < last_end or length <= 0 or start + length > total or code not in (0, 1, 2, 3)):
        return None
      sections.append(TrafficSection(start, length, code))
      last_end = start + length
    return RouteTrafficSnapshot(str(nav.sessionId), total, total - remaining, int(route.meta.sequence), tuple(sections))
  except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
    return None


def _approaching(snapshot: RouteTrafficSnapshot, allowed_codes: tuple[int, ...]) -> TrafficSection | None:
  """Find the most restrictive section, from preparation distance to end."""
  near = None
  for section in snapshot.sections:
    if section.code not in allowed_codes:
      continue
    trigger_m, cap_kph = TRAFFIC_CAPS[section.code]
    distance = section.start_m - snapshot.progress_m
    if -section.length_m < distance <= trigger_m:
      if near is None or (cap_kph, abs(distance)) < (TRAFFIC_CAPS[near.code][1], abs(near.start_m - snapshot.progress_m)):
        near = section
  return near


def _imminent_route_traffic(sm: Any, *, now_s: float | None, allowed_codes: tuple[int, ...]) -> JamAhead | None:
  snapshot = _snapshot(sm, now_s)
  section = _approaching(snapshot, allowed_codes) if snapshot is not None else None
  if snapshot is None or section is None:
    return None
  return JamAhead(snapshot.key(section), snapshot.sequence, section.start_m - snapshot.progress_m,
                  TRAFFIC_CAPS[section.code][1])


def imminent_route_traffic(sm: Any, *, now_s: float | None = None) -> JamAhead | None:
  return _imminent_route_traffic(sm, now_s=now_s, allowed_codes=(2, 3))


def imminent_route_jam(sm: Any, *, now_s: float | None = None) -> JamAhead | None:
  return _imminent_route_traffic(sm, now_s=now_s, allowed_codes=(3,))


class RouteCongestionCruiseCap:
  """Apply a single action per section, without a persistent manual veto.

  Two distinct fresh route messages confirm each transition. Manual +/- after
  the action stays effective until the next distinct section. Disengagement
  and temporary navigation loss do not rearm an already processed section.
  """
  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.route_key: tuple[str, int] | None = None
    self.processed: set[tuple[str, int, int, int, int]] = set()
    self.restricted_section: tuple[int, int] | None = None
    self.candidate_key: tuple[str, int, int, int, int] | None = None
    self.candidate_sequence: int | None = None

  def _clear_candidate(self) -> None:
    self.candidate_key = None
    self.candidate_sequence = None

  def update(self, target_kph: float, ego_kph: float, sm: Any, *, engaged: bool,
             manual_speed_change: bool = False, gas_pressed: bool = False,
             clear_target_kph: float | None = None, now_s: float | None = None) -> tuple[float, str]:
    """Return (setpoint, one-shot action: 'slow', 'jam', 'clear', or '')."""
    # A simultaneous driver action wins that update but cannot block the next
    # section forever. Wait for two fresh messages after such intervention.
    if not engaged or manual_speed_change or gas_pressed or not (math.isfinite(target_kph) and math.isfinite(ego_kph)):
      self._clear_candidate()
      return target_kph, ""

    snapshot = _snapshot(sm, now_s)
    if snapshot is None:
      self._clear_candidate()
      return target_kph, ""

    route_key = (snapshot.session_id, snapshot.total_m)
    if self.route_key != route_key:
      self.reset()
      self.route_key = route_key

    section = _approaching(snapshot, (2, 3))
    action = ""
    if section is not None:
      action = "jam" if section.code == 3 else "slow"
    elif self.restricted_section is not None and clear_target_kph is not None and math.isfinite(clear_target_kph):
      # A real current good section must follow the processed restricted one.
      # Do not restore into a second approaching slow/jam section.
      for good in snapshot.sections:
        if (good.code == 1 and good.start_m <= snapshot.progress_m < good.end_m
            and (good.start_m >= self.restricted_section[1]
                 or good.start_m == self.restricted_section[0])):
          section, action = good, "clear"
          break

    if section is None or not action:
      self._clear_candidate()
      return target_kph, ""
    key = snapshot.key(section)
    if key in self.processed:
      self._clear_candidate()
      return target_kph, ""
    if self.candidate_key != key:
      self.candidate_key, self.candidate_sequence = key, snapshot.sequence
      return target_kph, ""
    if self.candidate_sequence == snapshot.sequence:
      return target_kph, ""

    self.processed.add(key)
    self._clear_candidate()
    if action == "clear":
      self.restricted_section = None
      return float(clear_target_kph), action
    self.restricted_section = section.start_m, section.end_m
    return min(target_kph, TRAFFIC_CAPS[section.code][1]), action
