"""One-shot mode-5 set-speed actions at Naver route traffic transitions.

Traffic is a road-flow preview, not an obstacle sensor. A confirmed slow/jam
section may lower the cruise setpoint once. Entering a confirmed slow section
from jam may restore the posted-limit-plus-offset target capped at 90 km/h;
a confirmed clear section may restore the normal target once.
Guided routes and continuity-verified safety guidance use the same policy.
Camera, tollgate, lead and actuator safety paths remain authoritative.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Any

SLOW_TRIGGER_DISTANCE_M = 100
JAM_TRIGGER_DISTANCE_M = 200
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
  safe_ahead: bool = False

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
    safe_ahead = getattr(route, "safeGuidanceAhead", False) is True
    if not (_fresh(status.meta, now_s) and status.guidanceActive and not status.offRoute
            and (status.routePresent or safe_ahead) and _fresh(route.meta, now_s) and route.trafficPresent):
      return None
    if safe_ahead:
      vehicle = nav.vehicle
      if (status.mode != "guidance" or not _fresh(vehicle.meta, now_s)
          or vehicle.virtualGps is not False):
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
      # Adjacent sections with the same restrictive status are a single
      # continuous slow/jam area, even when the navigation renderer splits them.
      if code in (2, 3) and sections and sections[-1].code == code and sections[-1].end_m == start:
        prior = sections[-1]
        sections[-1] = TrafficSection(prior.start_m, prior.length_m + length, code)
      else:
        sections.append(TrafficSection(start, length, code))
      last_end = start + length
    if safe_ahead and (remaining <= 0 or route.movedDistanceM != total - remaining):
      return None
    return RouteTrafficSnapshot(str(nav.sessionId), total, total - remaining, int(route.meta.sequence), tuple(sections), safe_ahead)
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


@dataclass
class ProcessedTrafficZone:
  """A logical traffic area tracked across moving section boundaries."""
  start_m: int
  end_m: int
  strongest_code: int  # Restriction state: 2 or 3; rearmed by confirmed recovery.
  clear_done: bool = False


def _same_traffic_area(start_a: int, end_a: int, start_b: int, end_b: int) -> bool:
  """Substantial physical overlap, not equality of start/length/code.

  Boundary movement is expected on each map refresh. Tiny shared edges are
  not enough to merge two nearby but distinct traffic areas.
  """
  overlap = min(end_a, end_b) - max(start_a, start_b)
  if overlap <= 0:
    return False
  shorter = min(end_a - start_a, end_b - start_b)
  return overlap >= min(50., max(8., shorter * 0.25))


class RouteCongestionCruiseCap:
  """One-shot route events, stable across section movement and status changes.

  An existing zone may become more severe (slow -> jam). A confirmed current
  slow section can recover from jam once, capped at 90 km/h; a nearby jam
  blocks recovery. Clear restoration remains one-shot. No manual choice
  globally blocks a later zone.
  """
  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.route_key: tuple[str, int, bool] | None = None
    self.safe_last: tuple[int, int, float] | None = None
    self.safe_coordinate_uncertain = False
    self.processed_zones: list[ProcessedTrafficZone] = []
    self.restricted_zone: ProcessedTrafficZone | None = None
    self.candidate_section: TrafficSection | None = None
    self.candidate_action: str = ""
    self.candidate_sequence: int | None = None

  def _clear_candidate(self) -> None:
    self.candidate_section = None
    self.candidate_action = ""
    self.candidate_sequence = None

  def _match_zone(self, section: TrafficSection) -> ProcessedTrafficZone | None:
    matches = [z for z in self.processed_zones
               if _same_traffic_area(z.start_m, z.end_m, section.start_m, section.end_m)]
    if not matches:
      return None
    # Prefer the record with the largest intersection; adjacent zones must
    # remain independent even if a new update moves a boundary a few meters.
    return max(matches, key=lambda z: min(z.end_m, section.end_m) - max(z.start_m, section.start_m))

  def _refresh_boundaries(self, snapshot: RouteTrafficSnapshot) -> None:
    """Track each processed area's latest location, even when already handled."""
    for zone in self.processed_zones:
      matches = [(min(zone.end_m, s.end_m) - max(zone.start_m, s.start_m), s)
                 for s in snapshot.sections if s.code in (2, 3)
                 and _same_traffic_area(zone.start_m, zone.end_m, s.start_m, s.end_m)]
      if matches:
        # A traffic update may split the old section into adjacent pieces.
        # Preserve their combined area instead of treating a split remainder
        # as a brand-new section and repeating the speed change.
        zone.start_m = min(section.start_m for _, section in matches)
        zone.end_m = max(section.end_m for _, section in matches)

  def _select_action(self, snapshot: RouteTrafficSnapshot, clear_target_kph: float | None) -> tuple[TrafficSection | None, str]:
    available = []
    any_active_restriction = False
    any_active_jam = False
    for section in snapshot.sections:
      if section.code not in (2, 3):
        continue
      distance = section.start_m - snapshot.progress_m
      trigger, cap_kph = TRAFFIC_CAPS[section.code]
      if not -section.length_m < distance <= trigger:
        continue
      any_active_restriction = True
      any_active_jam |= section.code == 3
      zone = self._match_zone(section)
      if zone is not None and zone.strongest_code >= section.code:
        continue  # Already handled this severity in the *same logical area*.
      available.append((cap_kph, abs(distance), section))

    # A new jam takes precedence over every recovery or slow action.
    jams = [item for item in available if item[2].code == 3]
    if jams:
      return min(jams, key=lambda item: item[1])[2], "jam"

    zone = self.restricted_zone
    jam_pending = zone is not None and not zone.clear_done and zone.strongest_code == 3
    if jam_pending:
      # Do not consume an upcoming slow section before leaving the jam. A
      # nearby/occupied jam always blocks the increase, including a jam whose
      # one-shot restriction has already been issued.
      if any_active_jam:
        return None, ""
      for slow in snapshot.sections:
        if (slow.code == 2 and slow.start_m <= snapshot.progress_m < slow.end_m
            and snapshot.progress_m >= zone.start_m and slow.end_m > zone.start_m):
          if clear_target_kph is None or not math.isfinite(clear_target_kph):
            return None, ""
          return slow, "slow_restore"
      if any_active_restriction:
        return None, ""  # Wait until the slow section is actually occupied.

    if available:
      return min(available, key=lambda item: (item[0], item[1]))[2], "slow"

    # A nearby (or currently occupied) slow/jam area blocks a premature
    # acceleration over a short good-colored gap.
    if (zone is None or zone.clear_done or any_active_restriction or clear_target_kph is None
        or not math.isfinite(clear_target_kph)):
      return None, ""

    for good in snapshot.sections:
      if (good.code == 1 and good.start_m <= snapshot.progress_m < good.end_m
          and snapshot.progress_m >= zone.start_m
          and good.end_m > zone.start_m):
        return good, "clear"
    return None, ""

  def update(self, target_kph: float, ego_kph: float, sm: Any, *, engaged: bool,
             manual_speed_change: bool = False, gas_pressed: bool = False,
             clear_target_kph: float | None = None, now_s: float | None = None) -> tuple[float, str]:
    """Return (setpoint, action): slow/jam/slow_restore/clear or empty."""
    eligible = (engaged and not manual_speed_change and not gas_pressed
                and math.isfinite(target_kph) and math.isfinite(ego_kph))
    snapshot = _snapshot(sm, now_s)
    if snapshot is None:
      self._clear_candidate()
      return target_kph, ""

    # SafeGuiding publishes a moving horizon, not a fixed destination.
    # Changes in its total length alone must never erase processed zones.
    route_key = (snapshot.session_id, 0 if snapshot.safe_ahead else snapshot.total_m, snapshot.safe_ahead)
    if not eligible and not snapshot.safe_ahead:
      self._clear_candidate()
      return target_kph, ""
    if self.route_key != route_key:
      self.reset()
      self.route_key = route_key

    if snapshot.safe_ahead:
      # Use the same traffic policy as a guided route only while the moving
      # preview retains a verifiable coordinate system. Restoration still
      # requires the caller's trusted road-limit target and normal interlocks.
      sample_time = time.monotonic() if now_s is None else now_s
      if self.safe_last is not None:
        last_seq, last_progress, last_time = self.safe_last
        if snapshot.sequence != last_seq:
          elapsed = sample_time - last_time
          delta = snapshot.progress_m - last_progress
          if (not math.isfinite(ego_kph) or snapshot.sequence < last_seq
              or not 0 <= elapsed <= ITEM_TIMEOUT_S
              or not -5 <= delta <= 20 + max(0., ego_kph) / 3.6 * elapsed):
            # There is no stable physical road ID in this APK. A rebased
            # coordinate system cannot safely inherit or clear zone identities.
            # Retain the records and disable automatic traffic actions until
            # a new navigation session (or a real guided route) is established.
            self.safe_coordinate_uncertain = True
        elif snapshot.progress_m != last_progress:
          self.safe_coordinate_uncertain = True
      if self.safe_last is None or self.safe_last[0] != snapshot.sequence:
        self.safe_last = (snapshot.sequence, snapshot.progress_m, sample_time)
      if self.safe_coordinate_uncertain:
        self._clear_candidate()
        return target_kph, ""

    if not eligible:
      self._clear_candidate()
      return target_kph, ""
    self._refresh_boundaries(snapshot)
    section, action = self._select_action(snapshot, clear_target_kph)
    if section is None:
      self._clear_candidate()
      return target_kph, ""

    # Match the candidate by interval overlap across successive route updates,
    # not by exact boundaries (which can change between heartbeats).
    if (self.candidate_section is None or self.candidate_action != action
        or not _same_traffic_area(self.candidate_section.start_m, self.candidate_section.end_m,
                                  section.start_m, section.end_m)):
      self.candidate_section, self.candidate_action = section, action
      self.candidate_sequence = snapshot.sequence
      return target_kph, ""
    if self.candidate_sequence == snapshot.sequence:
      return target_kph, ""
    self._clear_candidate()

    if action == "clear":
      if self.restricted_zone is None:
        return target_kph, ""
      self.restricted_zone.clear_done = True
      self.restricted_zone = None
      return float(clear_target_kph), "clear"

    if action == "slow_restore":
      prior = self.restricted_zone
      if prior is None or prior.strongest_code != 3:
        return target_kph, ""
      zone = self._match_zone(section)
      if zone is None:
        zone = ProcessedTrafficZone(section.start_m, section.end_m, 2)
        self.processed_zones.append(zone)
      if zone is not prior:
        prior.clear_done = True
      zone.start_m, zone.end_m = section.start_m, section.end_m
      zone.strongest_code, zone.clear_done = 2, False
      self.restricted_zone = zone
      return min(float(clear_target_kph), SLOW_MAX_SET_SPEED_KPH), "slow_restore"

    zone = self._match_zone(section)
    if zone is None:
      zone = ProcessedTrafficZone(section.start_m, section.end_m, section.code)
      self.processed_zones.append(zone)
      # Avoid unbounded state if a long route is revised many times; completed
      # areas far behind the vehicle cannot become current again on this route.
      self.processed_zones = [z for z in self.processed_zones
                              if z.end_m + 2000 >= snapshot.progress_m]
    else:
      if zone.strongest_code >= section.code:
        return target_kph, ""  # Defensive recheck after boundary updates.
      zone.strongest_code = section.code
      zone.start_m, zone.end_m = section.start_m, section.end_m
      zone.clear_done = False
    self.restricted_zone = zone
    return min(target_kph, TRAFFIC_CAPS[section.code][1]), action
