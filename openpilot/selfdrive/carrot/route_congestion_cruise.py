"""One-shot mode-5 set-speed actions at Naver route traffic transitions.

Traffic is a road-flow preview, not an obstacle sensor. A confirmed slow/jam
section may lower the cruise setpoint once: slow within 100 m, jam within
200 m, or with the vehicle already inside it. The distance is a range, not an
edge: a section first received closer than its distance (late traffic data),
or a status change of the section around the vehicle, is evaluated the same
way. Entering a confirmed slow section from jam -- or the vehicle's own jam
section updating to slow -- may restore the posted-limit-plus-offset target
capped at 90 km/h; a confirmed clear section around the vehicle (entered, or
updated to good) may restore the normal target once. Gray (unknown) traffic
is never good traffic.

Guided routes and SafeGuiding use the same policy. SafeGuiding publishes a
moving ~2 km horizon whose coordinates rebase every few hundred meters. A
rebase carries the processed zones into the new coordinates only when the
relation is verified with trusted data: uninterrupted navigation data, the
vehicle's own odometry, a GPS displacement that agrees with it, and no road
name change. Without that, zones that may be the same keep their one-shot
state at their estimated position -- no repeated reduction and no
restoration -- until the vehicle has passed them. A rebase with nothing to
carry starts a fresh coordinate system. Camera, tollgate, lead and actuator
safety paths remain authoritative.

The processed zone also supplies a ceiling for automatic increases. The
caller reconciles it with the road-limit target after selecting this frame's
one-shot action and honoring driver speed choices.

A slow/jam section lowers the set speed only while no car ahead is properly
recognized (owner request 2026-12-25): a recognized car already sets the pace,
and the announced start of a jam can be more than a kilometer early. The
reduction then waits (ProcessedTrafficZone.lead_wait) and is made once the car
ahead has been lost near or inside a slow/jam section. Everything else about
the section -- the ceiling for automatic increases and the return to the
posted limit plus offset, also below the current set speed -- is unchanged.
"""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, replace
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

# A car ahead counts as recognized once it is seen without a break for LEAD_CONFIRM_S, and as lost after LEAD_LOST_S
# without it. Meanwhile one radar measurement is enough to keep it; the camera alone, which sees a car near its limit
# only now and then, has to see it for LEAD_CONFIRM_S again.
LEAD_RADAR_MAX_M = 150.
LEAD_CAMERA_MAX_M = 100.
LEAD_CONFIRM_S = 1.0
LEAD_LOST_S = 4.0

TRAFFIC_CAPS = {
  2: (SLOW_TRIGGER_DISTANCE_M, SLOW_MAX_SET_SPEED_KPH),
  3: (JAM_TRIGGER_DISTANCE_M, JAM_MAX_SET_SPEED_KPH),
}

# SafeGuiding coordinate continuity. Odometry is the integrated vehicle speed.
ODOMETRY_MAX_STEP_S = 1.5           # a longer step between updates leaves the odometry unverified
SAFE_SAME_FRAME_TOLERANCE_M = 30.   # same horizon after a data gap or a position correction
SAFE_SAME_FRAME_MAX_GAP_S = 60.
SAFE_REBASE_GPS_TOLERANCE_M = 40.   # GPS displacement vs odometry across a verified rebase
UNANCHORED_MARGIN_M = 100.          # position uncertainty of a zone carried without verification

DebugLog = Callable[[dict], None]
SnapshotSource = Callable[[Any, float], tuple["RouteTrafficSnapshot | None", str]]


class LeadRecognition:
  """Whether a car ahead is properly recognized (radarState.leadOne, None while its data is not usable)."""
  def __init__(self) -> None:
    self.recognized = False
    self.seen_since_s: float | None = None
    self.unsure_since_s: float | None = None

  def update(self, lead: Any, now_s: float) -> bool:
    seen = lead is not None and lead.status and lead.dRel <= (LEAD_RADAR_MAX_M if lead.radar else LEAD_CAMERA_MAX_M)
    if not seen:
      self.seen_since_s = None
    elif self.seen_since_s is None:
      self.seen_since_s = now_s
    if self.seen_since_s is not None and now_s - self.seen_since_s >= LEAD_CONFIRM_S:
      self.recognized = True
      self.unsure_since_s = None
    elif self.recognized and seen and lead.radar:
      self.unsure_since_s = None
    elif self.unsure_since_s is None:
      self.unsure_since_s = now_s
    elif now_s - self.unsure_since_s >= LEAD_LOST_S:
      self.recognized = False
    return self.recognized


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
  received_age_s: float = 0.0
  vehicle_lat: float | None = None
  vehicle_lon: float | None = None
  road_name: str = ""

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


def _vehicle_position(vehicle: Any) -> tuple[float | None, float | None]:
  lat, lon = getattr(vehicle, "latitude", None), getattr(vehicle, "longitude", None)
  if (type(lat) is not float or type(lon) is not float or not math.isfinite(lat) or not math.isfinite(lon)
      or not -90 <= lat <= 90 or not -180 <= lon <= 180 or (lat == 0. and lon == 0.)):
    return None, None
  return lat, lon


def _snapshot_reason(sm: Any, now_s: float | None = None) -> tuple[RouteTrafficSnapshot | None, str]:
  """The validated traffic snapshot, or None and why it is unusable."""
  if now_s is None:
    now_s = time.monotonic()
  try:
    service = "carrotNavi"
    if not (sm.seen[service] and sm.alive[service] and sm.valid[service]):
      return None, "no_service"
    if not 0 <= now_s - sm.recv_time[service] <= SERVICE_TIMEOUT_S:
      return None, "service_stale"
    nav = sm[service]
    if not (nav.connected and nav.sessionId):
      return None, "disconnected"
    status, route = nav.navigationStatus, nav.route
    safe_ahead = getattr(route, "safeGuidanceAhead", False) is True
    if not _fresh(status.meta, now_s):
      return None, "no_guidance"
    if status.offRoute:
      return None, "off_route"
    if not status.guidanceActive:
      return None, "guidance_ended"
    if not (status.routePresent or safe_ahead):
      return None, "no_route"
    if not _fresh(route.meta, now_s) or not route.trafficPresent:
      return None, "no_traffic"
    lat = lon = None
    road_name = ""
    if safe_ahead:
      vehicle = nav.vehicle
      if status.mode != "guidance" or not _fresh(vehicle.meta, now_s):
        return None, "no_vehicle"
      if vehicle.virtualGps is not False:
        return None, "virtual_gps"
      lat, lon = _vehicle_position(vehicle)
      road_name = str(getattr(vehicle, "roadName", "") or "")
    total, remaining = route.totalDistanceM, route.remainingDistanceM
    if (type(total) is not int or type(remaining) is not int
        or not 0 < total <= 2_000_000 or not 0 <= remaining <= total):
      return None, "bad_distance"
    raw_sections = route.trafficSections
    if not 1 <= len(raw_sections) <= MAX_SECTIONS:
      return None, "no_sections"
    sections: list[TrafficSection] = []
    last_end = 0
    for section in raw_sections:
      start, length, code = section.startDistanceM, section.lengthM, section.congestionCode
      if (type(start) is not int or type(length) is not int or type(code) is not int
          or start < last_end or length <= 0 or start + length > total or code not in (0, 1, 2, 3)):
        return None, "bad_sections"
      # Adjacent sections with the same restrictive status are a single
      # continuous slow/jam area, even when the navigation renderer splits them.
      if code in (2, 3) and sections and sections[-1].code == code and sections[-1].end_m == start:
        prior = sections[-1]
        sections[-1] = TrafficSection(prior.start_m, prior.length_m + length, code)
      else:
        sections.append(TrafficSection(start, length, code))
      last_end = start + length
    if safe_ahead and (remaining <= 0 or route.movedDistanceM != total - remaining):
      return None, "bad_distance"
    age = now_s - route.meta.receivedMonoTimeNanos * 1e-9
    return RouteTrafficSnapshot(str(nav.sessionId), total, total - remaining, int(route.meta.sequence), tuple(sections),
                                safe_ahead, age, lat, lon, road_name), ""
  except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
    return None, "malformed"


def _snapshot(sm: Any, now_s: float | None = None) -> RouteTrafficSnapshot | None:
  return _snapshot_reason(sm, now_s)[0]


def traffic_snapshot_reason(sm: Any, now_s: float | None = None) -> tuple[RouteTrafficSnapshot | None, str]:
  """Read-only: the traffic snapshot this policy would use now, or None and why (diagnostics)."""
  return _snapshot_reason(sm, now_s)


def _code_at(snapshot: RouteTrafficSnapshot | None, position_m: float) -> int | None:
  """Status of the section covering a position: 0 gray (unknown), None outside every section."""
  if snapshot is None:
    return None
  for section in snapshot.sections:
    if section.start_m <= position_m < section.end_m:
      return section.code
  return None


def _restriction_ahead(snapshot: RouteTrafficSnapshot) -> tuple[int, int] | None:
  """(distance, code) of the nearest slow/jam section ahead of or around the vehicle."""
  near = None
  for section in snapshot.sections:
    if section.code in TRAFFIC_CAPS and section.end_m > snapshot.progress_m:
      distance = max(0, section.start_m - snapshot.progress_m)
      if near is None or distance < near[0]:
        near = (distance, section.code)
  return near


def _gps_distance_m(lat_a: float, lon_a: float, lat_b: float, lon_b: float) -> float:
  phi_a, phi_b = math.radians(lat_a), math.radians(lat_b)
  d_phi, d_lambda = phi_b - phi_a, math.radians(lon_b - lon_a)
  h = math.sin(d_phi / 2) ** 2 + math.cos(phi_a) * math.cos(phi_b) * math.sin(d_lambda / 2) ** 2
  return 2 * 6_371_000 * math.asin(min(1.0, math.sqrt(h)))


def _shifted(snapshot: RouteTrafficSnapshot, offset_m: float) -> RouteTrafficSnapshot:
  """The same snapshot expressed in coordinates moved back by offset_m."""
  return replace(snapshot, progress_m=round(snapshot.progress_m - offset_m),
                 sections=tuple(TrafficSection(round(s.start_m - offset_m), s.length_m, s.code) for s in snapshot.sections))


def _overlaps(a: TrafficSection, b: TrafficSection) -> bool:
  return min(a.end_m, b.end_m) > max(a.start_m, b.start_m)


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


@dataclass(eq=False)  # Identity: two areas with equal bounds are still two records.
class ProcessedTrafficZone:
  """A logical traffic area tracked across moving section boundaries."""
  start_m: float
  end_m: float
  strongest_code: int  # Restriction state: 2 or 3; rearmed by confirmed recovery.
  clear_done: bool = False
  # False once carried across a SafeGuiding rebase that could not be verified:
  # its position is an odometry estimate, it suppresses repeats within
  # UNANCHORED_MARGIN_M and it can never trigger a restoration.
  anchored: bool = True
  # The set speed has not been lowered for this area: a car ahead is recognized. Only the restricting zone still acts on it.
  lead_wait: bool = False


@dataclass(frozen=True)
class _SafeSample:
  sequence: int
  progress_m: int
  time_s: float
  total_m: int
  odometer_m: float
  lat: float | None
  lon: float | None
  road_name: str


def _known_ahead_m(snapshot: RouteTrafficSnapshot) -> float:
  """Length of the road ahead with a known level, without a gap."""
  end = snapshot.progress_m
  for section in sorted(snapshot.sections, key=lambda s: s.start_m):
    if section.code != 0 and section.start_m <= end < section.end_m:
      end = section.end_m
  return end - snapshot.progress_m


def _same_traffic_area(start_a: float, end_a: float, start_b: float, end_b: float) -> bool:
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
  def __init__(self, debug_log: DebugLog | None = None, source: SnapshotSource = _snapshot_reason,
               return_gap_m: float = 0.) -> None:
    self.debug_log = debug_log
    self.source = source
    self.return_gap_m = return_gap_m  # a restoration needs the road known, and without restriction, this far ahead
    self.last_snapshot: RouteTrafficSnapshot | None = None  # what the source gave in the last update
    self.odometer_m = 0.0
    self.last_call_s: float | None = None
    self.odometry_gap = False
    self.reset()

  def reset(self) -> None:
    self.route_key: tuple[str, bool] | None = None
    self.safe_last: _SafeSample | None = None
    self.safe_data_gap = False
    self.guided_off_route = False
    self.guided_odometer_m = self.odometer_m
    self.processed_zones: list[ProcessedTrafficZone] = []
    self.restricted_zone: ProcessedTrafficZone | None = None
    self.current_snapshot: RouteTrafficSnapshot | None = None
    self.previous_snapshot: RouteTrafficSnapshot | None = None  # Same coordinate system only.
    self.debug_hold_key: tuple | None = None
    self.debug_speed_key: tuple | None = None
    self._clear_candidate()

  @property
  def automatic_cap_kph(self) -> float | None:
    zone = self.restricted_zone
    return TRAFFIC_CAPS[zone.strongest_code][1] if zone is not None else None

  def release_restriction(self, reason: str) -> None:
    zone = self.restricted_zone
    if zone is None:
      return
    old_cap = self.automatic_cap_kph
    self.restricted_zone = None
    if zone.lead_wait and reason != "clear":
      # Nothing was lowered, so the area is judged anew, for example after a cancel inside it.
      self.processed_zones = [z for z in self.processed_zones if z is not zone]
    self.debug_speed_key = None
    self._clear_candidate()
    self._emit("restriction", reason, self.current_snapshot, previous_cap_kph=old_cap,
               **self._zone_fields(zone))

  def limit_automatic_increase(self, requested_kph: float, previous_kph: float, *, manual: bool,
                               limit_4a3: float, limit_4be: float) -> float:
    cap = self.automatic_cap_kph
    if cap is None:
      return requested_kph
    # Preserve a higher driver-selected setpoint, including on later frames,
    # while preventing automation from raising it further. Lower targets pass.
    ceiling = max(cap, previous_kph) if math.isfinite(previous_kph) else cap
    limited = requested_kph if manual else min(requested_kph, ceiling)
    if manual and requested_kph != previous_kph:
      reason = "driver_speed_choice"
    elif limited < requested_kph:
      reason = "auto_increase_blocked"
    else:
      self.debug_speed_key = None
      return limited
    key = (reason, requested_kph, limited, cap, limit_4a3, limit_4be)
    if self.debug_log is not None and key != self.debug_speed_key:
      self.debug_speed_key = key
      self._emit("arbitration", reason, self.current_snapshot, limit_4a3=limit_4a3,
                 limit_4be=limit_4be, requested_kph=requested_kph, final_kph=limited,
                 **self._zone_fields(self.restricted_zone))
    return limited

  @property
  def position_m(self) -> float | None:
    """The vehicle in the coordinates of the processed zones, moved on by the odometer since the last route update."""
    if self.current_snapshot is None:
      return None
    last_odometer = self.safe_last.odometer_m if self.safe_last is not None else self.guided_odometer_m
    return self.current_snapshot.progress_m + self.odometer_m - last_odometer

  @property
  def safe_coordinate_uncertain(self) -> bool:
    """A zone carried across an unverified coordinate change still affects decisions."""
    zone = self.restricted_zone
    return any(not z.anchored for z in self.processed_zones) or (zone is not None and not zone.anchored)

  def _clear_candidate(self) -> None:
    self.candidate_section: TrafficSection | None = None
    self.candidate_action = ""
    self.candidate_sequence: int | None = None
    self.candidate_reason = ""
    self.candidate_previous_code: int | None = None

  # --- debug -------------------------------------------------------------

  def _emit(self, kind: str, reason: str, snapshot: RouteTrafficSnapshot | None = None, **fields: Any) -> None:
    if self.debug_log is None:
      return
    data: dict[str, Any] = {"kind": kind, "reason": reason, "cap_kph": self.automatic_cap_kph}
    if snapshot is not None:
      ahead = _restriction_ahead(snapshot)
      data.update(
        mode="safe" if snapshot.safe_ahead else "route", session=snapshot.session_id, seq=snapshot.sequence,
        age_s=round(snapshot.received_age_s, 2), progress_m=snapshot.progress_m,
        previous_code=_code_at(self.previous_snapshot, snapshot.progress_m),
        current_code=_code_at(snapshot, snapshot.progress_m),
        ahead_m=ahead[0] if ahead else None, ahead_code=ahead[1] if ahead else None,
        zones=len(self.processed_zones), coordinates="unverified" if self.safe_coordinate_uncertain else "verified",
      )
    data.update(fields)
    try:
      self.debug_log(data)
    except Exception:  # A diagnostic must never interrupt the set-speed policy.
      self.debug_log = None

  def _hold(self, reason: str, snapshot: RouteTrafficSnapshot | None = None, key: Any = None, **fields: Any) -> None:
    """Log a hold only when its reason (or the section it concerns) changes."""
    if not reason or (reason, key) == self.debug_hold_key:
      return
    self.debug_hold_key = (reason, key)
    self._emit("hold", reason, snapshot, **fields)

  @staticmethod
  def _zone_fields(zone: ProcessedTrafficZone | None) -> dict[str, Any]:
    if zone is None:
      return {}
    return {"zone_start_m": round(zone.start_m), "zone_end_m": round(zone.end_m),
            "zone_code": zone.strongest_code, "zone_anchored": zone.anchored, "zone_clear_done": zone.clear_done,
            "zone_lead_wait": zone.lead_wait}

  # --- SafeGuiding coordinate system -------------------------------------

  def _integrate_odometry(self, ego_kph: float, now_s: float) -> None:
    last, self.last_call_s = self.last_call_s, now_s
    if last is None or now_s == last:
      return
    dt = now_s - last
    if not 0 < dt <= ODOMETRY_MAX_STEP_S or not math.isfinite(ego_kph):
      self.odometry_gap = True
      return
    self.odometer_m += max(0., ego_kph) / 3.6 * dt

  def _track_safe_frame(self, snapshot: RouteTrafficSnapshot, now_s: float, ego_kph: float) -> bool:
    """Classify a SafeGuiding sample; False if it must not be used at all."""
    last = self.safe_last
    sample = _SafeSample(snapshot.sequence, snapshot.progress_m, now_s, snapshot.total_m, self.odometer_m,
                         snapshot.vehicle_lat, snapshot.vehicle_lon, snapshot.road_name)
    if last is None:
      self.safe_last, self.safe_data_gap, self.odometry_gap = sample, False, False
      return True
    if snapshot.sequence < last.sequence:
      self._hold("out_of_order", snapshot, snapshot.sequence, last_seq=last.sequence)
      return False
    if snapshot.sequence == last.sequence and snapshot.progress_m == last.progress_m:
      return True  # The same route update, read again.

    elapsed = now_s - last.time_s
    if not self.odometry_gap:
      travel = self.odometer_m - last.odometer_m
    elif math.isfinite(ego_kph):
      travel = max(0., ego_kph) / 3.6 * max(0., elapsed)
    else:
      travel = math.nan
    delta = snapshot.progress_m - last.progress_m
    uninterrupted = (snapshot.sequence > last.sequence and not self.safe_data_gap
                     and 0 <= elapsed <= ITEM_TIMEOUT_S)
    if uninterrupted and -5 <= delta <= 20 + travel:
      pass  # Continuous movement in the same coordinates.
    elif (snapshot.sequence > last.sequence and snapshot.total_m == last.total_m and not self.odometry_gap
          and 0 <= elapsed <= SAFE_SAME_FRAME_MAX_GAP_S
          and abs(delta - travel) <= max(SAFE_SAME_FRAME_TOLERANCE_M, 0.1 * travel)):
      # Same horizon after a data gap or a position correction: the progress
      # moved as far as the vehicle did, so the coordinates still hold.
      self._emit("frame", "same_frame", snapshot, previous_progress_m=last.progress_m, travel_m=round(travel, 1),
                 gap_s=round(elapsed, 2), data_gap=self.safe_data_gap)
    else:
      gps_m = None
      if last.lat is not None and last.lon is not None and sample.lat is not None and sample.lon is not None:
        gps_m = _gps_distance_m(last.lat, last.lon, sample.lat, sample.lon)
      road_changed = bool(last.road_name and sample.road_name and last.road_name != sample.road_name)
      verified = (uninterrupted and not self.odometry_gap and math.isfinite(travel) and gps_m is not None
                  and abs(gps_m - travel) <= max(SAFE_REBASE_GPS_TOLERANCE_M, 0.5 * travel) and not road_changed)
      offset = last.progress_m + travel - snapshot.progress_m if math.isfinite(travel) else math.nan
      self._rebase(snapshot, offset, last.progress_m + (travel if math.isfinite(travel) else 0.), verified,
                   previous_progress_m=last.progress_m, travel_m=round(travel, 1) if math.isfinite(travel) else None,
                   gps_m=round(gps_m, 1) if gps_m is not None else None, gap_s=round(elapsed, 2),
                   data_gap=self.safe_data_gap, odometry_gap=self.odometry_gap, road_changed=road_changed)
    self.safe_last, self.safe_data_gap, self.odometry_gap = sample, False, False
    return True

  def _rebase(self, snapshot: RouteTrafficSnapshot, offset: float, vehicle_old_m: float, verified: bool,
              **fields: Any) -> None:
    """Move processed zones from the old route coordinates into the new ones."""
    zones = list(self.processed_zones)
    if self.restricted_zone is not None and self.restricted_zone not in zones:
      zones.append(self.restricted_zone)
    # History that can still matter: a zone not yet passed, or a pending restoration.
    history = [z for z in zones if z.end_m + UNANCHORED_MARGIN_M >= vehicle_old_m or z is self.restricted_zone]
    shift = offset if math.isfinite(offset) else 0.
    for zone in zones:
      zone.start_m -= shift
      zone.end_m -= shift
    self._clear_candidate()
    previous_code = None
    if verified and self.current_snapshot is not None and math.isfinite(offset):
      # The last update, moved into the new coordinates, stays the reference
      # for status changes of the road around the vehicle.
      carried_snapshot = _shifted(self.current_snapshot, shift)
      previous_code = _code_at(carried_snapshot, snapshot.progress_m)
      self.current_snapshot, self.previous_snapshot = carried_snapshot, None
    else:
      self.current_snapshot = self.previous_snapshot = None
    if verified:
      reason = "rebase_verified"
    elif not history:
      self.processed_zones = []
      reason = "rebase_no_history"
    else:
      for zone in history:
        zone.anchored = False
      self.processed_zones = [z for z in history if z in self.processed_zones]
      reason = "rebase_unverified"
    self._emit("frame", reason, snapshot, offset_m=round(shift, 1), carried=len(history), previous_code=previous_code,
               **fields)

  def _track_guided_frame(self, snapshot: RouteTrafficSnapshot) -> None:
    previous = self.current_snapshot
    if previous is not None and (previous.total_m != snapshot.total_m or self.guided_off_route):
      travel = self.odometer_m - self.guided_odometer_m
      progress = snapshot.progress_m - previous.progress_m
      if self.guided_off_route or self.odometry_gap or not -5 <= progress <= 20 + travel:
        # A guided reroute can reset the origin without ending the transport
        # session. A new green section cannot restore an unverified old zone.
        self._rebase(snapshot, travel - progress, previous.progress_m + travel, False,
                     previous_progress_m=previous.progress_m, travel_m=round(travel, 1))
    self.guided_odometer_m = self.odometer_m
    self.guided_off_route = self.safe_data_gap = self.odometry_gap = False

  def _retire_unanchored(self, snapshot: RouteTrafficSnapshot) -> None:
    """An unverified zone is finished once the vehicle has surely passed it."""
    for zone in list(self.processed_zones):
      if not zone.anchored and zone.end_m + UNANCHORED_MARGIN_M < snapshot.progress_m:
        self.processed_zones.remove(zone)
        self._emit("frame", "unverified_zone_passed", snapshot, **self._zone_fields(zone))
    restricted = self.restricted_zone
    if restricted is not None and not restricted.anchored and restricted not in self.processed_zones:
      # Its coordinates could not be verified: the reduced set speed stays as it is.
      self.release_restriction("unverified_zone_passed")
      self._emit("frame", "restore_abandoned_unverified", snapshot, **self._zone_fields(restricted))

  # --- zones and actions ----------------------------------------------------

  def _match_zone(self, section: TrafficSection) -> ProcessedTrafficZone | None:
    matches = [z for z in self.processed_zones if z.anchored
               and _same_traffic_area(z.start_m, z.end_m, section.start_m, section.end_m)]
    if matches:
      # Prefer the record with the largest intersection; adjacent zones must
      # remain independent even if a new update moves a boundary a few meters.
      return max(matches, key=lambda z: min(z.end_m, section.end_m) - max(z.start_m, section.start_m))
    # A zone of unverified position may be anywhere within its margin: treat
    # any overlap as possibly the same area, the most restrictive one first.
    loose = [z for z in self.processed_zones if not z.anchored
             and min(z.end_m + UNANCHORED_MARGIN_M, section.end_m) > max(z.start_m - UNANCHORED_MARGIN_M, section.start_m)]
    return max(loose, key=lambda z: z.strongest_code) if loose else None

  def _refresh_boundaries(self, snapshot: RouteTrafficSnapshot) -> None:
    """Track each processed area's latest location, even when already handled."""
    for zone in self.processed_zones:
      if not zone.anchored:
        continue  # Never re-anchored by color alone.
      matches = [(min(zone.end_m, s.end_m) - max(zone.start_m, s.start_m), s)
                 for s in snapshot.sections if s.code in (2, 3)
                 and _same_traffic_area(zone.start_m, zone.end_m, s.start_m, s.end_m)]
      if matches:
        # A traffic update may split the old section into adjacent pieces.
        # Preserve their combined area instead of treating a split remainder
        # as a brand-new section and repeating the speed change.
        zone.start_m = min(section.start_m for _, section in matches)
        zone.end_m = max(section.end_m for _, section in matches)

  def _select_action(self, snapshot: RouteTrafficSnapshot,
                     clear_target_kph: float | None) -> tuple[TrafficSection | None, str, str]:
    """(section, action, hold reason). The hold reason is only diagnostic."""
    available = []
    any_active_restriction = False
    any_active_jam = False
    hold = ""
    for section in snapshot.sections:
      if section.code not in (2, 3):
        continue
      distance = section.start_m - snapshot.progress_m
      trigger, cap_kph = TRAFFIC_CAPS[section.code]
      if -section.length_m < distance <= self.return_gap_m:
        any_active_restriction = True
        any_active_jam |= section.code == 3
      if not -section.length_m < distance <= trigger:
        continue
      any_active_restriction = True
      any_active_jam |= section.code == 3
      zone = self._match_zone(section)
      if zone is not None and zone.strongest_code >= section.code:
        # Already handled this severity in the *same logical area*.
        hold = hold or ("duplicate_same_zone" if zone.anchored else "duplicate_unverified_zone")
        continue
      available.append((cap_kph, abs(distance), section))

    # A new jam takes precedence over every recovery or slow action.
    jams = [item for item in available if item[2].code == 3]
    if jams:
      return min(jams, key=lambda item: item[1])[2], "jam", ""

    zone = self.restricted_zone
    if zone is not None and not zone.anchored:
      # The reduced area lost verified coordinates: it never restores, and a
      # weaker slow section waits until that jam has surely been passed.
      if available and zone.strongest_code != 3:
        return min(available, key=lambda item: (item[0], item[1]))[2], "slow", ""
      return None, "", hold or "restore_hold_unverified"

    jam_pending = zone is not None and not zone.clear_done and zone.strongest_code == 3
    if jam_pending:
      # Do not consume an upcoming slow section before leaving the jam. A
      # nearby/occupied jam always blocks the increase, including a jam whose
      # one-shot restriction has already been issued.
      if any_active_jam:
        return None, "", "restore_hold_jam_ahead"
      for slow in snapshot.sections:
        if (slow.code == 2 and slow.start_m <= snapshot.progress_m < slow.end_m
            and snapshot.progress_m >= zone.start_m and slow.end_m > zone.start_m):
          if _known_ahead_m(snapshot) < self.return_gap_m:
            return None, "", "restore_hold_unknown_ahead"
          if clear_target_kph is None or not math.isfinite(clear_target_kph):
            return None, "", "restore_hold_safety"
          return slow, "slow_restore", ""
      if any_active_restriction:
        return None, "", "restore_hold_restriction_ahead"  # Wait until the slow section is actually occupied.

    if available:
      return min(available, key=lambda item: (item[0], item[1]))[2], "slow", ""

    if zone is None or zone.clear_done:
      return None, "", hold

    good = next((s for s in snapshot.sections
                 if s.code == 1 and s.start_m <= snapshot.progress_m < s.end_m
                 and snapshot.progress_m >= zone.start_m and s.end_m > zone.start_m), None)
    if good is None:
      return None, "", hold
    # A nearby (or currently occupied) slow/jam area blocks a premature
    # acceleration over a short good-colored gap.
    if any_active_restriction:
      return None, "", "restore_hold_restriction_ahead"
    if _known_ahead_m(snapshot) < self.return_gap_m:
      return None, "", "restore_hold_unknown_ahead"
    if clear_target_kph is None or not math.isfinite(clear_target_kph):
      return None, "", "restore_hold_safety"
    return good, "clear", ""

  def _action_reason(self, snapshot: RouteTrafficSnapshot, section: TrafficSection, action: str) -> str:
    """Why an action candidate appeared, judged against the previous update in the same coordinates."""
    previous = self.previous_snapshot
    progress = snapshot.progress_m
    previous_here = _code_at(previous, progress)
    if action in ("slow", "jam"):
      if previous is None:
        return "first_received"
      if section.start_m <= progress < section.end_m:
        return "current_worsened" if previous_here in (1, 2) and previous_here < section.code else "entered_restriction"
      seen = [s.code for s in previous.sections if s.code in (2, 3) and _overlaps(s, section)]
      return "preview" if max(seen, default=0) >= section.code else "late_update"
    if action == "slow_restore":
      return "current_improved" if previous_here == 3 else "entered_slow"
    return "updated_to_good" if previous_here in (2, 3) else "entered_good"

  def update(self, target_kph: float, ego_kph: float, sm: Any, *, engaged: bool,
             manual_speed_change: bool = False, gas_pressed: bool = False,
             clear_target_kph: float | None = None, lead_recognized: bool = False,
             now_s: float | None = None) -> tuple[float, str]:
    """Return (setpoint, action): slow/jam/slow_restore/clear or empty."""
    sample_time = time.monotonic() if now_s is None else now_s
    self._integrate_odometry(ego_kph, sample_time)
    eligible = (engaged and not manual_speed_change and not gas_pressed
                and math.isfinite(target_kph) and math.isfinite(ego_kph))
    snapshot, missing = self.source(sm, sample_time)
    self.last_snapshot = snapshot
    if snapshot is None:
      if missing == "guidance_ended":
        self.release_restriction(missing)
        if self.route_key is not None:
          self.reset()
      self.safe_data_gap = True
      self.guided_off_route |= missing == "off_route"
      self._clear_candidate()
      self._hold(f"no_data:{missing}")
      return target_kph, ""

    # Length updates alone do not establish a different route, particularly
    # for SafeGuiding's moving horizon.
    route_key = (snapshot.session_id, snapshot.safe_ahead)
    if not eligible and not snapshot.safe_ahead:
      self._hold_ineligible(snapshot, engaged, manual_speed_change, gas_pressed)
      self._clear_candidate()
      return target_kph, ""
    if self.route_key != route_key:
      previous = self.current_snapshot
      previous_position = self.position_m
      if (self.safe_data_gap and self.restricted_zone is not None and previous is not None
          and previous.safe_ahead == snapshot.safe_ahead):
        # A new transport session after loss can still be the same road.
        # Keep its ceiling until the uncertain zone can safely be retired.
        self._rebase(snapshot, previous_position - snapshot.progress_m, previous_position, False,
                     reconnected=True)
        self.safe_last = None
        self.guided_off_route = False
      else:
        self.release_restriction("new_route")
        self.reset()
      self.route_key = route_key
      self._emit("frame", "new_route", snapshot)

    # A SafeGuiding sample is used only when its coordinates are related to
    # the previous ones, or when nothing processed has to be carried over.
    # Restoration still requires the caller's trusted target and interlocks.
    if snapshot.safe_ahead and not self._track_safe_frame(snapshot, sample_time, ego_kph):
      self._clear_candidate()
      return target_kph, ""
    if self.current_snapshot is None or snapshot.sequence != self.current_snapshot.sequence:
      if not snapshot.safe_ahead:
        self._track_guided_frame(snapshot)
      self.previous_snapshot, self.current_snapshot = self.current_snapshot, snapshot

    if not eligible:
      self._hold_ineligible(snapshot, engaged, manual_speed_change, gas_pressed)
      self._clear_candidate()
      return target_kph, ""
    self._retire_unanchored(snapshot)
    self._refresh_boundaries(snapshot)
    section, action, hold = self._select_action(snapshot, clear_target_kph)
    if section is None:
      self._clear_candidate()
      if not lead_recognized:
        setpoint, action = self._lower_after_wait(snapshot, target_kph)
        if action:
          return setpoint, action
      self._hold(hold, snapshot, self._zone_key(), **self._zone_fields(self.restricted_zone))
      return target_kph, ""

    # Match the candidate by interval overlap across successive route updates,
    # not by exact boundaries (which can change between heartbeats).
    if (self.candidate_section is None or self.candidate_action != action
        or not _same_traffic_area(self.candidate_section.start_m, self.candidate_section.end_m,
                                  section.start_m, section.end_m)):
      self.candidate_section, self.candidate_action = section, action
      self.candidate_sequence = snapshot.sequence
      self.candidate_reason = self._action_reason(snapshot, section, action)
      self.candidate_previous_code = _code_at(self.previous_snapshot, snapshot.progress_m)
      return target_kph, ""
    if self.candidate_sequence == snapshot.sequence:
      return target_kph, ""
    reason, previous_code = self.candidate_reason, self.candidate_previous_code
    self._clear_candidate()
    setpoint, action = self._apply(snapshot, section, action, target_kph, clear_target_kph, lead_recognized)
    if action:
      waiting = action in ("slow", "jam") and self.restricted_zone is not None and self.restricted_zone.lead_wait
      self.debug_hold_key = None
      self._emit("lead_wait" if waiting else "action", reason, snapshot, previous_code=previous_code, action=action,
                 set_before=target_kph, set_after=setpoint,
                 section_start_m=section.start_m, section_end_m=section.end_m, section_code=section.code,
                 **self._zone_fields(self.restricted_zone))
      if waiting:
        return target_kph, ""
    return setpoint, action

  def _lower_after_wait(self, snapshot: RouteTrafficSnapshot, target_kph: float) -> tuple[float, str]:
    """The reduction that waited for a car ahead, made once it is lost near or inside a slow/jam section."""
    zone = self.restricted_zone
    section = _approaching(snapshot, (2, 3)) if zone is not None and zone.lead_wait else None
    if zone is None or section is None:
      return target_kph, ""
    cap_kph = TRAFFIC_CAPS[section.code][1]
    zone.lead_wait = cap_kph > TRAFFIC_CAPS[zone.strongest_code][1]  # a jam reported as slow now may still come back
    if target_kph <= cap_kph:
      return target_kph, ""
    action = "jam" if section.code == 3 else "slow"
    self.debug_hold_key = None
    self._emit("action", "lead_lost", snapshot, action=action, set_before=target_kph, set_after=cap_kph,
               section_start_m=section.start_m, section_end_m=section.end_m, section_code=section.code,
               **self._zone_fields(zone))
    return cap_kph, action

  def _zone_key(self) -> Any:
    zone = self.restricted_zone
    # Identity, not position: a rebase moves the zone without changing the hold.
    return None if zone is None else (id(zone), zone.strongest_code, zone.anchored, zone.clear_done)

  def _hold_ineligible(self, snapshot: RouteTrafficSnapshot, engaged: bool, manual: bool, gas: bool) -> None:
    if self.candidate_section is None or self.debug_log is None:
      return
    reason = "driver_override" if (manual or gas) else "not_engaged"
    self._hold(reason, snapshot, (self.candidate_action, self.candidate_section.start_m),
               pending_action=self.candidate_action)

  def _apply(self, snapshot: RouteTrafficSnapshot, section: TrafficSection, action: str,
             target_kph: float, clear_target_kph: float | None, lead_recognized: bool = False) -> tuple[float, str]:
    if action == "clear":
      if self.restricted_zone is None:
        return target_kph, ""
      self.restricted_zone.clear_done = True
      self.release_restriction("clear")
      return float(clear_target_kph), "clear"

    if action == "slow_restore":
      prior = self.restricted_zone
      if prior is None or prior.strongest_code != 3:
        return target_kph, ""
      zone = self._match_zone(section)
      if zone is None or not zone.anchored:
        zone = ProcessedTrafficZone(section.start_m, section.end_m, 2)
        self.processed_zones.append(zone)
      if zone is not prior:
        prior.clear_done = True
      zone.start_m, zone.end_m = section.start_m, section.end_m
      zone.strongest_code, zone.clear_done = 2, False
      setpoint = min(float(clear_target_kph), SLOW_MAX_SET_SPEED_KPH)
      if prior.lead_wait and lead_recognized:
        # Nothing was lowered in the jam: the slow section's own cap waits for the car ahead too.
        setpoint = max(setpoint, min(target_kph, float(clear_target_kph)))
      zone.lead_wait = setpoint > SLOW_MAX_SET_SPEED_KPH
      self.restricted_zone = zone
      return setpoint, "slow_restore"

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
      zone.anchored = True  # Worsened: re-anchored to the section seen in these coordinates.
    self.restricted_zone = zone
    zone.lead_wait = lead_recognized and target_kph > TRAFFIC_CAPS[section.code][1]
    return min(target_kph, TRAFFIC_CAPS[section.code][1]), action
