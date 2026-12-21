from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Any


MAX_ROUTE_POINTS = 256
MAX_ROAD_LIMIT_KPH = 200
ROAD_LIMIT_STEP_KPH = 10
CARROT_NAVI_TIMEOUT = 1.0
# Matches the receiver's per-item heartbeat timeout, independently of service publication.
CARROT_NAVI_ITEM_TIMEOUT = 3.0
# OEM navigation provides speed-bump control; ignore only the app's SDI type 22.
CARROT_NAVI_SPEED_BUMP_SDI_TYPE = 22

# CarrotNavi driving modes (navigationStatus + route), independent of which items arrive.
# The custom APK reports SafeGuiding (안심주행) as mode='guidance', guidanceActive=True with
# routePresent=False and an explicit route.safeGuidanceAhead marker; destination guidance has
# routePresent=True. Being connected, or receiving a route item, is not destination guidance.
CARROT_NAVI_MODE_GUIDANCE = "guidance"          # destination route guidance
CARROT_NAVI_MODE_REROUTING = "rerouting"        # destination route, off route / recomputing
CARROT_NAVI_MODE_SAFE = "safe_driving"          # connected without a destination route
CARROT_NAVI_MODE_UNKNOWN = "unknown"            # connected, navigation status missing or stale
CARROT_NAVI_MODE_DISCONNECTED = "disconnected"  # no live CarrotNavi session


@dataclass(frozen=True)
class NaviGuidanceControl:
  present: bool
  sequence: int
  distance_m: int = 0
  turn_type: int = -1
  main_text: str = ""
  near_direction: str = ""
  far_direction: str = ""


@dataclass(frozen=True)
class NaviVehicleControl:
  present: bool
  sequence: int
  latitude: float = 0.0
  longitude: float = 0.0
  heading_deg: float = 0.0
  speed_kph: float = 0.0
  road_name: str = ""
  received_mono_time_ns: int = 0


@dataclass(frozen=True)
class NaviSpeedControl:
  present: bool
  sequence: int
  road_limit_kph: int | None = None
  sdi_present: bool = False
  sdi_type: int = -1
  sdi_distance_m: int = 0
  sdi_speed_limit_kph: int = 0
  sdi_section_type: int = -1
  sdi_block_type: int = -1
  sdi_block_speed_kph: int = 0
  sdi_block_distance_m: int = 0
  secondary_sdi_present: bool = False
  secondary_sdi_type: int = -1
  secondary_sdi_distance_m: int = 0
  secondary_sdi_speed_limit_kph: int = 0
  secondary_sdi_section_type: int = -1
  secondary_sdi_block_type: int = -1
  secondary_sdi_block_speed_kph: int = 0
  secondary_sdi_block_distance_m: int = 0
  section_active: bool = False
  section_speed_limit_kph: int = 0
  section_remaining_distance_m: int = 0


@dataclass(frozen=True)
class NaviRouteControl:
  present: bool
  sequence: int
  remaining_distance_m: int = 0
  remaining_time_sec: int = 0
  polyline: tuple[tuple[float, float], ...] = ()


@dataclass(frozen=True)
class NaviTrafficControl:
  present: bool
  sequence: int
  visible: bool = False
  distance_m: int = 0
  source: str = ""
  lamp: str = ""
  remain_sec: int = 0


@dataclass(frozen=True)
class CarrotNaviControl:
  session_id: str
  vehicle: NaviVehicleControl
  speed: NaviSpeedControl
  current: NaviGuidanceControl
  next: NaviGuidanceControl
  route: NaviRouteControl
  traffic: NaviTrafficControl
  off_route: bool = False
  guidance_active: bool = False
  road_category: int | None = None
  mode: str = CARROT_NAVI_MODE_UNKNOWN
  route_present: bool = False
  safe_guidance_ahead: bool = False


def _get(obj: Any, name: str, default: Any = None) -> Any:
  if isinstance(obj, dict):
    return obj.get(name, default)
  try:
    return getattr(obj, name)
  except Exception:
    return default


def _int(obj: Any, name: str, default: int = 0) -> int:
  try:
    return int(_get(obj, name, default))
  except (TypeError, ValueError, OverflowError):
    return default


def _float(obj: Any, name: str, default: float = 0.0) -> float:
  try:
    value = float(_get(obj, name, default))
    return value if math.isfinite(value) else default
  except (TypeError, ValueError, OverflowError):
    return default


def _text(obj: Any, name: str) -> str:
  try:
    return str(_get(obj, name, "") or "")
  except Exception:
    return ""


def _meta(item: Any, now_s: float | None = None) -> tuple[bool, int]:
  meta = _get(item, "meta")
  present = _get(meta, "present", False) is True
  if now_s is not None:
    received = _int(meta, "receivedMonoTimeNanos")
    age = now_s - received / 1e9
    present = present and received > 0 and 0.0 <= age <= CARROT_NAVI_ITEM_TIMEOUT
  return present, max(0, _int(meta, "sequence"))


def _valid_road_limit_kph(item: Any) -> int | None:
  if not bool(_get(item, "roadLimitValid", False)):
    return None
  road_limit = _int(item, "roadLimitKph")
  return road_limit if (
    0 < road_limit <= MAX_ROAD_LIMIT_KPH
    and road_limit % ROAD_LIMIT_STEP_KPH == 0
  ) else None


def _guidance(item: Any, enabled: bool, now_s: float | None = None) -> NaviGuidanceControl:
  present, sequence = _meta(item, now_s)
  present = present and enabled
  return NaviGuidanceControl(
    present=present,
    sequence=sequence,
    distance_m=max(0, _int(item, "distanceM")) if present else 0,
    turn_type=_int(item, "turnType", -1) if present else -1,
    main_text=_text(item, "mainText") if present else "",
    near_direction=_text(item, "nearDirection") if present else "",
    far_direction=_text(item, "farDirection") if present else "",
  )


def _vehicle(data: Any, now_s: float | None = None) -> NaviVehicleControl:
  item = _get(data, "vehicle")
  present, sequence = _meta(item, now_s)
  latitude = _float(item, "latitude", math.nan)
  longitude = _float(item, "longitude", math.nan)
  present = present and -90.0 <= latitude <= 90.0 and -180.0 <= longitude <= 180.0
  return NaviVehicleControl(
    present=present,
    sequence=sequence,
    latitude=latitude if present else 0.0,
    longitude=longitude if present else 0.0,
    heading_deg=_float(item, "headingDeg") % 360.0 if present else 0.0,
    speed_kph=max(0.0, _float(item, "speedKph")) if present else 0.0,
    road_name=_text(item, "roadName") if present else "",
    received_mono_time_ns=max(0, _int(_get(item, "meta"), "receivedMonoTimeNanos")),
  )


def _route(data: Any, enabled: bool = True, now_s: float | None = None) -> NaviRouteControl:
  item = _get(data, "route")
  present, sequence = _meta(item, now_s)
  present = present and enabled
  points: list[tuple[float, float]] = []
  if present:
    try:
      values = tuple(_get(item, "polyline", ()) or ())[:MAX_ROUTE_POINTS]
    except Exception:
      values = ()
    for point in values:
      latitude = _float(point, "latitude", math.nan)
      longitude = _float(point, "longitude", math.nan)
      if -90.0 <= latitude <= 90.0 and -180.0 <= longitude <= 180.0:
        points.append((latitude, longitude))
  return NaviRouteControl(
    present=present,
    sequence=sequence,
    remaining_distance_m=max(0, _int(item, "remainingDistanceM")) if present else 0,
    remaining_time_sec=max(0, _int(item, "remainingTimeSec")) if present else 0,
    polyline=tuple(points),
  )


def _traffic(data: Any, now_s: float | None = None) -> NaviTrafficControl:
  item = _get(data, "trafficSignal")
  present, sequence = _meta(item, now_s)
  visible = present and bool(_get(item, "visible", False))
  lamp = ""
  remain_sec = 0
  ui_remain = max(0, _int(item, "uiCounterRemainSec")) if bool(_get(item, "uiCounterValid", False)) else 0
  for name, prefix in (("red", "red"), ("left", "left"), ("green", "green"),
                       ("right", "right"), ("uturn", "uturn")):
    if visible and bool(_get(item, f"{prefix}Valid", False)) and bool(_get(item, f"{prefix}On", False)):
      lamp = name
      remain_sec = max(0, _int(item, f"{prefix}RemainSec")) or ui_remain
      break
  return NaviTrafficControl(
    present=present,
    sequence=sequence,
    visible=visible,
    distance_m=max(0, _int(item, "distanceM")) if present else 0,
    source=_text(item, "source") if present else "",
    lamp=lamp,
    remain_sec=remain_sec,
  )


def classify_carrot_navi_mode(status_present: bool, guidance_active: bool, off_route: bool,
                              route_present: bool, safe_guidance_ahead: bool, mode_text: str = "") -> str:
  """The CarrotNavi driving mode from one navigationStatus/route sample (no history)."""
  if not status_present:
    return CARROT_NAVI_MODE_UNKNOWN
  destination = guidance_active and route_present and mode_text != CARROT_NAVI_MODE_SAFE and not safe_guidance_ahead
  if destination:
    return CARROT_NAVI_MODE_REROUTING if off_route else CARROT_NAVI_MODE_GUIDANCE
  return CARROT_NAVI_MODE_SAFE


def parse_carrot_navi_control(data: Any, now_s: float | None = None) -> CarrotNaviControl | None:
  if _int(data, "schemaVersion") != 1 or not bool(_get(data, "connected", False)):
    return None

  if now_s is None:
    now_s = time.monotonic_ns() / 1e9
  status = _get(data, "navigationStatus")
  status_present, _ = _meta(status, now_s)
  off_route = status_present and _get(status, "offRoute", False) is True
  guidance_active = status_present and _get(status, "guidanceActive", False) is True
  route_present = status_present and _get(status, "routePresent", False) is True
  route_item = _get(data, "route")
  safe_guidance_ahead = _meta(route_item, now_s)[0] and _get(route_item, "safeGuidanceAhead", False) is True
  mode = classify_carrot_navi_mode(status_present, guidance_active, off_route, route_present,
                                   safe_guidance_ahead, _text(status, "mode"))
  # The route item (geometry for the route source) keeps its existing gate. Turn guidance
  # (and with it ATC) belongs only to destination guidance, never to SafeGuiding.
  guidance_allowed = guidance_active and not off_route
  destination_guidance = mode == CARROT_NAVI_MODE_GUIDANCE

  speed_item = _get(data, "speed")
  speed_present, speed_sequence = _meta(speed_item, now_s)
  road_limit_kph = _valid_road_limit_kph(speed_item) if speed_present else None

  # Keep other SDI warnings/cameras and section control, but never use Carrot Navi
  # speed-bump events (primary or secondary) for openpilot speed control.
  sdi_present = (speed_present and bool(_get(speed_item, "sdiPresent", False))
                 and status_present and not off_route
                 and _int(speed_item, "sdiType", -1) != CARROT_NAVI_SPEED_BUMP_SDI_TYPE)
  secondary_sdi_present = (
    speed_present and bool(_get(speed_item, "secondarySdiPresent", False)) and status_present and not off_route
    and _int(speed_item, "secondarySdiType", -1) != CARROT_NAVI_SPEED_BUMP_SDI_TYPE
  )
  section_present = speed_present and bool(_get(speed_item, "sectionPresent", False))
  section_active = (
    section_present
    and bool(_get(speed_item, "sectionActive", False))
    and not bool(_get(speed_item, "sectionSuspended", False))
    and not bool(_get(speed_item, "sectionOffRoute", False))
    and status_present
    and not off_route
  )
  section_limit = max(0, _int(speed_item, "sectionSpeedLimitKph")) if section_active else 0
  section_distance = max(0, round(_float(speed_item, "sectionRemainingDistanceM"))) if section_active else 0
  section_active = section_active and section_limit > 0

  speed = NaviSpeedControl(
    present=speed_present,
    sequence=speed_sequence,
    road_limit_kph=road_limit_kph,
    sdi_present=sdi_present,
    sdi_type=_int(speed_item, "sdiType", -1) if sdi_present else -1,
    sdi_distance_m=max(0, _int(speed_item, "sdiDistanceM")) if sdi_present else 0,
    sdi_speed_limit_kph=max(0, _int(speed_item, "sdiSpeedLimitKph")) if sdi_present else 0,
    sdi_section_type=_int(speed_item, "sdiSectionType", -1) if sdi_present else -1,
    sdi_block_type=_int(speed_item, "sdiBlockType", -1) if sdi_present else -1,
    sdi_block_speed_kph=max(0, _int(speed_item, "sdiBlockSpeedKph")) if sdi_present else 0,
    sdi_block_distance_m=max(0, _int(speed_item, "sdiBlockDistanceM")) if sdi_present else 0,
    secondary_sdi_present=secondary_sdi_present,
    secondary_sdi_type=_int(speed_item, "secondarySdiType", -1) if secondary_sdi_present else -1,
    secondary_sdi_distance_m=max(0, _int(speed_item, "secondarySdiDistanceM")) if secondary_sdi_present else 0,
    secondary_sdi_speed_limit_kph=max(0, _int(speed_item, "secondarySdiSpeedLimitKph")) if secondary_sdi_present else 0,
    secondary_sdi_section_type=_int(speed_item, "secondarySdiSectionType", -1) if secondary_sdi_present else -1,
    secondary_sdi_block_type=_int(speed_item, "secondarySdiBlockType", -1) if secondary_sdi_present else -1,
    secondary_sdi_block_speed_kph=(
      max(0, _int(speed_item, "secondarySdiBlockSpeedKph")) if secondary_sdi_present else 0
    ),
    secondary_sdi_block_distance_m=(
      max(0, _int(speed_item, "secondarySdiBlockDistanceM")) if secondary_sdi_present else 0
    ),
    section_active=section_active,
    section_speed_limit_kph=section_limit if section_active else 0,
    section_remaining_distance_m=section_distance if section_active else 0,
  )

  lane = _get(data, "laneCurrent")
  lane_present, _ = _meta(lane, now_s)
  road_category = _int(lane, "roadCategory") if lane_present and _get(lane, "roadCategoryValid", False) is True else None
  if road_category is not None and not 0 <= road_category <= 12:
    road_category = None

  return CarrotNaviControl(
    session_id=_text(data, "sessionId"),
    vehicle=_vehicle(data, now_s),
    speed=speed,
    current=_guidance(_get(data, "guidanceCurrent"), destination_guidance, now_s),
    next=_guidance(_get(data, "guidanceNext"), destination_guidance, now_s),
    route=_route(data, guidance_allowed, now_s),
    traffic=_traffic(data, now_s),
    off_route=off_route,
    guidance_active=guidance_active,
    road_category=road_category,
    mode=mode,
    route_present=route_present,
    safe_guidance_ahead=safe_guidance_ahead,
  )


def get_carrot_navi_control(sm, now: float | None = None) -> CarrotNaviControl | None:
  """Accept only a received, current service heartbeat from a live session."""
  service = "carrotNavi"
  try:
    if not (sm.seen[service] and sm.alive[service] and sm.valid[service]):
      return None
    now_s = time.monotonic() if now is None else now
    age = now_s - sm.recv_time[service]
    if not 0.0 <= age <= CARROT_NAVI_TIMEOUT:
      return None
    navi = parse_carrot_navi_control(sm[service], now_s=now_s)
  except (KeyError, AttributeError, TypeError):
    return None
  return navi if navi is not None and navi.session_id else None


def reuse_carrot_navi_control(sm, sample, now: float) -> CarrotNaviControl | None:
  """Reuse a decoded sample only within the same SubMaster.update() cycle.

  This fork checks heartbeat and per-item expiry independently. Re-evaluate
  if any validity boundary was crossed while route/vision work ran. Never
  cache across update cycles or bypass the existing parser on a failed check.
  """
  read_at, navi = sample
  service = "carrotNavi"
  if navi is not None and math.isfinite(read_at) and math.isfinite(now) and read_at <= now:
    try:
      if (sm.seen[service] and sm.alive[service] and sm.valid[service]
          and 0.0 <= read_at - sm.recv_time[service] <= CARROT_NAVI_TIMEOUT
          and 0.0 <= now - sm.recv_time[service] <= CARROT_NAVI_TIMEOUT):
        data = sm[service]
        # All time-sensitive items consulted by parse_carrot_navi_control.
        items = ("navigationStatus", "vehicle", "speed", "guidanceCurrent",
                 "guidanceNext", "route", "trafficSignal", "laneCurrent")
        if all(_meta(_get(data, item), read_at)[0] == _meta(_get(data, item), now)[0] for item in items):
          return navi
    except (KeyError, AttributeError, TypeError):
      pass
  return get_carrot_navi_control(sm, now=now)
