#!/usr/bin/env python3
from __future__ import annotations

from collections.abc import Callable
import math
import threading
import time
from typing import Any, Protocol

from openpilot.selfdrive.carrot.route_traffic import extract_route_traffic
from openpilot.selfdrive.carrot.navi_signal_hud import build_signal_hud
from openpilot.selfdrive.carrot.navi_signal_legacy import read_legacy_signal_hud
from openpilot.selfdrive.carrot.navi_traffic_events import TrafficEventLog, build_traffic_events

class _NavigationSnapshotSource(Protocol):
  def cereal_snapshot(self) -> dict[str, Any]: ...
  def record_cereal_publish(self, error: str | None = None) -> None: ...
  def wait_for_state_change(self, timeout: float) -> bool: ...


SCHEMA_VERSION = 1
PUBLISH_HEARTBEAT_SECONDS = 0.5
PUBLISH_COALESCE_SECONDS = 0.05
MAX_AHEAD_LANES = 8
MAX_LANE_VALUES = 16
MAX_ROUTE_POINTS = 256
MAX_ROAD_LIMIT_KPH = 200
ROAD_LIMIT_STEP_KPH = 10

def _dict(value: Any) -> dict[str, Any]:
  return value if isinstance(value, dict) else {}


def _list(value: Any) -> list[Any]:
  return value if isinstance(value, list) else []


def _finite(value: Any, default: float = 0.0,
            minimum: float | None = None, maximum: float | None = None) -> float:
  try:
    parsed = float(value)
  except (TypeError, ValueError, OverflowError):
    return default
  if not math.isfinite(parsed):
    return default
  if minimum is not None:
    parsed = max(minimum, parsed)
  if maximum is not None:
    parsed = min(maximum, parsed)
  return parsed


def _integer(value: Any, default: int = 0,
             minimum: int | None = None, maximum: int | None = None) -> int:
  # Preserve UInt64 sequence/timestamp precision instead of rounding via float.
  parsed = value if type(value) is int else int(_finite(value, float(default)))
  if minimum is not None:
    parsed = max(minimum, parsed)
  if maximum is not None:
    parsed = min(maximum, parsed)
  return parsed


def _valid_road_limit_kph(value: Any) -> int | None:
  if (type(value) not in (int, float) or not 0 < value <= MAX_ROAD_LIMIT_KPH
      or not math.isfinite(value) or value != int(value)):
    return None
  road_limit = _integer(value)
  return road_limit if (
    0 < road_limit <= MAX_ROAD_LIMIT_KPH
    and road_limit % ROAD_LIMIT_STEP_KPH == 0
  ) else None


def _text(value: Any, maximum: int) -> str:
  return str(value or "")[:maximum]


def _int16_list(value: Any) -> list[int]:
  return [
    _integer(item, minimum=-32768, maximum=32767)
    for item in _list(value)[:MAX_LANE_VALUES]
  ]


def _record(snapshot: dict[str, Any], name: str) -> dict[str, Any]:
  return _dict(_dict(snapshot.get("items")).get(name))


def _meta(record: dict[str, Any]) -> dict[str, Any]:
  return {
    "present": bool(record.get("present", False)),
    "sequence": _integer(record.get("sequence"), minimum=0),
    "sourceTimestampMillis": _integer(record.get("source_timestamp_ms"), minimum=0),
    "receivedMonoTimeNanos": _integer(record.get("received_mono_ns"), minimum=0),
  }


def _guidance(snapshot: dict[str, Any], name: str) -> dict[str, Any]:
  record = _record(snapshot, name)
  value = _dict(record.get("value")) if record.get("present") else {}
  point = _dict(value.get("point"))
  point_valid = point.get("lat") is not None and point.get("lon") is not None
  meta = _meta(record)
  distance = _finite(value.get("distance_m"), default=math.nan)
  turn_type = value.get("turn_type")
  # Passed/invalid points must not turn into a fresh zero-distance maneuver.
  meta["present"] = bool(
    meta["present"] and math.isfinite(distance) and 0 <= distance <= 2_000_000
    and type(turn_type) is int and 0 <= turn_type <= 100_000
  )
  return {
    "meta": meta,
    "distanceM": _integer(value.get("distance_m"), minimum=0, maximum=2_000_000),
    "timeSec": _integer(value.get("time_sec"), minimum=0, maximum=604_800),
    "turnType": _integer(value.get("turn_type"), default=-1, minimum=-1, maximum=100_000),
    "roadName": _text(value.get("road_name"), 96),
    "mainText": _text(value.get("main_text"), 160),
    "nearDirection": _text(value.get("near_direction"), 96),
    "midDirection": _text(value.get("mid_direction"), 96),
    "farDirection": _text(value.get("far_direction"), 96),
    "pointValid": point_valid,
    "latitude": _finite(point.get("lat"), minimum=-90.0, maximum=90.0),
    "longitude": _finite(point.get("lon"), minimum=-180.0, maximum=180.0),
  }


def _lane(record: dict[str, Any], value: Any) -> dict[str, Any]:
  lane = _dict(value)
  return {
    "meta": _meta(record),
    "count": _integer(lane.get("count"), minimum=0, maximum=16),
    "distanceM": _integer(lane.get("distance_m"), minimum=0, maximum=2_000_000),
    "visible": bool(lane.get("visible", True)),
    "lanePlay": bool(lane.get("lane_play", False)),
    "currentLane": _integer(lane.get("current_lane"), default=-1, minimum=-1, maximum=16),
    "turnCode": _integer(lane.get("turn_code"), default=-1, minimum=-1, maximum=100_000),
    "turnInfo": _int16_list(lane.get("turn_info")),
    "etcInfo": _int16_list(lane.get("etc_info")),
    "available": _int16_list(lane.get("available")),
    "guideLineColor": _integer(lane.get("guide_line_color"), minimum=-32768, maximum=32767),
    "roadCategory": _integer(lane.get("road_category"), minimum=-32768, maximum=32767),
    "roadCategoryValid": type(lane.get("road_category")) is int and 0 <= lane["road_category"] <= 12,
    "voiceCode": _integer(lane.get("voice_code"), minimum=-32768, maximum=32767),
  }


def _signal_light(value: Any) -> tuple[bool, bool, int]:
  light = _dict(value)
  if not light:
    return False, False, 0
  return True, light.get("on") is True, _integer(light.get("remain_sec"), minimum=0, maximum=999)


def build_carrot_navi_payload(snapshot: dict[str, Any], publish_mono_ns: int | None = None,
                              legacy_signal_hud: dict[str, Any] | None = None) -> dict[str, Any]:
  vehicle_record = _record(snapshot, "vehicle")
  vehicle = _dict(vehicle_record.get("value")) if vehicle_record.get("present") else {}
  latitude = _finite(vehicle.get("lat"), default=math.nan)
  longitude = _finite(vehicle.get("lon"), default=math.nan)
  vehicle_meta = _meta(vehicle_record)
  vehicle_meta["present"] = bool(
    vehicle_meta["present"] and not isinstance(vehicle.get("lat"), bool)
    and not isinstance(vehicle.get("lon"), bool)
    and -90.0 <= latitude <= 90.0 and -180.0 <= longitude <= 180.0
  )

  lane_record = _record(snapshot, "lane_current")
  lane_value = lane_record.get("value") if lane_record.get("present") else None
  ahead_record = _record(snapshot, "lane_ahead")
  ahead_values = _list(ahead_record.get("value")) if ahead_record.get("present") else []

  speed_record = _record(snapshot, "speed")
  speed = _dict(speed_record.get("value")) if speed_record.get("present") else {}
  sdi = _dict(speed.get("sdi"))
  secondary_sdi = _dict(speed.get("sdi_secondary"))
  section = _dict(speed.get("section"))
  road_limit_kph = _valid_road_limit_kph(speed.get("road_limit_kph"))
  road_limit_valid = road_limit_kph is not None

  # Prefer a currently connected V2 signal over legacy TCP/HTTP telemetry.
  # Neither path is promoted to carrotMan.trafficState or any control input.
  signal_hud = build_signal_hud(snapshot)
  if not signal_hud["meta"]["present"] and legacy_signal_hud is not None:
    signal_hud = legacy_signal_hud
  traffic_record = _record(snapshot, "traffic_signal")
  traffic = _dict(traffic_record.get("value")) if traffic_record.get("present") else {}
  lights = _dict(traffic.get("lights"))
  red_valid, red_on, red_remain = _signal_light(lights.get("red"))
  left_valid, left_on, left_remain = _signal_light(lights.get("left"))
  green_valid, green_on, green_remain = _signal_light(lights.get("green"))
  right_valid, right_on, right_remain = _signal_light(lights.get("right"))
  uturn_valid, uturn_on, uturn_remain = _signal_light(lights.get("uturn"))
  ui_counter = _dict(traffic.get("ui_counter"))

  crossroad_record = _record(snapshot, "crossroad")
  crossroad = _dict(crossroad_record.get("value")) if crossroad_record.get("present") else {}

  route_record = _record(snapshot, "route")
  route = _dict(route_record.get("value")) if route_record.get("present") else {}
  traffic_present, traffic_sections = extract_route_traffic(route)
  # Recognize the explicit marker emitted by v133 Custom SafeTraffic. Do not
  # interpret an arbitrary unguided route as a forward-road preview.
  safe_ahead = (route.get("safe_guidance_ahead") is True or
                route.get("source") == "naver_safe_guidance_ahead")
  polyline = []
  for point_value in _list(route.get("polyline"))[:MAX_ROUTE_POINTS]:
    point = _dict(point_value)
    lat = _finite(point.get("lat"), default=math.nan)
    lon = _finite(point.get("lon"), default=math.nan)
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
      continue
    polyline.append({
      "latitude": lat,
      "longitude": lon,
    })

  status_record = _record(snapshot, "navigation_status")
  status = _dict(status_record.get("value")) if status_record.get("present") else {}
  status_meta = _meta(status_record)
  status_meta["present"] = bool(
    status_meta["present"] and type(status.get("guidance_active")) is bool
    and type(status.get("off_route")) is bool
  )

  if safe_ahead:
    # Reject partial/mixed provenance, simulated GPS, and inconsistent offsets.
    total = route.get("total_distance_m")
    remain = route.get("remain_distance_m")
    moved = route.get("moved_distance_m")
    if not (route.get("safe_guidance_ahead") is True
            and route.get("source") == "naver_safe_guidance_ahead"
            and route.get("traffic_source") in ("naver_traffic_status", "naver_route_sections", "naver_route_traffics")
            and status_meta["present"] and status.get("mode") == "guidance"
            and status.get("guidance_active") is True and status.get("off_route") is False
            and vehicle_meta["present"] and vehicle.get("virtual_gps") is False
            and type(total) is int and type(remain) is int and type(moved) is int
            and 0 < remain <= total <= 2_000_000 and moved == total - remain):
      traffic_present, traffic_sections = False, []

  return {
    "schemaVersion": SCHEMA_VERSION,
    "generation": _integer(snapshot.get("generation"), minimum=0),
    "sessionId": _text(snapshot.get("session_id"), 32),
    "publishMonoTimeNanos": publish_mono_ns if publish_mono_ns is not None else time.monotonic_ns(),
    "connected": bool(snapshot.get("connected", False)),
    "vehicle": {
      "meta": vehicle_meta,
      "latitude": latitude if vehicle_meta["present"] else 0.0,
      "longitude": longitude if vehicle_meta["present"] else 0.0,
      "headingDeg": _finite(vehicle.get("heading_deg"), minimum=0.0, maximum=360.0),
      "speedKph": _finite(vehicle.get("speed_kph"), minimum=0.0, maximum=300.0),
      "roadName": _text(vehicle.get("road_name"), 96),
      "virtualGps": bool(vehicle.get("virtual_gps", False)),
    },
    "guidanceCurrent": _guidance(snapshot, "guidance_current"),
    "guidanceNext": _guidance(snapshot, "guidance_next"),
    "laneCurrent": _lane(lane_record, lane_value),
    "laneAhead": [
      _lane(ahead_record, value)
      for value in ahead_values[:MAX_AHEAD_LANES]
    ],
    "speed": {
      "meta": _meta(speed_record),
      "currentKph": _finite(speed.get("current_kph"), minimum=0.0, maximum=300.0),
      "roadLimitValid": road_limit_valid,
      "roadLimitKph": _integer(road_limit_kph, minimum=0, maximum=MAX_ROAD_LIMIT_KPH),
      "sdiPresent": bool(sdi),
      "sdiType": _integer(sdi.get("type"), default=-1, minimum=-1, maximum=100_000),
      "sdiDistanceM": _integer(sdi.get("distance_m"), minimum=0, maximum=2_000_000),
      "sdiSpeedLimitKph": _integer(sdi.get("speed_limit_kph"), minimum=0, maximum=300),
      "sdiSectionType": _integer(sdi.get("section_type"), default=-1, minimum=-1, maximum=100_000),
      "sdiBlockType": _integer(sdi.get("block_type"), default=-1, minimum=-1, maximum=100_000),
      "sdiBlockSpeedKph": _integer(sdi.get("block_speed_kph"), minimum=0, maximum=300),
      "sdiBlockDistanceM": _integer(sdi.get("block_distance_m"), minimum=0, maximum=2_000_000),
      "secondarySdiPresent": bool(secondary_sdi),
      "secondarySdiType": _integer(secondary_sdi.get("type"), default=-1, minimum=-1, maximum=100_000),
      "secondarySdiDistanceM": _integer(secondary_sdi.get("distance_m"), minimum=0, maximum=2_000_000),
      "secondarySdiSpeedLimitKph": _integer(secondary_sdi.get("speed_limit_kph"), minimum=0, maximum=300),
      "secondarySdiSectionType": _integer(secondary_sdi.get("section_type"), default=-1, minimum=-1, maximum=100_000),
      "secondarySdiBlockType": _integer(secondary_sdi.get("block_type"), default=-1, minimum=-1, maximum=100_000),
      "secondarySdiBlockSpeedKph": _integer(secondary_sdi.get("block_speed_kph"), minimum=0, maximum=300),
      "secondarySdiBlockDistanceM": _integer(secondary_sdi.get("block_distance_m"), minimum=0, maximum=2_000_000),
      "sectionPresent": bool(section),
      "sectionActive": section.get("active") is True,
      "sectionSpeedLimitKph": _integer(section.get("speed_limit_kph"), minimum=0, maximum=300),
      "sectionAverageKph": _finite(section.get("average_kph"), minimum=0.0, maximum=300.0),
      "sectionOverallAverageKph": _finite(section.get("overall_average_kph"), minimum=0.0, maximum=300.0),
      "sectionRemainingDistanceM": _finite(section.get("remaining_distance_m"), minimum=0.0, maximum=2_000_000.0),
      "sectionRemainingTimeSec": _integer(section.get("remaining_time_sec"), minimum=0, maximum=604_800),
      "sectionProgress": _finite(section.get("progress"), minimum=0.0, maximum=1.0),
      "sectionSuspended": section.get("suspended") is True,
      "sectionOffRoute": section.get("off_route") is True,
    },
    "signalHud": signal_hud,
    "trafficSignal": {
      "meta": _meta(traffic_record),
      "visible": bool(traffic.get("visible", False)),
      "distanceM": _integer(traffic.get("distance_m"), minimum=0, maximum=100_000),
      "distanceValid": type(traffic.get("distance_m")) is int and 0 <= traffic["distance_m"] <= 100_000,
      "source": _text(traffic.get("source"), 32),
      "redValid": red_valid,
      "redOn": red_on,
      "redRemainSec": red_remain,
      "leftValid": left_valid,
      "leftOn": left_on,
      "leftRemainSec": left_remain,
      "greenValid": green_valid,
      "greenOn": green_on,
      "greenRemainSec": green_remain,
      "rightValid": right_valid,
      "rightOn": right_on,
      "rightRemainSec": right_remain,
      "uturnValid": uturn_valid,
      "uturnOn": uturn_on,
      "uturnRemainSec": uturn_remain,
      "uiCounterValid": ui_counter.get("remain_sec") is not None,
      "uiCounterRemainSec": _integer(ui_counter.get("remain_sec"), minimum=0, maximum=999),
    },
    "crossroad": {
      "meta": _meta(crossroad_record),
      "visible": bool(crossroad.get("visible", False)),
      "distanceM": _integer(crossroad.get("distance_m"), minimum=0, maximum=100_000),
      "imageCode": _integer(crossroad.get("image_code"), minimum=0, maximum=2_147_483_647),
      "imageUrl": _text(crossroad.get("image_url"), 512),
    },
    "route": {
      "meta": _meta(route_record),
      "remainingDistanceM": _integer(route.get("remain_distance_m"), minimum=0, maximum=2_000_000),
      "remainingTimeSec": _integer(route.get("remain_time_sec"), minimum=0, maximum=604_800),
      "movedDistanceM": _integer(route.get("moved_distance_m"), minimum=0, maximum=2_000_000),
      "movedTimeSec": _integer(route.get("moved_time_sec"), minimum=0, maximum=604_800),
      "totalDistanceM": _integer(route.get("total_distance_m"), minimum=0, maximum=2_000_000),
      "polyline": polyline,
      "trafficPresent": traffic_present,
      "trafficSections": traffic_sections,
      "safeGuidanceAhead": safe_ahead,
    },
    "navigationStatus": {
      "meta": status_meta,
      "mode": _text(status.get("mode"), 32),
      "guidanceActive": status.get("guidance_active") is True,
      "offRoute": status.get("off_route") is True,
      "routePresent": status.get("route_present") is True,
    },
    # Forward incidents on the guidance or SafeGuiding path (display only).
    "trafficEvents": build_traffic_events(status_meta, status, vehicle_meta["present"], vehicle),
  }


def _cloudlog_event(event: str, fields: dict[str, Any]) -> None:
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.event(event, **fields)
  except Exception:
    pass  # a diagnostic must never interrupt publishing


class CarrotNaviCerealPublisher:
  def __init__(self, receiver: _NavigationSnapshotSource, messaging_module: Any | None = None) -> None:
    if messaging_module is None:
      import cereal.messaging
      messaging_module = cereal.messaging
    self.receiver = receiver
    self.messaging = messaging_module
    self.pm = messaging_module.PubMaster(["carrotNavi"])
    self._stop = threading.Event()
    self._thread: threading.Thread | None = None
    self._traffic_event_log = TrafficEventLog()
    self.event_log: Callable[[str, dict[str, Any]], None] = _cloudlog_event  # traffic event state changes only

  def start(self) -> None:
    if self._thread is None:
      self._stop.clear()
      self._thread = threading.Thread(target=self._run, name="carrot_navi_cereal", daemon=True)
      self._thread.start()

  def stop(self) -> None:
    self._stop.set()
    if self._thread is not None:
      self._thread.join(timeout=1.0)
    self._thread = None

  def publish_once(self, snapshot: dict[str, Any] | None = None) -> int:
    if snapshot is None:
      snapshot = self.receiver.cereal_snapshot()
    message = self.messaging.new_message("carrotNavi", valid=True)
    payload = build_carrot_navi_payload(snapshot, legacy_signal_hud=read_legacy_signal_hud())
    message.carrotNavi = payload
    self.pm.send("carrotNavi", message)
    self.receiver.record_cereal_publish()
    self._log_traffic_events(snapshot, payload["trafficEvents"])
    return _integer(snapshot.get("generation"), minimum=0)

  def _log_traffic_events(self, snapshot: dict[str, Any], events: dict[str, Any]) -> None:
    try:
      if not snapshot.get("connected", False):
        fields = self._traffic_event_log.update(None, "control_disconnected")
      elif not events["meta"]["present"]:
        fields = self._traffic_event_log.update(None, _text(_record(snapshot, "navigation_status").get("reason"), 32) or "absent")
      else:
        fields = self._traffic_event_log.update(events, "update")
      if fields is not None:
        self.event_log("carrot_navi_traffic_events", fields)
    except Exception:
      self.event_log = lambda _event, _fields: None

  def _run(self) -> None:
    last_generation = -1
    last_publish = 0.0
    while not self._stop.is_set():
      elapsed = time.monotonic() - last_publish
      self.receiver.wait_for_state_change(max(0.0, PUBLISH_HEARTBEAT_SECONDS - elapsed))
      if self._stop.is_set():
        return
      elapsed = time.monotonic() - last_publish
      if elapsed < PUBLISH_COALESCE_SECONDS and self._stop.wait(PUBLISH_COALESCE_SECONDS - elapsed):
        return
      snapshot = self.receiver.cereal_snapshot()
      generation = _integer(snapshot.get("generation"), minimum=0)
      if generation == last_generation and time.monotonic() - last_publish < PUBLISH_HEARTBEAT_SECONDS:
        continue
      try:
        last_generation = self.publish_once(snapshot)
      except Exception as exc:
        self.receiver.record_cereal_publish(str(exc))
      last_publish = time.monotonic()
