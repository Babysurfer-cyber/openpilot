"""Forward traffic events (돌발정보) from CarrotNM, carried in navigation_status.traffic_events.

The phone collects Naver's accidents, construction, events, closures and disasters
that lie on the current guidance path (destination guidance) or on the predicted
SafeGuiding path, ahead of the vehicle, and measures each along that path.
This module validates that list and maps Naver's codes to a HUD category.

Display only: nothing here may feed cruise, ATC, lane change, signal or any
other control decision.
"""
from __future__ import annotations

import math
from typing import Any

SUPPORTED_VERSION = 1
MAX_EVENTS = 10
MAX_DISTANCE_M = 2_000_000
MAX_TEXT = 160
PATHS = ("route", "safe")
SOURCES = ("naver_route_accidents", "naver_safe_path_accidents")
# The collector re-evaluates every snapshot. These reasons are short position or
# path glitches, so a HUD may keep the previous event for a moment. Every other
# invalid reason (route_off, not_guiding, ...) ends the display at once.
TRANSIENT_REASONS = frozenset(("no_position", "vehicle_off_path", "no_path", "bad_path", "error"))
# A removed event this close was passed rather than cleared by Naver.
PASSED_NEAR_M = 150

# HUD categories (cereal TrafficEvent.category).
NONE, ACCIDENT, CONSTRUCTION, CEREMONY, CONTROL, DISASTER, OTHER = range(7)
CATEGORY_NAMES = ("none", "accident", "construction", "event", "control", "disaster", "other")

# Naver EventCode values (com.naver.maps.navi.v2.shared.api.route.constants.EventCode).
CODE_ACCIDENT, CODE_CONSTRUCTION, CODE_WEATHER, CODE_CEREMONY, CODE_REGULATION = 1, 2, 3, 4, 5
CODE_DISASTER = 10
# Public-transport notices (NonStop 6, Suspension 7, TemporaryShutdown 8, Delay 9,
# TEMPORARY_DETOUR 11): Naver's own map shows them with its generic warning icon.
PUBTRANS_CODES = frozenset((6, 7, 8, 9, 11))


def category_for(event_code: int, restricted: bool) -> int:
  """Naver's icon rule (TrafficEvent.getIconType) reduced to the six HUD categories.

  Naver checks public-transport notices first, then the restriction flag, then the
  code. Weather (3) and Regulation (5) use the SDK's AccidentType mapping
  (3 Disaster, 5 Restricted); Naver's map shows both with its generic warning icon.
  """
  if event_code in PUBTRANS_CODES:
    return OTHER
  if restricted:
    return CONTROL
  return {
    CODE_ACCIDENT: ACCIDENT,
    CODE_CONSTRUCTION: CONSTRUCTION,
    CODE_WEATHER: DISASTER,
    CODE_CEREMONY: CEREMONY,
    CODE_REGULATION: CONTROL,
    CODE_DISASTER: DISASTER,
  }.get(event_code, OTHER)


def _int(value: Any, minimum: int, maximum: int) -> int | None:
  if type(value) is int and minimum <= value <= maximum:
    return value
  if type(value) is float and math.isfinite(value) and value == int(value) and minimum <= value <= maximum:
    return int(value)
  return None


def _count(value: Any) -> int:
  parsed = _int(value, 0, 32767)
  return parsed if parsed is not None else 0


def _millis(value: Any) -> int:
  """Epoch milliseconds, or 0 when absent. The collector omits unknown times."""
  parsed = _int(value, 1, 2**63 - 1)
  return parsed if parsed is not None else 0


def _text(value: Any, maximum: int = MAX_TEXT) -> str:
  return value.strip()[:maximum] if isinstance(value, str) else ""


def _event(value: Any) -> dict[str, Any] | None:
  if not isinstance(value, dict):
    return None
  event_id = _int(value.get("event_id"), -2**31, 2**31 - 1)
  code = _int(value.get("event_code"), -1, 32767)
  sub_code = _int(value.get("event_sub_code"), -1, 32767)
  restriction = _int(value.get("restriction"), 0, 1)
  grade = _int(value.get("grade"), -1, 127)
  distance: Any = value.get("distance_m")
  lat: Any = value.get("lat")
  lon: Any = value.get("lon")
  if (event_id is None or code is None or sub_code is None or restriction is None or grade is None
      or type(distance) not in (int, float) or not math.isfinite(distance) or not 0 <= distance <= MAX_DISTANCE_M
      or type(lat) not in (int, float) or type(lon) not in (int, float)
      or not (math.isfinite(lat) and math.isfinite(lon) and -90 <= lat <= 90 and -180 <= lon <= 180)
      or (lat == 0 and lon == 0)):
    return None
  section = _int(value.get("section_length_m"), 1, MAX_DISTANCE_M)
  restricted = restriction == 1
  return {
    "eventId": event_id,
    "category": category_for(code, restricted),
    "eventCode": code,
    "eventSubCode": sub_code,
    "restricted": restricted,
    "grade": grade,
    "distanceM": int(round(distance)),
    "latitude": float(lat),
    "longitude": float(lon),
    "sectionLengthM": section if section is not None else 0,
    "updateTimeMillis": _millis(value.get("update_time_ms")),
    "startTimeMillis": _millis(value.get("start_time_ms")),
    "endTimeMillis": _millis(value.get("end_time_ms")),
    "eventCodeName": _text(value.get("event_code_name"), 32),
    "eventSubCodeName": _text(value.get("event_sub_code_name"), 32),
    "roadName": _text(value.get("road_name"), 96),
    "title": _text(value.get("title")),
    "description": _text(value.get("description")),
  }


def build_traffic_events(status_meta: dict[str, Any], status: dict[str, Any],
                         vehicle_present: bool, vehicle: dict[str, Any]) -> dict[str, Any]:
  """cereal CarrotNaviState.TrafficEvents from the navigation_status record.

  status_meta is the record's already-validated ItemMeta; status its JSON value.
  The list is valid only when the collector verified it against the current path
  and the same record still reports active, on-route guidance from real GPS.
  """
  raw = status.get("traffic_events") if status_meta["present"] else None
  out: dict[str, Any] = {
    "meta": dict(status_meta),
    "received": isinstance(raw, dict),
    "valid": False,
    "transient": False,
    "reason": "",
    "path": "",
    "source": "",
    "collector": "",
    "events": [],
    "onPathTotal": 0,
    "aheadTotal": 0,
    "passedCount": 0,
    "unverifiedCount": 0,
    "expiredCount": 0,
    "offPathCount": 0,
  }
  if not status_meta["present"]:
    out["reason"] = "no_status"
    return out
  if not isinstance(raw, dict):
    out["reason"] = "not_received"  # an APK without the collector: nothing is shown
    return out

  path = raw.get("path")
  out.update(
    path=path if path in PATHS else "",
    source=_text(raw.get("source"), 48),
    collector=_text(raw.get("collector"), 48),
    onPathTotal=_count(raw.get("on_path_total")),
    aheadTotal=_count(raw.get("ahead_total")),
    passedCount=_count(raw.get("passed")),
    unverifiedCount=_count(raw.get("unverified")),
    expiredCount=_count(raw.get("expired")),
    offPathCount=_count(raw.get("off_path")),
  )
  reason = _text(raw.get("reason"), 32)
  items = raw.get("events")
  if raw.get("version") != SUPPORTED_VERSION or type(raw.get("version")) is not int:
    out["reason"] = "unsupported_version"
    return out
  if raw.get("valid") is not True:
    out["reason"] = reason or "invalid"
    out["transient"] = reason in TRANSIENT_REASONS
    return out
  if path not in PATHS or raw.get("source") not in SOURCES or not isinstance(items, list):
    out["reason"] = "malformed"
    return out
  if not (status.get("guidance_active") is True and status.get("off_route") is False):
    out["reason"] = "status_inactive"
    return out
  if not vehicle_present or vehicle.get("virtual_gps") is not False:
    out["reason"] = "no_real_gps"  # simulated driving: the car is not where the route says
    return out

  nearest: dict[int, dict[str, Any]] = {}
  for item in items[:4 * MAX_EVENTS]:
    event = _event(item)
    if event is None:
      continue
    previous = nearest.get(event["eventId"])
    if previous is None or event["distanceM"] < previous["distanceM"]:
      nearest[event["eventId"]] = event
  out["events"] = sorted(nearest.values(), key=lambda e: (e["distanceM"], e["eventId"]))[:MAX_EVENTS]
  out["valid"] = True
  out["reason"] = "ok"
  return out


def log_state(events: dict[str, Any]) -> tuple:
  """What changes the HUD: validity, path and the nearest event, not its distance."""
  nearest = events["events"][0] if events["events"] else None
  return (events["received"], events["valid"], events["reason"], events["path"],
          nearest["eventId"] if nearest else None, nearest["category"] if nearest else None,
          len(events["events"]))


class TrafficEventLog:
  """Turns successive TrafficEvents into state-change log fields, with a removal reason."""

  def __init__(self) -> None:
    self._state: tuple | None = None
    self._nearest: dict[str, Any] | None = None
    self._path = ""

  def update(self, events: dict[str, Any] | None, cause: str) -> dict[str, Any] | None:
    """events None: the record was dropped (cause: expired, control_disconnected, ...)."""
    state = log_state(events) if events is not None else None
    nearest = events["events"][0] if events is not None and events["events"] else None
    if state == self._state:
      self._nearest = nearest  # same event, newer distance: used if it is removed next
      return None
    fields: dict[str, Any] = {"cause": cause}
    if events is not None:
      fields.update(received=events["received"], valid=events["valid"], reason=events["reason"],
                    path=events["path"], count=len(events["events"]), collector=events["collector"],
                    on_path=events["onPathTotal"], passed=events["passedCount"],
                    unverified=events["unverifiedCount"], expired=events["expiredCount"],
                    off_path=events["offPathCount"])
    else:
      fields.update(received=False, valid=False, reason=cause, path="", count=0)
    if nearest is not None:
      fields.update(event_id=nearest["eventId"], category=CATEGORY_NAMES[nearest["category"]],
                    event_code=nearest["eventCode"], event_sub_code=nearest["eventSubCode"],
                    restricted=nearest["restricted"], distance_m=nearest["distanceM"],
                    update_time_ms=nearest["updateTimeMillis"])
    previous = self._nearest
    if previous is not None and (nearest is None or nearest["eventId"] != previous["eventId"]):
      fields.update(removed_id=previous["eventId"], removed_category=CATEGORY_NAMES[previous["category"]],
                    removed_distance_m=previous["distanceM"],
                    removal_reason=self._removal_reason(events, cause, previous, self._path))
    self._state = state
    self._nearest = nearest
    self._path = events["path"] if events is not None else ""
    return fields

  @staticmethod
  def _removal_reason(events: dict[str, Any] | None, cause: str, previous: dict[str, Any], previous_path: str) -> str:
    if events is None:
      return {"expired": "timeout", "control_disconnected": "disconnect", "negotiate": "reconnect"}.get(cause, cause)
    if not events["valid"]:
      return events["reason"] or "invalid"
    if events["path"] != previous_path:
      return "mode_change"  # destination guidance <-> SafeGuiding
    same = [event for event in events["events"] if event["eventId"] == previous["eventId"]]
    if same and same[0]["distanceM"] <= previous["distanceM"] + PASSED_NEAR_M:
      return "new_event"  # still ahead, but a nearer event now comes first
    # Gone, or the same id only further along the path (a route through it twice).
    return "passed" if previous["distanceM"] <= PASSED_NEAR_M else "cleared"
