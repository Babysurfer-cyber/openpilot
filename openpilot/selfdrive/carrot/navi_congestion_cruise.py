"""Which navigation's congestion drives the mode-5 set-speed policy (owner request 2026-12-23).

CarrotNavi's congestion always comes first. Only after it has given no known level (free, slow or jam) on the road
ahead for STOCK_DELAY_S -- not connected, neither SafeGuiding nor a destination, or a route without traffic -- the
stock navigation's congestion (carState.vehicleNaviTraffic*, 0x4BA) takes over, through the same policy with the same
distances and caps. CarrotNavi takes the policy back with its first usable update. The driving screen shows the
source by the same rule (ui/onroad/turn_info_hud.py).

Each source keeps its own policy state, so CarrotNavi behaves as it does without the stock data. At a change of source
the areas already acted on move along by their distance from the vehicle, so the change itself never lowers the speed
again for the same area. The stock navigation raises the speed after a CarrotNavi reduction only where it has reported
the same area at least as congested itself; otherwise the area ends, without a raise, once the vehicle has passed it.
"""
from __future__ import annotations

from dataclasses import replace
from typing import Any

from openpilot.selfdrive.carrot.route_congestion_cruise import (
  DebugLog, ProcessedTrafficZone, RouteCongestionCruiseCap, RouteTrafficSnapshot, TrafficSection, _same_traffic_area,
)

STOCK_DELAY_S = 3.0          # SafeGuiding often pauses for a second or two
STOCK_SESSION = "stock"
STOCK_TOTAL_M = 1_000_000_000
# One stock frame stays in use for about 30 s, so the policy's "confirmed by the next route update" is given at the
# usual pace of CarrotNavi updates. A changed frame is a route update of its own.
STOCK_CONFIRM_S = 1.0
STOCK_SAME_BOUNDARY_M = 10.  # a boundary moving less than this is the same frame carried on by the odometer
# A stock frame describes two, often short, sections and nothing behind them until the next frame. A return on the last
# metres it describes was followed by the next reduction within seconds (log replay), so a return needs the road known,
# and without restriction, this far ahead. Reductions are unaffected.
STOCK_RETURN_GAP_M = 300.
STOCK_SAME_SECTION_GAP_M = 300.  # the car's section goes on over a horizon rebuild of this length (median 200 m)


def known_level_ahead(snapshot: RouteTrafficSnapshot | None) -> bool:
  return snapshot is not None and any(s.code != 0 and s.end_m > snapshot.progress_m for s in snapshot.sections)


class StockCongestion:
  """carState's levels, given as distances from the car, as route traffic sections on the vehicle's odometer."""
  def __init__(self) -> None:
    self.sequence = 0
    self.sequence_s = 0.0
    self.sections: list[tuple[float, float, int]] = []
    self.here: tuple[float, float, int] | None = None  # (start, last odometer, level) of the car's own section

  def update(self, car_state: Any, odometer_m: float, now_s: float) -> RouteTrafficSnapshot | None:
    sections = self._read(car_state, odometer_m)
    if not any(level for _, _, level in sections):
      self.sections = []
      return None
    start, end, level = sections[0]
    if level:
      here = self.here
      if here is not None and here[2] == level and 0. <= odometer_m - here[1] <= STOCK_SAME_SECTION_GAP_M:
        start = min(here[0], start)
      else:
        # The announced next section has become the car's own: its start is known.
        start = min([a for a, b, code in self.sections if code == level and a <= start < b + STOCK_SAME_BOUNDARY_M], default=start)
      sections[0] = (start, end, level)
      self.here = (start, odometer_m, level)
    changed = (len(sections) != len(self.sections) or
               any(a[2] != b[2] or abs(a[1] - b[1]) > STOCK_SAME_BOUNDARY_M
                   for a, b in zip(sections, self.sections, strict=False)))
    if changed or not 0. <= now_s - self.sequence_s < STOCK_CONFIRM_S:
      self.sequence += 1
      self.sequence_s = now_s
    self.sections = sections

    route = []
    for a, b, code in sections:
      first, last = round(a), round(b)
      if last > first:
        route.append(TrafficSection(first, last - first, code))
    if len(route) == 2 and route[0].code == route[1].code:
      route = [TrafficSection(route[0].start_m, route[1].end_m - route[0].start_m, route[0].code)]
    return RouteTrafficSnapshot(STOCK_SESSION, STOCK_TOTAL_M, round(odometer_m), self.sequence, tuple(route)) if route else None

  @staticmethod
  def _read(car_state: Any, odometer_m: float) -> list[tuple[float, float, int]]:
    if not getattr(car_state, "vehicleNaviTrafficValid", False):
      return []
    level, level_end = int(car_state.vehicleNaviTrafficLevel), float(car_state.vehicleNaviTrafficLevelEnd)
    next_level, next_end = int(car_state.vehicleNaviTrafficNextLevel), float(car_state.vehicleNaviTrafficNextEnd)
    if not (0 <= level <= 3 and 0 <= next_level <= 3 and 0. <= level_end <= 10_000. and 0. <= next_end <= 10_000.):
      return []  # NaN fails the comparisons too
    sections = [(odometer_m, odometer_m + level_end, level)] if level_end > 0. else []
    if next_end > level_end:
      sections.append((odometer_m + level_end, odometer_m + next_end, next_level))
    return sections


def _moved(zone: ProcessedTrafficZone, shift_m: float, anchored: bool) -> ProcessedTrafficZone:
  return replace(zone, start_m=zone.start_m + shift_m, end_m=zone.end_m + shift_m, anchored=anchored)


class NaviCongestionCruiseCap:
  """RouteCongestionCruiseCap for two sources; the caller sees one policy."""
  def __init__(self, debug_log: DebugLog | None = None) -> None:
    self.carrot = RouteCongestionCruiseCap(debug_log)
    self.stock = RouteCongestionCruiseCap(debug_log, source=self._stock_source, return_gap_m=STOCK_RETURN_GAP_M)
    self.active = self.carrot
    self.stock_congestion = StockCongestion()
    self.stock_snapshot: RouteTrafficSnapshot | None = None
    self.stock_acted = False  # since the stock navigation took over
    self.carrot_traffic_s: float | None = None
    # CarrotNavi's areas on the odometer when its guidance ended, which its own policy forgets, and the restricting one.
    self.ended_zones: list[ProcessedTrafficZone] = []
    self.ended_restricted: ProcessedTrafficZone | None = None

  def _stock_source(self, _sm: Any, _now_s: float) -> tuple[RouteTrafficSnapshot | None, str]:
    return self.stock_snapshot, "" if self.stock_snapshot is not None else "no_stock_traffic"

  @property
  def debug_log(self) -> DebugLog | None:
    return self.active.debug_log

  @debug_log.setter
  def debug_log(self, debug_log: DebugLog | None) -> None:
    self.carrot.debug_log = self.stock.debug_log = debug_log

  @property
  def automatic_cap_kph(self) -> float | None:
    return self.active.automatic_cap_kph

  @property
  def safe_coordinate_uncertain(self) -> bool:
    return self.active.safe_coordinate_uncertain

  def release_restriction(self, reason: str) -> None:
    self.carrot.release_restriction(reason)
    self.stock.release_restriction(reason)
    self.ended_restricted = None

  def limit_automatic_increase(self, requested_kph: float, previous_kph: float, **kwargs: Any) -> float:
    return self.active.limit_automatic_increase(requested_kph, previous_kph, **kwargs)

  def update(self, target_kph: float, ego_kph: float, sm: Any, *, car_state: Any = None, now_s: float,
             **kwargs: Any) -> tuple[float, str]:
    """As RouteCongestionCruiseCap.update; car_state carries the stock navigation's congestion."""
    zones, restricted, position = self.carrot.processed_zones, self.carrot.restricted_zone, self.carrot.position_m
    odometer = self.carrot.odometer_m
    # Always updated: it keeps the odometer, and without congestion of its own it takes no action.
    result = self.carrot.update(target_kph, ego_kph, sm, now_s=now_s, **kwargs)
    snapshot = self.carrot.last_snapshot
    if self.carrot.route_key is not None:
      self.ended_zones, self.ended_restricted = [], None
    elif zones and position is not None:
      # An area that lowered nothing is no history: the stock navigation judges it anew.
      zones = [zone for zone in zones if not zone.lead_wait]
      restricted = restricted if restricted in zones else None
      self.ended_zones, self.ended_restricted = self._on_odometer(zones, restricted, odometer - position)

    carrot_known = known_level_ahead(snapshot)
    if carrot_known:
      self.carrot_traffic_s = now_s
    self.stock_snapshot = self.stock_congestion.update(car_state, self.carrot.odometer_m, now_s)

    if self.active is self.stock:
      # Only an update the CarrotNavi policy has taken in gives it a position for the areas of the stock policy.
      current = self.carrot.current_snapshot
      if (carrot_known and current is not None and
          (current.session_id, current.sequence) == (snapshot.session_id, snapshot.sequence)):
        self._to_carrot()
    elif (not carrot_known and self.stock_snapshot is not None and
          (self.carrot_traffic_s is None or now_s - self.carrot_traffic_s >= STOCK_DELAY_S)):
      self._to_stock()

    if self.active is self.stock:
      self._confirm_carried()
      result = self.stock.update(target_kph, ego_kph, sm, now_s=now_s, **kwargs)
      self.stock_acted |= bool(result[1])
    return result

  @staticmethod
  def _on_odometer(zones: list[ProcessedTrafficZone], restricted: ProcessedTrafficZone | None,
                   shift_m: float) -> tuple[list[ProcessedTrafficZone], ProcessedTrafficZone | None]:
    if restricted is not None and restricted not in zones:
      zones = [*zones, restricted]
    copies = [_moved(zone, shift_m, False) for zone in zones]
    return copies, next((copy for zone, copy in zip(zones, copies, strict=True) if zone is restricted), None)

  def _to_stock(self) -> None:
    self.stock.reset()
    self.stock.route_key = (STOCK_SESSION, False)
    self.stock_acted = False
    self.active = self.stock
    position = self.carrot.position_m
    if position is not None:
      self.stock.processed_zones, self.stock.restricted_zone = self._on_odometer(
        self.carrot.processed_zones, self.carrot.restricted_zone, self.carrot.odometer_m - position)
    else:
      # The end of guidance has released CarrotNavi's restriction: only the same report of the stock navigation renews it.
      self.stock.processed_zones, restricted = self.ended_zones, self.ended_restricted
      self.ended_zones, self.ended_restricted = [], None
      self._confirm_carried()
      if restricted is not None and restricted.anchored:
        self.stock.restricted_zone = restricted
    self.stock._emit("source", "stock", self.stock_snapshot)

  def _confirm_carried(self) -> None:
    """An area of CarrotNavi that the stock navigation reports at least as congested becomes its own."""
    if self.stock_snapshot is None:
      return
    for zone in self.stock.processed_zones:
      if zone.anchored:
        continue
      same = [s for s in self.stock_snapshot.sections if s.code >= zone.strongest_code
              and _same_traffic_area(zone.start_m, zone.end_m, s.start_m, s.end_m)]
      if same:
        zone.start_m, zone.end_m = min(s.start_m for s in same), max(s.end_m for s in same)
        zone.anchored = True

  def _to_carrot(self) -> None:
    self.active = self.carrot
    # Without an action in between, CarrotNavi goes on exactly as after any gap in its own data.
    if self.stock_acted:
      shift = self.carrot.position_m - self.carrot.odometer_m
      restricted = None
      for zone in self.stock.processed_zones:
        if not zone.anchored:
          continue  # It came from CarrotNavi.
        moved = _moved(zone, shift, True)
        known = self.carrot._match_zone(TrafficSection(round(moved.start_m), round(moved.end_m - moved.start_m), 2))
        if known is None:
          self.carrot.processed_zones.append(moved)
        else:
          known.strongest_code, known.clear_done = max(known.strongest_code, moved.strongest_code), moved.clear_done
          known.lead_wait = moved.lead_wait
          moved = known
        if zone is self.stock.restricted_zone:
          restricted = moved
      self.carrot.restricted_zone = restricted
    self.carrot._emit("source", "carrot", self.carrot.current_snapshot)
