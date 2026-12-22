"""Road sections where the shoulder must not be used, from the stock navigation's 0x4A3 (carState.nav*).

Three independent signals (Frwinfo, TollExist, TunnelExist) are tracked separately: one of them ending never clears
another. A signal that disappears inside a zone (invalid data) is a loss, not a passage. A zone counts as passed only
once the field has read a valid 0 for ZONE_END_CONFIRM_S; the entry stays closed for CLEARANCE_M after that point.
A gap long enough to hide a whole zone (LOSS_CLEARANCE_M, and the unknown road before the first data) is followed by
the clearance of an unknown zone. Passing a zone only re-opens the shoulder evaluation. It never means the shoulder there is safe.
"""
from dataclasses import dataclass
import math

from openpilot.selfdrive.carrot.esa.const import CLEARANCE_M, HIGHWAY_CONFIRM_S, LOSS_CLEARANCE_M, ZONE_END_CONFIRM_S, ZONE_ORDER, Zone

FRWINFO_ZONE = {1: Zone.fork, 2: Zone.fork, 3: Zone.fork, 4: Zone.rest}
FRWINFO_NO_DATA = 7
TWO_BIT_NO_DATA = 3
HIGHWAY_LINK_CLASS = 1


def frwinfo_zone(value: int) -> Zone | None:
  """None: the field carries no data."""
  if value == FRWINFO_NO_DATA:
    return None
  return Zone.none if value == 0 else FRWINFO_ZONE.get(value, Zone.unknown)


def flag_zone(value: int, zone: Zone) -> Zone | None:
  if value == TWO_BIT_NO_DATA:
    return None
  return {0: Zone.none, 1: zone}.get(value, Zone.unknown)


class SignalZone:
  """One signal: active zone, confirmed passage, loss."""
  def __init__(self):
    self.zone = Zone.none
    self.start_odo = self.start_time = 0.0
    self.last_odo = 0.0          # last position the zone was seen at
    self.zero_since = None
    self.lost = False            # the signal went away while the zone was active
    self.passed: list[tuple[Zone, float]] = []  # (zone, odometer of the confirmed end), nearest last
    self.gap_from: float | None = -math.inf  # odometer where the data ended; nothing is known before the first data
    self.changed_time = 0.0
    self.last_value: Zone | None = None

  def update(self, value: Zone | None, now: float, odo: float) -> None:
    if value != self.last_value:
      self.changed_time, self.last_value = now, value
    self.passed = [(zone, end) for zone, end in self.passed if odo - end < CLEARANCE_M[zone]]
    if value is None:
      self.zero_since = None
      self.lost = self.zone != Zone.none
      if self.gap_from is None:
        self.gap_from = odo
      return
    if self.gap_from is not None:
      if value == Zone.none == self.zone and odo - self.gap_from >= LOSS_CLEARANCE_M:
        self.passed.append((Zone.unknown, odo))
      self.gap_from = None
    if value != Zone.none:
      if self.zone not in (Zone.none, value):
        self.passed.append((self.zone, odo))   # a consecutive zone of another kind on the same signal
      if self.zone != value:
        self.start_odo, self.start_time = odo, now
      self.zone, self.zero_since, self.lost, self.last_odo = value, None, False, odo
      return
    if self.zone == Zone.none:
      return
    if self.zero_since is None:
      self.zero_since = now
    if now - self.zero_since >= ZONE_END_CONFIRM_S:
      # After a loss the end position is unknown: the clearance starts where the signal came back.
      self.passed.append((self.zone, odo if self.lost else self.last_odo))
      self.zone, self.zero_since, self.lost = Zone.none, None, False


@dataclass(frozen=True)
class ZoneStatus:
  active: Zone              # the zone shown to the driver
  clearance: Zone           # zone whose clearance distance still runs
  clearance_left: float     # m
  lost: bool                # some signal was lost inside its zone
  nav_valid: bool
  highway: bool             # LinkClass 1 confirmed

  @property
  def reason(self) -> str:
    if self.active != Zone.none:
      return {Zone.fork: 'zoneFork', Zone.rest: 'zoneRest', Zone.toll: 'zoneToll', Zone.tunnel: 'zoneTunnel'}.get(self.active, 'zoneUnknown')
    if not self.nav_valid:
      return 'navLost'
    if not self.highway:
      return 'notHighway'
    return 'zoneClearance' if self.clearance != Zone.none else ''


class RoadZones:
  def __init__(self):
    self.signals = {'frwinfo': SignalZone(), 'toll': SignalZone(), 'tunnel': SignalZone()}
    self.highway_since = None

  def update(self, now: float, odo: float, valid: bool, link_class: int, frwinfo: int, toll: int, tunnel: int) -> ZoneStatus:
    values = {'frwinfo': frwinfo_zone(frwinfo), 'toll': flag_zone(toll, Zone.toll), 'tunnel': flag_zone(tunnel, Zone.tunnel)}
    for name, signal in self.signals.items():
      signal.update(values[name] if valid else None, now, odo)
    fields_ok = valid and all(v is not None for v in values.values())
    if not fields_ok or link_class != HIGHWAY_LINK_CLASS:
      self.highway_since = None
    elif self.highway_since is None:
      self.highway_since = now
    active = {signal.zone for signal in self.signals.values()} - {Zone.none}
    left = {}
    for signal in self.signals.values():
      for zone, end in signal.passed:
        left[zone] = max(left.get(zone, 0.0), CLEARANCE_M[zone] - (odo - end))
    longest = max(left, key=left.get, default=Zone.none)
    return ZoneStatus(active=next((z for z in ZONE_ORDER if z in active), Zone.none), clearance=longest,
                      clearance_left=left.get(longest, 0.0), lost=any(s.lost for s in self.signals.values()), nav_valid=fields_ok,
                      highway=self.highway_since is not None and now - self.highway_since >= HIGHWAY_CONFIRM_S)
