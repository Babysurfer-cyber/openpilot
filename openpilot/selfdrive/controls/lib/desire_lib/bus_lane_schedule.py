"""Gyeongbu Expressway bus-only lane: where ego is on its bus-lane section and whether the lane is operating now.

Ported from the carrot-ssikssik branch (desire_lib/bus_lane.py: the GPS corridor and the KST schedule) and changed so
that nothing is guessed: every answer is ACTIVE (운영 중), INACTIVE (운영 종료) or UNKNOWN (미확인), and INACTIVE
needs a verified position on the main line of a section, a cross-checked clock and holiday data for the day.

Operating rules (경찰청 고시, 고속도로 버스전용차로 시행; weekday section since June 2024, 영동선 section abolished):
  weekdays              양재IC ~ 안성IC                      07:00-21:00
  Saturday, 공휴일       양재IC ~ 신탄진IC                    07:00-21:00   (Sunday is a 공휴일)
  설날·추석 연휴, 그 전날  양재IC ~ 신탄진IC                    07:00-next day 01:00
  oil supply crisis     a 석유자원안보위기 '심각' alert extends the weekday section to 천안JCT and the weekday hours to
                        06:00-22:00 from its 30th day until the day after it ends. Whether it is in force cannot be
                        read from the car: weekday 06-07 / 21-22 and the weekday 안성IC ~ 천안JCT stretch are UNKNOWN.
  한남대교 남단 ~ 양재IC  the Seoul stretch is not part of the expressway rule above: it is ACTIVE where the weekday rule
                        is, UNKNOWN otherwise (never INACTIVE).

Position (comma GNSS, or carrotMan.xPosLat/xPosLon/xPosAngle: carrot_serv's fused comma / CarrotNavi / phone
position): the fix must be fresh, accurate and moving (heading known); with both sources they must agree. The road
must be the expressway main line by the vehicle navigation (navLinkClass 1 with navDataValid): IC/JC ramps (2/3)
and local roads are not. The heading must follow the Gyeongbu line (either direction) so that crossing expressways
(영동 at 신갈JC, 수도권제1순환 at 판교JC, 평택제천 at 안성JC) are not taken for it. A section is entered or left only
after SECTION_CONFIRM_S of consistent fixes, and is forgotten after GPS_LOST_S without a fix.

Clock: the system clock must be plausible and agree with an independent clock: the GNSS time (preferred) or the
car's own clock (carState.datetime). A disagreeing check is UNKNOWN at once; a missing one after CLOCK_HOLD_S. The answer must also hold
BOUNDARY_MARGIN_S before and after now, so a small clock error never flips it at a start or end time.

Holidays: HOLIDAYS lists every public holiday (substitute holidays, election days and temporary holidays included)
for HOLIDAY_DATA_YEARS. A day outside them is evaluated for every possibility (holiday or not, 설/추석 or not) and
is UNKNOWN unless all agree. A temporary holiday announced after this table was written is not in it: the table must
be updated when one is designated.

This module only describes. What a lane number means for an automatic lane change is lane_number.py's business,
and an operating time alone never opens a lane: the blue-line hold (lane_position.BusLaneMonitor) stays as it is.
"""
from dataclasses import dataclass
from datetime import date, datetime, timedelta, timezone
from enum import IntEnum
import math

from openpilot.common.realtime import DT_MDL

KST = timezone(timedelta(hours=9))  # Korea keeps no daylight saving time

# ───────────────────────── geometry ─────────────────────────
# Gyeongbu Expressway main-line center (OSM geometry simplified to <= 100 m, from the carrot-ssikssik branch):
# 한남대교 남단 -> 안성IC -> 신탄진IC. Public reference geometry, not drive data.
GYEONGBU_POLYLINE: tuple[tuple[float, float], ...] = (
  (37.51500, 127.01550), (37.50897, 127.01599), (37.47422, 127.02972), (37.43876, 127.06130),
  (37.39914, 127.10024), (37.38158, 127.10308), (37.24649, 127.10382), (37.23176, 127.10702),
  (37.21351, 127.09593), (37.17651, 127.09573), (37.14595, 127.08342), (37.13308, 127.08863),
  (37.11509, 127.11195), (37.07946, 127.12827), (37.07071, 127.13389), (37.03287, 127.13963),
  (37.01810, 127.14355), (36.99725, 127.15296),  # 안성IC
  (36.98431, 127.15847), (36.94490, 127.18937), (36.88389, 127.18915), (36.86230, 127.18576),
  (36.84436, 127.17629), (36.83404, 127.17417), (36.82361, 127.16699), (36.80581, 127.16505),
  (36.79559, 127.16795), (36.77286, 127.17832), (36.76761, 127.18485), (36.76608, 127.20458),
  (36.76113, 127.21595), (36.75849, 127.21843), (36.74983, 127.21979), (36.74671, 127.22292),
  (36.74352, 127.23994), (36.73201, 127.26105), (36.73122, 127.26622), (36.73420, 127.28894),
  (36.72618, 127.30915), (36.72374, 127.32289), (36.71676, 127.34478), (36.71409, 127.34843),
  (36.70387, 127.34732), (36.68860, 127.35698), (36.68348, 127.36780), (36.67549, 127.37412),
  (36.65937, 127.37070), (36.62030, 127.38596), (36.60327, 127.41379), (36.59666, 127.42148),
  (36.58946, 127.42620), (36.57754, 127.42658), (36.55776, 127.43244), (36.53112, 127.43001),
  (36.52405, 127.43262), (36.51019, 127.42863), (36.47979, 127.43060), (36.47207, 127.42797),
  (36.46592, 127.41841), (36.46254, 127.41613), (36.44407, 127.41947), (36.44019, 127.41849),  # 신탄진IC
)
ANSEONG_IC_INDEX = 17
CHEONAN_JCT = (36.768639, 127.182389)
SEOUL_STRETCH_END_M = 7000.0      # 한남대교 남단 -> 양재IC is shorter than this: the Seoul stretch ends past 양재IC
CHEONAN_JCT_MARGIN_M = 3000.0     # the crisis stretch reaches this far past 천안JCT (the geometry is simplified)
BOX_MARGIN_DEG = 0.01

CORRIDOR_MAX_DIST_M = 200.0       # geometry <= 100 m + half the carriageway + GNSS accuracy
HEADING_MAX_DIFF_DEG = 45.0       # simplified chords deviate from the road heading on curves
GPS_MAX_ACCURACY_M = 25.0
GPS_MAX_AGE_S = 1.5               # applied by the caller (gps_fresh)
GPS_SOURCES_MAX_DIFF_M = 100.0
HEADING_MIN_SPEED_MS = 5.0
GPS_BEARING_MAX_ACCURACY_DEG = 20.0
SECTION_CONFIRM_S = 5.0
GPS_LOST_S = 3.0

# ───────────────────────── clock ─────────────────────────
MIN_VALID_UNIX_S = datetime(2025, 1, 1, tzinfo=KST).timestamp()
GPS_TIME_TOLERANCE_S = 60.0
CAR_TIME_TOLERANCE_S = 180.0
BOUNDARY_MARGIN_S = 180.0         # >= the clock tolerances
CLOCK_HOLD_S = 60.0               # a cross-check holds this long while the system clock runs on without a jump

START_H, END_H = 7.0, 21.0
CRISIS_START_H, CRISIS_END_H = 6.0, 22.0
HOLIDAY_NIGHT_END_H = 1.0         # 설·추석: until 01:00 the next day

# ───────────────────────── holidays ─────────────────────────
HOLIDAY_DATA_YEARS = (2025, 2027)
# Every public holiday of 「관공서의 공휴일에 관한 규정」 / 「공휴일에 관한 법률」 except Sundays, which always are one.
# 노동절 (5/1) and 제헌절 (7/17) are public holidays from 2026, with substitute holidays.
HOLIDAYS: frozenset[date] = frozenset({
  # 2025
  date(2025, 1, 1), date(2025, 1, 27), date(2025, 1, 28), date(2025, 1, 29), date(2025, 1, 30),  # 1/27 temporary
  date(2025, 3, 1), date(2025, 3, 3), date(2025, 5, 5), date(2025, 5, 6), date(2025, 6, 3),         # 6/3 election
  date(2025, 6, 6), date(2025, 8, 15), date(2025, 10, 3), date(2025, 10, 5), date(2025, 10, 6), date(2025, 10, 7),
  date(2025, 10, 8), date(2025, 10, 9), date(2025, 12, 25),
  # 2026
  date(2026, 1, 1), date(2026, 2, 16), date(2026, 2, 17), date(2026, 2, 18), date(2026, 3, 1), date(2026, 3, 2),
  date(2026, 5, 1), date(2026, 5, 5), date(2026, 5, 24), date(2026, 5, 25), date(2026, 6, 3),       # 6/3 election
  date(2026, 6, 6), date(2026, 7, 17), date(2026, 8, 15), date(2026, 8, 17), date(2026, 9, 24), date(2026, 9, 25),
  date(2026, 9, 26), date(2026, 10, 3), date(2026, 10, 5), date(2026, 10, 9), date(2026, 12, 25),
  # 2027
  date(2027, 1, 1), date(2027, 2, 6), date(2027, 2, 7), date(2027, 2, 8), date(2027, 2, 9), date(2027, 3, 1),
  date(2027, 5, 1), date(2027, 5, 3), date(2027, 5, 5), date(2027, 5, 13), date(2027, 6, 6), date(2027, 7, 17),
  date(2027, 7, 19), date(2027, 8, 15), date(2027, 8, 16), date(2027, 9, 14), date(2027, 9, 15), date(2027, 9, 16),
  date(2027, 10, 3), date(2027, 10, 4), date(2027, 10, 9), date(2027, 10, 11), date(2027, 12, 25), date(2027, 12, 27),
})
# 설날·추석 연휴 and the day before it (substitute holidays of the 연휴 included): 07:00 - next day 01:00.
MAJOR_HOLIDAY_DAYS: frozenset[date] = frozenset({
  date(2025, 1, 27), date(2025, 1, 28), date(2025, 1, 29), date(2025, 1, 30),
  date(2025, 10, 4), date(2025, 10, 5), date(2025, 10, 6), date(2025, 10, 7), date(2025, 10, 8),
  date(2026, 2, 15), date(2026, 2, 16), date(2026, 2, 17), date(2026, 2, 18),
  date(2026, 9, 23), date(2026, 9, 24), date(2026, 9, 25), date(2026, 9, 26),
  date(2027, 2, 5), date(2027, 2, 6), date(2027, 2, 7), date(2027, 2, 8), date(2027, 2, 9),
  date(2027, 9, 13), date(2027, 9, 14), date(2027, 9, 15), date(2027, 9, 16),
})


class BusOperation(IntEnum):
  UNKNOWN = 0    # 미확인
  ACTIVE = 1     # 운영 중: the lane is reserved for buses
  INACTIVE = 2   # 운영 종료: general traffic may use the lane


class Section(IntEnum):
  UNKNOWN = 0    # no verified position
  OUTSIDE = 1    # verified off the Gyeongbu bus-lane main line
  SEOUL = 2      # 한남대교 남단 ~ 양재IC
  WEEKDAY = 3    # 양재IC ~ 안성IC
  CRISIS = 4     # 안성IC ~ 천안JCT (+ margin): weekday only under the oil-crisis extension
  WEEKEND = 5    # 천안JCT ~ 신탄진IC


OPERATION_TEXT = {BusOperation.UNKNOWN: "?", BusOperation.ACTIVE: "ON", BusOperation.INACTIVE: "OFF"}


# ───────────────────────── geometry helpers ─────────────────────────
def _local_xy(lat: float, lon: float, ref_lat: float) -> tuple[float, float]:
  return lon * 111320.0 * math.cos(math.radians(ref_lat)), lat * 110540.0


def _segments():
  ref_lat = sum(p[0] for p in GYEONGBU_POLYLINE) / len(GYEONGBU_POLYLINE)
  points = [_local_xy(lat, lon, ref_lat) for lat, lon in GYEONGBU_POLYLINE]
  segments, chainage = [], 0.0
  for (ax, ay), (bx, by) in zip(points[:-1], points[1:], strict=True):
    length = math.hypot(bx - ax, by - ay)
    bearing = (math.degrees(math.atan2(bx - ax, by - ay)) + 360.0) % 360.0
    segments.append((ax, ay, bx, by, length, chainage, bearing))
    chainage += length
  return ref_lat, tuple(segments), chainage


_REF_LAT, _SEGMENTS, LINE_LENGTH_M = _segments()
_LAT_MIN = min(p[0] for p in GYEONGBU_POLYLINE) - BOX_MARGIN_DEG
_LAT_MAX = max(p[0] for p in GYEONGBU_POLYLINE) + BOX_MARGIN_DEG
_LON_MIN = min(p[1] for p in GYEONGBU_POLYLINE) - BOX_MARGIN_DEG
_LON_MAX = max(p[1] for p in GYEONGBU_POLYLINE) + BOX_MARGIN_DEG


@dataclass(frozen=True)
class LineMatch:
  distance_m: float     # from the line
  chainage_m: float     # along the line from 한남대교 남단
  bearing_deg: float    # of the matched segment, north -> south
  inside: bool          # the projection falls between the line's two ends


def project(lat: float, lon: float) -> LineMatch:
  px, py = _local_xy(lat, lon, _REF_LAT)
  best = None
  last = len(_SEGMENTS) - 1
  for index, (ax, ay, bx, by, length, chainage, bearing) in enumerate(_SEGMENTS):
    raw = ((px - ax) * (bx - ax) + (py - ay) * (by - ay)) / (length * length) if length > 0.0 else 0.0
    t = min(1.0, max(0.0, raw))
    distance = math.hypot(px - (ax + t * (bx - ax)), py - (ay + t * (by - ay)))
    if best is None or distance < best.distance_m:
      inside = not ((index == 0 and raw < 0.0) or (index == last and raw > 1.0))
      best = LineMatch(distance, chainage + t * length, bearing, inside)
  return best


_ANSEONG_M = _SEGMENTS[ANSEONG_IC_INDEX][5]
_CRISIS_END_M = project(*CHEONAN_JCT).chainage_m + CHEONAN_JCT_MARGIN_M


def section_at(chainage_m: float) -> Section:
  if chainage_m < SEOUL_STRETCH_END_M:
    return Section.SEOUL
  if chainage_m < _ANSEONG_M:
    return Section.WEEKDAY
  if chainage_m < _CRISIS_END_M:
    return Section.CRISIS
  return Section.WEEKEND


def heading_diff_deg(heading: float, bearing: float) -> float:
  """Angle between a heading and a line, either direction of travel along it (0..90)."""
  diff = abs((heading - bearing + 180.0) % 360.0 - 180.0)
  return min(diff, 180.0 - diff)


def locate(lat: float, lon: float, heading: float) -> tuple[Section, str]:
  """(the section ego drives along, or OUTSIDE with why). heading must be known."""
  if not (_LAT_MIN <= lat <= _LAT_MAX and _LON_MIN <= lon <= _LON_MAX):
    return Section.OUTSIDE, "outside area"
  match = project(lat, lon)
  if match.distance_m > CORRIDOR_MAX_DIST_M or not match.inside:
    return Section.OUTSIDE, "off Gyeongbu line"
  if heading_diff_deg(heading, match.bearing_deg) > HEADING_MAX_DIFF_DEG:
    return Section.OUTSIDE, "crossing road"
  return section_at(match.chainage_m), ""


def _distance_m(a: tuple[float, float], b: tuple[float, float]) -> float:
  ax, ay = _local_xy(a[0], a[1], a[0])
  bx, by = _local_xy(b[0], b[1], a[0])
  return math.hypot(bx - ax, by - ay)


# ───────────────────────── position ─────────────────────────
@dataclass(frozen=True)
class Fix:
  lat: float
  lon: float
  heading: float        # nan when not moving or not known
  source: str


def _plausible(lat: float, lon: float) -> bool:
  return math.isfinite(lat) and math.isfinite(lon) and -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0 and \
    (abs(lat) > 1.0 or abs(lon) > 1.0)


def _float(obj, name: str, default: float = math.nan) -> float:
  try:
    value = float(getattr(obj, name, default))
  except (TypeError, ValueError):
    return default
  return value if math.isfinite(value) else default


def comma_fix(gps, fresh: bool) -> Fix | None:
  """comma GNSS (gpsLocationExternal / gpsLocation): fresh, with a fix, not reported as inaccurate.

  qcomgpsd (gpsLocation) leaves horizontalAccuracy at 0 (not reported): its fix then relies on hasFix (the receiver's
  own vertical accuracy check) and the bearing accuracy it does report."""
  if gps is None or not fresh or not bool(getattr(gps, "hasFix", False)):
    return None
  lat, lon = _float(gps, "latitude"), _float(gps, "longitude")
  accuracy = _float(gps, "horizontalAccuracy", 0.0)
  if not _plausible(lat, lon) or accuracy < 0.0 or accuracy > GPS_MAX_ACCURACY_M:
    return None
  heading = math.nan
  bearing_accuracy = _float(gps, "bearingAccuracyDeg")
  if _float(gps, "speed", 0.0) >= HEADING_MIN_SPEED_MS and (
     not math.isfinite(bearing_accuracy) or bearing_accuracy <= 0.0 or bearing_accuracy <= GPS_BEARING_MAX_ACCURACY_DEG):
    heading = _float(gps, "bearingDeg")
  return Fix(lat, lon, heading, "comma")


def carrot_fix(carrot_man, fresh: bool) -> Fix | None:
  """carrotMan.xPosLat/xPosLon/xPosAngle: carrot_serv's position (comma, CarrotNavi or phone GNSS, dead-reckoned)."""
  if carrot_man is None or not fresh:
    return None
  lat, lon = _float(carrot_man, "xPosLat"), _float(carrot_man, "xPosLon")
  if not _plausible(lat, lon):
    return None
  moving = _float(carrot_man, "xPosSpeed", 0.0) >= HEADING_MIN_SPEED_MS * 3.6
  return Fix(lat, lon, _float(carrot_man, "xPosAngle") if moving else math.nan, "carrot")


def select_fix(comma: Fix | None, carrot: Fix | None) -> tuple[Fix | None, str]:
  if comma is not None and carrot is not None and _distance_m((comma.lat, comma.lon),
                                                              (carrot.lat, carrot.lon)) > GPS_SOURCES_MAX_DIFF_M:
    return None, "GPS sources disagree"
  fix = comma or carrot
  if fix is None:
    return None, "no GPS"
  if not math.isfinite(fix.heading):
    other = carrot if fix is comma else None
    if other is not None and math.isfinite(other.heading):
      fix = Fix(fix.lat, fix.lon, other.heading, fix.source)
    else:
      return None, "no GPS heading"
  return fix, ""


# ───────────────────────── clock ─────────────────────────
def verify_clock(system_unix_s: float, gps_unix_ms: float, car_unix_ms: float) -> tuple[bool, str]:
  """The system clock is plausible and agrees with the GNSS clock, or without one with the car's clock."""
  if not math.isfinite(system_unix_s) or system_unix_s < MIN_VALID_UNIX_S:
    return False, "system time invalid"
  if math.isfinite(gps_unix_ms) and gps_unix_ms > 0.0:
    if abs(gps_unix_ms / 1000.0 - system_unix_s) <= GPS_TIME_TOLERANCE_S:
      return True, ""
    return False, "system time differs from GPS"
  if math.isfinite(car_unix_ms) and car_unix_ms > 0.0:
    if abs(car_unix_ms / 1000.0 - system_unix_s) <= CAR_TIME_TOLERANCE_S:
      return True, ""
    return False, "system time differs from car clock"
  return False, "time not cross-checked"


# ───────────────────────── schedule ─────────────────────────
def holiday_known(day: date) -> bool:
  return HOLIDAY_DATA_YEARS[0] <= day.year <= HOLIDAY_DATA_YEARS[1]


def _holiday_options(day: date) -> tuple[bool, ...]:
  if day.weekday() >= 5:
    return (True,)        # Saturday, Sunday
  if holiday_known(day):
    return (day in HOLIDAYS,)
  return (False, True)


def _major_options(day: date) -> tuple[bool, ...]:
  if holiday_known(day):
    return (day in MAJOR_HOLIDAY_DAYS,)
  return (False, True)


CRISIS_UNKNOWN = "oil-crisis extension unknown"
SEOUL_UNKNOWN = "Seoul stretch off-hours"


def _rule(section: Section, hour: float, holiday: bool, major_today: bool,
          major_yesterday: bool) -> tuple[BusOperation, str]:
  if major_yesterday and hour < HOLIDAY_NIGHT_END_H:
    return BusOperation.ACTIVE, ""
  if major_today and hour >= START_H:
    return BusOperation.ACTIVE, ""
  if START_H <= hour < END_H and (holiday or section in (Section.SEOUL, Section.WEEKDAY)):
    return BusOperation.ACTIVE, ""
  if section == Section.SEOUL:
    return BusOperation.UNKNOWN, SEOUL_UNKNOWN
  if not holiday and section in (Section.WEEKDAY, Section.CRISIS) and CRISIS_START_H <= hour < CRISIS_END_H:
    return BusOperation.UNKNOWN, CRISIS_UNKNOWN
  return BusOperation.INACTIVE, ""


def _operations_at(section: Section, kst: datetime) -> set[tuple[BusOperation, str]]:
  day = kst.date()
  yesterday = day - timedelta(days=1)
  hour = kst.hour + kst.minute / 60.0 + kst.second / 3600.0
  return {_rule(section, hour, holiday, major, major_yesterday)
          for holiday in _holiday_options(day)
          for major in _major_options(day)
          for major_yesterday in _major_options(yesterday)}


def scheduled_operation(section: Section, unix_s: float) -> tuple[BusOperation, str]:
  """The operation in a bus-lane section at a verified time, or UNKNOWN with why.

  The answer must be the same BOUNDARY_MARGIN_S before and after unix_s, and for every holiday possibility of a day
  without holiday data."""
  if section not in (Section.SEOUL, Section.WEEKDAY, Section.CRISIS, Section.WEEKEND):
    return BusOperation.UNKNOWN, "not in a bus-lane section"
  results = set()
  for offset in (-BOUNDARY_MARGIN_S, 0.0, BOUNDARY_MARGIN_S):
    results |= _operations_at(section, datetime.fromtimestamp(unix_s + offset, KST))
  if len(results) == 1:
    return results.pop()
  if len({op for op, _ in _operations_at(section, datetime.fromtimestamp(unix_s, KST))}) > 1:
    return BusOperation.UNKNOWN, "holiday data missing"
  return BusOperation.UNKNOWN, "near operating boundary"


class GyeongbuSection:
  """The section ego drives along, with entry/exit confirmation and a hold over short GNSS gaps."""
  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.section = Section.UNKNOWN
    self.reason = "no GPS"
    self.source = ""
    self._candidate = Section.UNKNOWN
    self._candidate_timer = 0.0
    self._lost_timer = 0.0

  def update(self, fix: Fix | None, fix_reason: str, link_class: int, nav_valid: bool) -> Section:
    if fix is None or not nav_valid:
      self._lost_timer += DT_MDL
      self._candidate, self._candidate_timer = Section.UNKNOWN, 0.0
      if self._lost_timer > GPS_LOST_S:
        self.section, self.source = Section.UNKNOWN, ""
        self.reason = fix_reason if fix is None else "no road class"
      return self.section
    self._lost_timer = 0.0
    if link_class != 1:
      candidate, why = Section.OUTSIDE, "not expressway main line"
    else:
      candidate, why = locate(fix.lat, fix.lon, fix.heading)
    if candidate == self.section:
      self._candidate, self._candidate_timer = candidate, 0.0
      self.reason, self.source = why, fix.source
      return self.section
    if candidate != self._candidate:
      self._candidate, self._candidate_timer = candidate, 0.0
    self._candidate_timer += DT_MDL
    if self._candidate_timer >= SECTION_CONFIRM_S:
      self.section, self.reason, self.source = candidate, why, fix.source
    return self.section


class BusLaneSchedule:
  """Section + clock + schedule -> BusOperation, updated every model frame."""
  def __init__(self) -> None:
    self.section = GyeongbuSection()
    self.reset()

  def reset(self) -> None:
    self.section.reset()
    self.operation = BusOperation.UNKNOWN
    self.reason = "no GPS"
    self.clock_ok = False
    self._clock_checked_at = math.nan   # system time of the last successful cross-check

  def update(self, *, carstate, carrot_man, carrot_man_fresh: bool, gps, gps_fresh: bool, now_unix_s: float):
    fix, fix_reason = select_fix(comma_fix(gps, gps_fresh), carrot_fix(carrot_man, carrot_man_fresh))
    link_class = int(getattr(carstate, "navLinkClass", 0))
    section = self.section.update(fix, fix_reason, link_class, bool(getattr(carstate, "navDataValid", False)))
    gps_time = _float(gps, "unixTimestampMillis") if gps is not None and gps_fresh else math.nan
    self.clock_ok, clock_reason = verify_clock(now_unix_s, gps_time, _float(carstate, "datetime"))
    if self.clock_ok:
      self._clock_checked_at = now_unix_s
    elif clock_reason == "time not cross-checked" and 0.0 <= now_unix_s - self._clock_checked_at <= CLOCK_HOLD_S:
      self.clock_ok = True   # a short GNSS gap: the clock was verified moments ago and has not jumped back
    else:
      self._clock_checked_at = math.nan
    if section in (Section.UNKNOWN, Section.OUTSIDE):
      self.operation = BusOperation.UNKNOWN
      self.reason = "outside Gyeongbu section" if section == Section.OUTSIDE else f"section unknown: {self.section.reason}"
    elif not self.clock_ok:
      self.operation, self.reason = BusOperation.UNKNOWN, clock_reason
    else:
      self.operation, self.reason = scheduled_operation(section, now_unix_s)
    return self.operation

  @property
  def summary(self) -> str:
    text = f"GB:{self.section.section.name} op:{OPERATION_TEXT[self.operation]}"
    return f"{text} ({self.reason})" if self.reason else text
