"""Gyeongbu bus-only lane: section by GPS, operating schedule, and the general lane numbers that follow from them.

Times are KST. 2026-12-10 is a Thursday, 2026-12-12 a Saturday. Positions are taken on the public reference line in
bus_lane_schedule (no drive data).
"""
from datetime import datetime, timedelta
import math

import pytest

from openpilot.cereal import car, log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib import auto_overtake as ovt_module
from openpilot.selfdrive.controls.lib.desire_lib import bus_lane_schedule as bls
from openpilot.selfdrive.controls.lib.desire_lib import lane_number as ln
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import OvertakeSession
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import OvertakeState as S
from openpilot.selfdrive.controls.lib.desire_lib.bus_lane_schedule import BusOperation as Op
from openpilot.selfdrive.controls.lib.desire_lib.bus_lane_schedule import Section
from openpilot.selfdrive.controls.lib.desire_lib.lane_number import BusLane, LaneLayout
from openpilot.selfdrive.controls.lib.desire_lib.lane_position import BUS_LANE_HOLD_S
from openpilot.selfdrive.controls.tests.test_auto_overtake import (BLUE_DASHED, LCS, WHITE_DASHED, WHITE_SOLID,
                                                                   YELLOW_SOLID, Rig, frames)
from openpilot.selfdrive.controls.tests.test_overtake_general_lane import (LINES, P1, P2, P3, P4, Feed, behind_bus_lane,
                                                                           never_arms, place)


def kst(year: int, month: int, day: int, hour: int, minute: int) -> float:
  return datetime(year, month, day, hour, minute, tzinfo=bls.KST).timestamp()


def op(section, *args):
  return bls.scheduled_operation(section, kst(*args))


# ───────────────────────── operating schedule ─────────────────────────

@pytest.mark.parametrize("time,expected", [
  ((2026, 12, 10, 5, 50), Op.INACTIVE),
  ((2026, 12, 10, 6, 30), Op.UNKNOWN),    # oil-crisis extension 06-07 cannot be read from the car
  ((2026, 12, 10, 6, 58), Op.UNKNOWN),
  ((2026, 12, 10, 7, 2), Op.UNKNOWN),     # within the clock margin of the start
  ((2026, 12, 10, 7, 4), Op.ACTIVE),
  ((2026, 12, 10, 20, 56), Op.ACTIVE),
  ((2026, 12, 10, 20, 58), Op.UNKNOWN),
  ((2026, 12, 10, 21, 30), Op.UNKNOWN),   # oil-crisis extension 21-22
  ((2026, 12, 10, 22, 4), Op.INACTIVE),
  ((2026, 12, 10, 23, 0), Op.INACTIVE),
])
def test_weekday_section_on_a_weekday(time, expected):
  assert op(Section.WEEKDAY, *time)[0] == expected


@pytest.mark.parametrize("section", [Section.WEEKDAY, Section.CRISIS, Section.WEEKEND])
@pytest.mark.parametrize("time,expected", [
  ((2026, 12, 12, 6, 50), Op.INACTIVE),
  ((2026, 12, 12, 6, 59), Op.UNKNOWN),
  ((2026, 12, 12, 7, 4), Op.ACTIVE),
  ((2026, 12, 12, 20, 56), Op.ACTIVE),
  ((2026, 12, 12, 21, 1), Op.UNKNOWN),
  ((2026, 12, 12, 21, 4), Op.INACTIVE),
  ((2026, 12, 13, 12, 0), Op.ACTIVE),     # Sunday
])
def test_weekend_section_on_saturday_and_sunday(section, time, expected):
  assert op(section, *time)[0] == expected


@pytest.mark.parametrize("time,expected", [
  ((2026, 12, 10, 5, 50), Op.INACTIVE),
  ((2026, 12, 10, 6, 10), Op.UNKNOWN),
  ((2026, 12, 10, 12, 0), Op.UNKNOWN),    # weekday 안성IC ~ 천안JCT: only under the crisis extension
  ((2026, 12, 10, 22, 10), Op.INACTIVE),
])
def test_crisis_stretch_on_a_weekday(time, expected):
  assert op(Section.CRISIS, *time)[0] == expected


def test_weekend_stretch_is_closed_on_a_weekday():
  assert all(op(Section.WEEKEND, 2026, 12, 10, hour, 30)[0] == Op.INACTIVE for hour in range(24))


@pytest.mark.parametrize("day", [
  (2026, 12, 25),   # 성탄절, Friday
  (2026, 6, 3),     # election day
  (2026, 5, 1),     # 노동절, a public holiday from 2026
  (2026, 7, 17),    # 제헌절, a public holiday again from 2026
  (2027, 5, 3),     # substitute for 노동절 on a Saturday
  (2027, 7, 19),    # substitute for 제헌절
  (2027, 10, 11),   # substitute for 한글날
  (2027, 12, 27),   # substitute for 성탄절
])
def test_public_and_substitute_holidays_use_the_weekend_rule(day):
  assert op(Section.WEEKEND, *day, 12, 0)[0] == Op.ACTIVE
  assert op(Section.WEEKEND, *day, 22, 0)[0] == Op.INACTIVE
  assert op(Section.CRISIS, *day, 12, 0)[0] == Op.ACTIVE


@pytest.mark.parametrize("time,expected", [
  ((2027, 2, 5, 6, 50), Op.INACTIVE),     # 설 eve (Friday), weekend stretch
  ((2027, 2, 5, 23, 30), Op.ACTIVE),      # 07:00 - next day 01:00
  ((2027, 2, 9, 23, 59), Op.ACTIVE),      # last day (substitute holiday)
  ((2027, 2, 10, 0, 30), Op.ACTIVE),      # after midnight
  ((2027, 2, 10, 0, 59), Op.UNKNOWN),     # within the clock margin of 01:00
  ((2027, 2, 10, 1, 4), Op.INACTIVE),
  ((2027, 9, 16, 22, 0), Op.ACTIVE),      # 추석
  ((2027, 9, 17, 0, 50), Op.ACTIVE),
  ((2027, 9, 17, 12, 0), Op.INACTIVE),    # Friday after 추석
])
def test_seollal_and_chuseok_until_one_am(time, expected):
  assert op(Section.WEEKEND, *time)[0] == expected


def test_a_day_without_holiday_data_is_never_closed():
  # 2028-03-06 is a Monday: a holiday or not is unknown, so the evening cannot be closed (or open).
  assert op(Section.WEEKEND, 2028, 3, 6, 12, 0) == (Op.UNKNOWN, "holiday data missing")
  assert op(Section.WEEKDAY, 2028, 3, 6, 23, 0) == (Op.UNKNOWN, "holiday data missing")
  # Where every possibility agrees the answer stays known: weekday stretch in daytime, and a Saturday daytime.
  assert op(Section.WEEKDAY, 2028, 3, 6, 12, 0)[0] == Op.ACTIVE
  assert op(Section.WEEKEND, 2028, 3, 4, 12, 0)[0] == Op.ACTIVE
  # A Saturday evening could be 설/추석 (07:00 - 01:00): unknown.
  assert op(Section.WEEKEND, 2028, 3, 4, 23, 0)[0] == Op.UNKNOWN


def test_seoul_stretch_is_never_closed():
  assert op(Section.SEOUL, 2026, 12, 10, 12, 0)[0] == Op.ACTIVE
  assert op(Section.SEOUL, 2026, 12, 12, 12, 0)[0] == Op.ACTIVE
  assert op(Section.SEOUL, 2026, 12, 10, 23, 0) == (Op.UNKNOWN, bls.SEOUL_UNKNOWN)
  assert op(Section.SEOUL, 2026, 12, 12, 23, 0)[0] == Op.UNKNOWN


@pytest.mark.parametrize("section", [Section.UNKNOWN, Section.OUTSIDE])
def test_no_schedule_outside_the_section(section):
  assert op(section, 2026, 12, 10, 23, 0)[0] == Op.UNKNOWN


def test_holiday_tables_cover_whole_years():
  years = {day.year for day in bls.HOLIDAYS}
  assert years == set(range(bls.HOLIDAY_DATA_YEARS[0], bls.HOLIDAY_DATA_YEARS[1] + 1))
  assert {day.year for day in bls.MAJOR_HOLIDAY_DAYS} <= years
  # Every 설/추석 day is a public holiday (or a Sunday), except the eve that opens the period.
  for day in bls.MAJOR_HOLIDAY_DAYS:
    eve = day + timedelta(days=1) in bls.MAJOR_HOLIDAY_DAYS and day - timedelta(days=1) not in bls.MAJOR_HOLIDAY_DAYS
    assert eve or day in bls.HOLIDAYS or day.weekday() == 6, day


# ───────────────────────── clock ─────────────────────────

NOW = kst(2026, 12, 10, 23, 0)


@pytest.mark.parametrize("system,gps_ms,car_ms,ok,reason", [
  (NOW, NOW * 1000 + 30_000, math.nan, True, ""),
  (NOW, NOW * 1000 + 300_000, math.nan, False, "system time differs from GPS"),
  (NOW, NOW * 1000 + 300_000, NOW * 1000, False, "system time differs from GPS"),   # GNSS outranks the car clock
  (NOW, math.nan, NOW * 1000 + 120_000, True, ""),
  (NOW, math.nan, NOW * 1000 + 600_000, False, "system time differs from car clock"),
  (NOW, math.nan, math.nan, False, "time not cross-checked"),
  (NOW, 0.0, 0.0, False, "time not cross-checked"),
  (datetime(2020, 1, 1, tzinfo=bls.KST).timestamp(), math.nan, math.nan, False, "system time invalid"),
  (math.nan, NOW * 1000, math.nan, False, "system time invalid"),
])
def test_clock_cross_check(system, gps_ms, car_ms, ok, reason):
  assert bls.verify_clock(system, gps_ms, car_ms) == (ok, reason)


# ───────────────────────── position and section ─────────────────────────

def on_line(index, fraction=0.5, offset_m=0.0, reverse=False):
  """(lat, lon, heading) on segment index of the reference line, offset_m to the east."""
  (lat0, lon0), (lat1, lon1) = bls.GYEONGBU_POLYLINE[index], bls.GYEONGBU_POLYLINE[index + 1]
  lat, lon = lat0 + (lat1 - lat0) * fraction, lon0 + (lon1 - lon0) * fraction
  lon += offset_m / (111320.0 * math.cos(math.radians(lat)))
  heading = bls.project(lat, lon).bearing_deg
  return lat, lon, (heading + 180.0) % 360.0 if reverse else heading


WEEKDAY_POINT = 6      # 37.25 N: 양재IC ~ 안성IC
WEEKEND_POINT = 40     # south of 천안JCT
CRISIS_POINT = 20      # 안성IC ~ 천안JCT


def gps_msg(lat, lon, heading, *, accuracy=5.0, speed=30.0, unix_ms=None, fix=True):
  gps = log.GpsLocationData.new_message()
  gps.latitude, gps.longitude, gps.bearingDeg, gps.speed = lat, lon, heading, speed
  gps.horizontalAccuracy, gps.bearingAccuracyDeg, gps.hasFix = accuracy, 2.0, fix
  gps.unixTimestampMillis = int(NOW * 1000) if unix_ms is None else unix_ms
  return gps


class Drive:
  """BusLaneSchedule fed like DesireHelper feeds it."""

  def __init__(self, now=NOW):
    self.schedule = bls.BusLaneSchedule()
    self.cs = car.CarState.new_message(navLinkClass=1, navDataValid=True)
    self.carrot = None
    self.gps = None
    self.gps_fresh = True
    self.now = now

  def at(self, lat, lon, heading, **kw):
    self.gps = gps_msg(lat, lon, heading, unix_ms=kw.pop("unix_ms", int(self.now * 1000)), **kw)
    return self

  def run(self, seconds):
    for _ in range(frames(seconds)):
      self.now += DT_MDL
      self.schedule.update(carstate=self.cs, carrot_man=self.carrot, carrot_man_fresh=self.carrot is not None,
                           gps=self.gps, gps_fresh=self.gps_fresh, now_unix_s=self.now)
    return self.schedule


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("point,section", [(WEEKDAY_POINT, Section.WEEKDAY), (CRISIS_POINT, Section.CRISIS),
                                           (WEEKEND_POINT, Section.WEEKEND), (1, Section.SEOUL)])
def test_section_entry_needs_confirmation(point, section, reverse):
  drive = Drive().at(*on_line(point, reverse=reverse))
  assert drive.run(bls.SECTION_CONFIRM_S - 0.2).section.section == Section.UNKNOWN
  assert drive.schedule.operation == Op.UNKNOWN
  assert drive.run(0.4).section.section == section


def test_closed_lane_on_a_weekday_night_and_open_in_the_morning():
  drive = Drive().at(*on_line(WEEKDAY_POINT))
  assert drive.run(6.0).operation == Op.INACTIVE and drive.schedule.reason == ""
  drive = Drive(kst(2026, 12, 10, 9, 0)).at(*on_line(WEEKDAY_POINT))
  assert drive.run(6.0).operation == Op.ACTIVE


def test_section_exit():
  drive = Drive().at(*on_line(WEEKDAY_POINT))
  drive.run(6.0)
  drive.at(*on_line(WEEKDAY_POINT, offset_m=2000.0))
  assert drive.run(bls.SECTION_CONFIRM_S - 0.2).section.section == Section.WEEKDAY
  assert drive.run(0.4).section.section == Section.OUTSIDE
  assert drive.schedule.operation == Op.UNKNOWN and drive.schedule.reason == "outside Gyeongbu section"


@pytest.mark.parametrize("case", ["crossing expressway", "parallel road", "ramp", "junction", "local road",
                                  "beyond the end", "far away"])
def test_roads_that_are_not_the_gyeongbu_main_line(case):
  drive = Drive()
  lat, lon, heading = on_line(WEEKDAY_POINT)
  if case == "crossing expressway":
    heading += 90.0                  # e.g. 영동 at 신갈JC, 평택제천 at 안성JC
  elif case == "parallel road":
    lon += 400.0 / (111320.0 * math.cos(math.radians(lat)))
  elif case == "ramp":
    drive.cs.navLinkClass = 2        # IC
  elif case == "junction":
    drive.cs.navLinkClass = 3        # JC
  elif case == "local road":
    drive.cs.navLinkClass = 5
  elif case == "beyond the end":
    (lat0, lon0), (lat1, lon1) = bls.GYEONGBU_POLYLINE[-2], bls.GYEONGBU_POLYLINE[-1]
    lat, lon = lat1 + (lat1 - lat0) * 0.5, lon1 + (lon1 - lon0) * 0.5
    heading = bls.project(lat1, lon1).bearing_deg
  else:
    lat, lon = 35.1, 129.0
  drive.at(lat, lon, heading)
  assert drive.run(8.0).section.section == Section.OUTSIDE
  assert drive.schedule.operation == Op.UNKNOWN


@pytest.mark.parametrize("cause", ["stale", "no fix", "inaccurate", "bearing inaccurate", "stopped", "nav data invalid"])
def test_gps_loss_after_the_hold(cause):
  drive = Drive().at(*on_line(WEEKDAY_POINT))
  assert drive.run(6.0).operation == Op.INACTIVE
  if cause == "stale":
    drive.gps_fresh = False
  elif cause == "no fix":
    drive.at(*on_line(WEEKDAY_POINT), fix=False)
  elif cause == "inaccurate":
    drive.at(*on_line(WEEKDAY_POINT), accuracy=60.0)
  elif cause == "bearing inaccurate":
    drive.at(*on_line(WEEKDAY_POINT))
    drive.gps.bearingAccuracyDeg = 180.0
  elif cause == "stopped":
    drive.at(*on_line(WEEKDAY_POINT), speed=0.0)    # no heading
  else:
    drive.cs.navDataValid = False
  assert drive.run(bls.GPS_LOST_S - 0.2).operation == Op.INACTIVE   # short gaps are held
  assert drive.run(0.4).operation == Op.UNKNOWN
  assert drive.schedule.section.section == Section.UNKNOWN


def test_qcom_fix_without_reported_accuracy_is_used():
  # qcomgpsd leaves horizontalAccuracy at 0
  drive = Drive().at(*on_line(WEEKDAY_POINT), accuracy=0.0)
  assert drive.run(6.0).operation == Op.INACTIVE and drive.schedule.section.source == "comma"


def test_carrot_position_alone_with_the_car_clock():
  drive = Drive()
  lat, lon, heading = on_line(WEEKDAY_POINT)
  drive.carrot = type("CarrotMan", (), {"xPosLat": lat, "xPosLon": lon, "xPosAngle": heading, "xPosSpeed": 100.0})()
  drive.cs.datetime = int(NOW * 1000)
  assert drive.run(6.0).operation == Op.INACTIVE and drive.schedule.section.source == "carrot"
  drive.cs.datetime = 0
  assert drive.run(bls.CLOCK_HOLD_S + 1.0).operation == Op.UNKNOWN
  assert drive.schedule.reason == "time not cross-checked"


def test_gps_sources_that_disagree_give_no_position():
  drive = Drive().at(*on_line(WEEKDAY_POINT))
  lat, lon, heading = on_line(WEEKDAY_POINT, offset_m=300.0)
  drive.carrot = type("CarrotMan", (), {"xPosLat": lat, "xPosLon": lon, "xPosAngle": heading, "xPosSpeed": 100.0})()
  assert drive.run(8.0).section.section == Section.UNKNOWN and drive.schedule.section.reason == "GPS sources disagree"


@pytest.mark.parametrize("system_offset_s,unix_ms,reason", [
  (-7 * 365 * 86400.0, None, "system time invalid"),
  (0.0, int((NOW + 600) * 1000), "system time differs from GPS"),
])
def test_wrong_system_time_is_never_closed(system_offset_s, unix_ms, reason):
  drive = Drive(NOW + system_offset_s).at(*on_line(WEEKDAY_POINT), unix_ms=unix_ms or int(NOW * 1000))
  if unix_ms is None:
    drive.gps.unixTimestampMillis = 0  # a wrong system clock with no GNSS time yet
  assert drive.run(6.0).operation == Op.UNKNOWN and drive.schedule.reason == reason


def test_a_verified_clock_survives_a_short_gnss_gap_but_not_a_jump():
  drive = Drive().at(*on_line(WEEKDAY_POINT))
  drive.carrot = None
  drive.run(6.0)
  drive.gps.unixTimestampMillis = 0             # no GNSS time for a moment, position still fine
  assert drive.run(bls.CLOCK_HOLD_S - 1.0).operation == Op.INACTIVE
  assert drive.run(2.0).operation == Op.UNKNOWN and drive.schedule.reason == "time not cross-checked"
  drive = Drive().at(*on_line(WEEKDAY_POINT))
  drive.run(6.0)
  drive.gps.unixTimestampMillis = 0
  drive.now -= 3600.0                           # the system clock jumps back
  assert drive.run(DT_MDL).operation == Op.UNKNOWN


def test_operation_changes_with_the_clock_through_unknown():
  drive = Drive(kst(2026, 12, 10, 21, 50)).at(*on_line(WEEKDAY_POINT))
  ops = [drive.run(10.0).operation]
  for _ in range(40):           # 21:50 -> 22:10 in 30 s steps
    drive.now += 30.0
    drive.gps.unixTimestampMillis = int(drive.now * 1000)
    ops.append(drive.run(DT_MDL).operation)
  assert ops[0] == Op.UNKNOWN and ops[-1] == Op.INACTIVE
  assert Op.ACTIVE not in ops


# ───────────────────────── general lane numbers ─────────────────────────

def numbered(road, left, operation, apply_schedule):
  feed = Feed()
  feed.bus_operation, feed.apply_schedule = operation, apply_schedule
  feed.road(road, left=left)
  return feed.tick(4.0)


@pytest.mark.parametrize("operation", list(Op))
def test_shadow_mode_always_excludes_and_logs_the_scheduled_number(operation):
  lanes = numbered(P2, BLUE_DASHED, operation, False)
  assert (lanes.physical_lane, lanes.general_lane, lanes.bus_lane) == (2, 1, BusLane.PRESENT)
  expected = {Op.ACTIVE: 1, Op.INACTIVE: 2, Op.UNKNOWN: 0}[operation]
  assert lanes.scheduled_general_lane == expected
  assert ("sched:" in lanes.summary) == (expected != 1)


@pytest.mark.parametrize("operation,general,block", [
  (Op.ACTIVE, 1, "general lane 1"),
  (Op.INACTIVE, 2, ""),                     # counted; the blue-line hold still keeps the overtake out of it
  (Op.UNKNOWN, 0, "bus lane operation unknown"),
])
def test_applied_schedule_numbers_the_bus_lane(operation, general, block):
  lanes = numbered(P2, BLUE_DASHED, operation, True)
  assert lanes.physical_lane == 2 and lanes.general_lane == general
  if block:
    assert lanes.start_block_reason() == block
  assert lanes.layout == LaneLayout(BusLane.PRESENT, 1, 0)


@pytest.mark.parametrize("operation", list(Op))
@pytest.mark.parametrize("apply_schedule", [False, True])
def test_a_road_without_bus_lane_is_not_affected(operation, apply_schedule):
  lanes = numbered(P2, WHITE_DASHED, operation, apply_schedule)
  assert (lanes.physical_lane, lanes.general_lane, lanes.start_block_reason()) == (2, 2, "")


def test_in_the_bus_lane_stays_refused_when_it_is_open():
  feed = Feed()
  feed.bus_operation, feed.apply_schedule = Op.INACTIVE, True
  feed.road(P1, left=YELLOW_SOLID, right=BLUE_DASHED)
  lanes = feed.tick(4.0)
  assert lanes.in_bus_lane and lanes.general_lane == 1 and lanes.start_block_reason() == "in bus lane"


def test_map_lane_count_mismatch_still_applies():
  feed = Feed()
  feed.bus_operation, feed.apply_schedule = Op.INACTIVE, True
  feed.cs.vehicleNaviMapLaneCount, feed.cs.vehicleNaviMapLaneCountValid = 1, True
  feed.road(P2, left=BLUE_DASHED)
  assert feed.tick(4.0).mismatch == "lane count mismatch"


def test_renumbering_holds_the_start_and_needs_new_confirmation():
  feed = Feed()
  feed.bus_operation, feed.apply_schedule = Op.ACTIVE, True
  feed.road(P2, left=BLUE_DASHED)
  assert feed.tick(4.0).general_lane == 1
  feed.bus_operation = Op.UNKNOWN
  assert feed.tick(1.0).general_lane == 0
  feed.bus_operation = Op.INACTIVE      # through an unknown gap: still a renumbering of the same lane
  lanes = feed.tick()
  assert lanes.general_lane == 2 and lanes.renumber_hold > 0.0 and lanes.start_block_reason() == "lane renumbered"
  assert lanes.confidence != ln.LaneConfidence.HIGH
  feed.tick(ln.RENUMBER_HOLD_S)
  assert lanes.renumber_hold == 0.0 and lanes.start_block_reason() == ""


def test_in_lane_uses_the_recorded_numbering():
  lanes = numbered(P2, BLUE_DASHED, Op.INACTIVE, True)
  layout = LaneLayout(BusLane.PRESENT, 1, 0)
  assert lanes.general_lane == 2
  assert lanes.in_lane(1, 2, layout, Op.ACTIVE) == ""     # the session's numbering: general 1
  assert lanes.in_lane(2, 2, layout, Op.INACTIVE) == ""
  assert lanes.in_lane(2, 2, layout, Op.ACTIVE) == "not general lane 2"


# ───────────────────────── DesireHelper: overtake, return, ATC ─────────────────────────

class FixedSchedule:
  """Stands in for BusLaneSchedule so a scenario can turn the operation over at a chosen moment."""
  summary = "GB:test"

  def __init__(self, operation):
    self.operation = operation

  def update(self, **kwargs):
    return self.operation


def schedule_rig(monkeypatch, operation, mode=1, **params):
  rig = Rig(monkeypatch, BusLaneSchedule=mode, **params)
  rig.helper.bus_lane_schedule = FixedSchedule(operation)
  return rig


def test_renumbering_alone_never_starts_an_overtake(monkeypatch):
  rig = schedule_rig(monkeypatch, Op.ACTIVE)
  behind_bus_lane(rig)                            # physical 3 = general 2 while the bus-only lane operates
  rig.helper.bus_lane_schedule.operation = Op.INACTIVE
  never_arms(rig, BUS_LANE_HOLD_S + 5.0)          # physical 3 = general 3 once it is closed
  assert rig.ovt.lanes.general_lane == 3 and rig.ovt.lanes.start_block_reason() == "general lane 3+"
  rig.helper.bus_lane_schedule.operation = Op.ACTIVE
  rig.step()
  assert rig.ovt.lanes.start_block_reason() == "lane renumbered"
  never_arms(rig, ln.RENUMBER_HOLD_S - 0.2)
  # After the hold the slow lead (the actual reason) must still hold for the usual confirmation times.
  assert rig.run_until(S.ARMED, ln.CONFIRM_S + ovt_module.TRIGGER_CONFIRM_S + 1.0)
  assert rig.ovt.lanes.general_lane == 2


def test_operation_change_during_the_overtake_keeps_the_return_target(monkeypatch):
  rig = schedule_rig(monkeypatch, Op.ACTIVE)
  behind_bus_lane(rig)
  assert rig.run_until(S.ARMED, BUS_LANE_HOLD_S + 10.0)
  logs = []
  for _ in range(frames(1.5)):
    rig.step()
    logs.append(rig.helper.desireLog)
    if rig.ovt.state == S.SIGNAL_LEFT:
      break
  assert rig.ovt.session == OvertakeSession(2, 3, LaneLayout(BusLane.PRESENT, 1, 0), Op.ACTIVE, Op.ACTIVE)
  assert any(entry.startswith("OVT session G2 P3 op:ON/num:ON") for entry in logs)
  rig.probability = 1.0
  assert rig.run_until(S.CHANGING_LEFT, 4.0)
  rig.step(frames(0.5))
  rig.geometry(tuple(y + 1.3 for y in LINES), (-9.75 + 1.3, 12.0))
  rig.step(2)
  place(rig, P2, left=BLUE_DASHED)
  rig.lead(status=False)
  rig.step(frames(0.5))
  rig.probability = 0.0
  assert rig.run_until(S.PASSING, 3.0)
  rig.passed_target()

  # 21:00: the bus-only lane closes. Under the new numbering physical 2 is general 2, but the session's lane is
  # still physical 2 = its general 1: nothing is recalculated and nothing new is asked for.
  rig.helper.bus_lane_schedule.operation = Op.INACTIVE
  logs = []
  for _ in range(frames(ovt_module.LANE1_MIN_S + 2.0)):
    state = rig.step()
    logs.append(rig.helper.desireLog)
    assert rig.ovt.request != 1
    if state == S.RETURN_WAIT:
      break
  assert rig.ovt.state == S.RETURN_WAIT
  assert rig.ovt.lanes.general_lane == 2 and rig.ovt.lanes.physical_lane == 2
  assert any(entry.startswith("OVT bus lane operation ON->OFF during the session: target kept G1 P2") for entry in logs)
  assert rig.run_until(S.CHANGING_RIGHT, 5.0)
  place(rig, P3)
  assert rig.run_until(S.IDLE, 3.0) and rig.ovt.reason == "returned"
  rig.step(frames(ovt_module.RETURN_VERIFY_S))
  assert rig.ovt.return_result == "verified"
  # Back in physical 3, which the closed bus-only lane now makes general 3: no new overtake from here.
  assert rig.ovt.lanes.general_lane == 3
  never_arms(rig, 10.0)


@pytest.mark.parametrize("mode", [0, 1])
def test_closed_bus_lane_is_never_entered(monkeypatch, mode):
  # Beside the bus-only lane after hours: general lane 2 when applied, but the blue line keeps it out.
  rig = schedule_rig(monkeypatch, Op.INACTIVE, mode=mode)
  place(rig, P2, left=BLUE_DASHED)
  never_arms(rig, 20.0)
  assert rig.ovt.lanes.general_lane == (2 if mode else 1)
  reason = rig.ovt._trigger(rig.state, rig.radar, rig.carrot, LCS.off)[1]
  assert reason == ("bus lane" if mode else "general lane 1")


def test_unknown_operation_leaves_general_lane_2_unconfirmed(monkeypatch):
  rig = schedule_rig(monkeypatch, Op.ACTIVE)
  behind_bus_lane(rig)
  rig.helper.bus_lane_schedule.operation = Op.UNKNOWN
  never_arms(rig, BUS_LANE_HOLD_S + 10.0)
  assert rig.ovt.lanes.start_block_reason() == "bus lane operation unknown"


@pytest.mark.parametrize("operation", list(Op))
@pytest.mark.parametrize("road,side,left", [(P2, "right", BLUE_DASHED), (P4, "left", WHITE_DASHED),
                                            (P3, "left", WHITE_DASHED)])
def test_atc_is_not_limited_and_records_the_lane_context(monkeypatch, operation, road, side, left):
  rig = schedule_rig(monkeypatch, operation, LaneChangeNeedTorque=0)
  place(rig, road, left=left)
  rig.step(frames(5.5))
  rig.carrot.atcType = f"atc {side}"
  rig.step(2)
  assert rig.helper.lane_change_state == LCS.preLaneChange
  attr = side + 'LaneLine'
  dashed = getattr(rig.state, attr)
  setattr(rig.state, attr, WHITE_SOLID)
  rig.step()
  setattr(rig.state, attr, dashed)
  rig.state.steeringPressed, rig.state.steeringTorque = True, 1. if side == "left" else -1.
  logs = []
  for _ in range(frames(2.0)):
    rig.step()
    logs.append(rig.helper.desireLog)
    if rig.helper.lane_change_state == LCS.laneChangeStarting:
      break
  assert rig.helper.lane_change_state == LCS.laneChangeStarting
  assert not rig.helper.lane_change_overtake_request and rig.ovt.state == S.IDLE
  started = [entry for entry in logs if entry.startswith(f"ATC lane change {side}")]
  assert started and f"op:{bls.OPERATION_TEXT[operation]}" in started[0] and "GB:test" in started[0]


def test_desire_helper_reads_gps_and_clock(monkeypatch):
  rig = Rig(monkeypatch)
  lat, lon, heading = on_line(WEEKDAY_POINT)
  gps = gps_msg(lat, lon, heading)
  update = rig.helper.update
  clock = {"now": NOW, "fresh": True}

  def update_with_gps(*args, **kwargs):
    clock["now"] += DT_MDL
    gps.unixTimestampMillis = int(clock["now"] * 1000)
    return update(*args, **kwargs, gps_location=gps, gps_fresh=clock["fresh"], now_unix_s=clock["now"])
  rig.helper.update = update_with_gps

  rig.step(frames(6.0))
  assert rig.helper.bus_operation == Op.INACTIVE
  assert "op:OFF" in rig.helper.lane_context.summary and "op:OFF" in rig.ovt.lanes.summary
  # shadow (default): the overtake numbering still excludes; the decision is unchanged
  assert not rig.ovt.lanes.schedule_applied
  clock["fresh"] = False
  rig.step(frames(bls.GPS_LOST_S + 0.5))
  assert rig.helper.bus_operation == Op.UNKNOWN


def test_schedule_exception_does_not_stop_the_lane_change_logic(monkeypatch):
  rig = Rig(monkeypatch)

  class Broken:
    def update(self, **kwargs):
      raise ValueError("broken")
  rig.helper.bus_lane_schedule = Broken()
  assert rig.run_until(S.ARMED, 8.0)
  assert rig.helper.bus_operation == Op.UNKNOWN
