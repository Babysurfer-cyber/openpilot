"""Slow moving object in our lane that only the radars see (radar_motion/slow_object.py) and its DPathRadarD hook."""
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from opendbc.car.hyundai.values import HyundaiExtFlags, HyundaiFlags
from openpilot.selfdrive.carrot.radar import radard_dpath as runtime
from openpilot.selfdrive.carrot.radar_motion.slow_object import (
  BAND_ALERT,
  BAND_REFERENCE,
  LaneGeometry,
  SlowObjectDetector,
  SlowPoint,
  lane_geometry_from_model,
  lane_position,
  merge_lead_two,
  points_from_live_tracks,
)

DT = 0.05
KPH = 1 / 3.6
XS = tuple(float(x) for x in range(0, 200, 5))
FRONT, CORNER, SCC = "frontRadar", "corner180", "scc"


def flat(value):
  return (float(value),) * len(XS)


def lane(left=-1.7, right=1.7, edge_left=-9.0, edge_right=9.0, prob=0.9, stds=(0.3, 0.3)):
  return LaneGeometry(XS, flat(left), flat(right), flat(edge_left), flat(edge_right), prob, *stds)


WALL_RIGHT = lane(left=-1.7, right=1.4, edge_right=2.2)  # like the tunnel: the wall 0.8 m behind the right line


def rider(d=35.0, y=-0.8, v=24 * KPH, v_ego=37 * KPH, *, corner=True, scc=False, track_id=59, corner_y=None):
  """The returns of one object; y is left positive as in liveTracks."""
  points = [SlowPoint(FRONT, track_id, d, y, v - v_ego, v)]
  if corner:
    points.append(SlowPoint(CORNER, 6059, d - 1.0, y if corner_y is None else corner_y, v - v_ego, v))
  if scc:
    points.append(SlowPoint(SCC, 0, d + 0.4, 0.0, v - v_ego, v))
  return tuple(points)


def run(detector=None, *, seconds=2.0, start=100.0, geometry=None, d=35.0, v=24 * KPH, v_ego=37 * KPH, y=-0.8, steering=0.0,
        blinker=False, leads=(), points=None, **kwargs):
  """Approach an object; returns the detector, its records with their time, and the end time and distance."""
  detector = detector or SlowObjectDetector()
  geometry = geometry or lane()
  records, t = [], start
  options = {key: kwargs.pop(key) for key in ("stock_accel", "driver_brake") if key in kwargs}
  for i in range(int(round(seconds / DT)) + 1):
    t = start + i * DT
    current = points if points is not None else rider(d, y, v, v_ego, **kwargs)
    records += [(round(t - start, 2), r) for r in
                detector.update(t, v_ego, steering, blinker, current, lambda: geometry, leads, **options)]
    d += (v - v_ego) * DT
  return detector, records, t, d


def lead(d, v, **extra):
  return {"status": True, "dRel": d, "vLead": v, "yRel": 0.0, **extra}


def test_a_rider_no_lead_covers_is_reported_once_after_half_a_second():
  detector, records, *_ = run(seconds=4.0)
  assert [r.kind for _, r in records] == ["start"]
  t, record = records[0]
  assert 0.5 <= t <= 0.7
  assert (record.band, record.object_id, record.track_id, record.corner, record.scc) == (BAND_ALERT, 1, 59, True, False)
  assert record.v_object_kph == pytest.approx(24.0) and record.v_ego_kph == pytest.approx(37.0)
  assert detector.object.object_id == 1
  assert all(not isinstance(v, float) or round(v, 2) == v for v in record.log_fields().values())


@pytest.mark.parametrize("v_kph, band", ((5, None), (7.9, None), (8.1, BAND_ALERT), (30, BAND_ALERT), (39.9, BAND_ALERT),
                                         (40.5, BAND_REFERENCE), (59, BAND_REFERENCE), (62, None)))
def test_object_speed_bands(v_kph, band):
  detector, records, *_ = run(v=v_kph * KPH, v_ego=(v_kph + 12) * KPH if v_kph > 10 else 25 * KPH, d=50.0)
  assert [r.band for _, r in records] == ([] if band is None else [band])
  assert (detector.object is not None) == (band == BAND_ALERT)  # the reference band is only logged


@pytest.mark.parametrize("change", (
  {"v_ego": 19 * KPH, "v": 12 * KPH},           # we are slow
  {"v": 35 * KPH},                           # hardly closing in: 2 km/h
  {"v": 45 * KPH},                           # it drives away
  {"d": 75.0, "seconds": 0.8},                  # too far
  {"blinker": True},
  {"steering": 60.0}, {"steering": -60.0},
  {"corner": False},                         # one radar alone
  {"corner": True, "corner_y": 1.6},            # the corner return is another object
  {"geometry": lane(prob=0.3)},              # lane lines not reliable
  {"geometry": lane(left=-3.0, right=3.0)},  # not a lane
))
def test_start_conditions(change):
  assert run(**change)[1] == []


def test_the_stock_scc_also_confirms_the_front_radar():
  _, records, *_ = run(corner=False, scc=True)
  assert [(r.corner, r.scc) for _, r in records] == [(False, True)]


@pytest.mark.parametrize("y, inside", ((0.0, True), (-0.9, True), (-1.1, False), (0.9, True), (1.1, False), (-3.2, False)))
def test_an_object_must_be_well_inside_a_line_with_another_lane_behind_it(y, inside):
  assert bool(run(y=y)[1]) == inside


@pytest.mark.parametrize("y, inside", ((-1.3, True), (-1.5, True), (-1.7, False), (1.1, False)))
def test_where_the_road_ends_behind_the_line_the_object_may_ride_on_it(y, inside):
  assert bool(run(y=y, geometry=WALL_RIGHT)[1]) == inside


def test_an_uncertain_road_edge_does_not_relax_the_line():
  uncertain = lane(left=-1.7, right=1.4, edge_right=2.2, stds=(0.3, 1.2))
  assert run(y=-1.3, geometry=uncertain)[1] == []


def test_the_corner_radar_gives_the_lateral_position():
  # The front radar alone puts the object on the line (as in the tunnel log), the corner radar inside.
  assert run(y=-1.7, corner_y=-0.8)[1]
  assert run(y=-0.8, corner_y=-1.7)[1] == []


def test_the_lane_is_measured_at_the_distance_of_the_object():
  # Our lane bends right: 3 m at the object's distance. Straight ahead there is the next lane.
  offsets = tuple(3.0 * (x / 36.5) ** 2 for x in XS)
  bend = LaneGeometry(XS, tuple(o - 1.7 for o in offsets), tuple(o + 1.7 for o in offsets), flat(-9), flat(12), 0.9, 0.3, 0.3)
  assert run(geometry=bend, y=-3.0, seconds=0.8, v=33 * KPH)[1]
  assert run(geometry=bend, y=0.0, seconds=0.8, v=33 * KPH)[1] == []


def test_lane_position_needs_the_lines_at_the_object():
  assert lane_position(None, 30.0, 0.0) is None
  assert lane_position(lane(), 250.0, 0.0) is None
  position = lane_position(lane(), 30.0, -0.5)
  assert (position.to_left_m, position.to_right_m) == (pytest.approx(2.2), pytest.approx(1.2))


# Objects the planner already has

@pytest.mark.parametrize("leads, reported", (
  ((lead(35.0, 24 * KPH),), False),               # the object itself
  ((None, lead(20.0, 20 * KPH)), False),          # something nearer and slower
  ((lead(20.0, 50 * KPH),), True),                # nearer but much faster
  ((lead(60.0, 36 * KPH),), True),                # the car far ahead the camera follows
  (({"status": False, "dRel": 35.0, "vLead": 24 * KPH},), True),
))
def test_only_objects_without_a_lead_are_reported(leads, reported):
  assert bool(run(leads=leads, seconds=1.0)[1]) == reported


def test_a_lead_that_flickers_off_is_not_reported():
  detector = SlowObjectDetector()
  _, records, t, d = run(detector, leads=(lead(30.0, 24 * KPH),), seconds=1.0)
  assert records == []
  _, records, t, d = run(detector, start=t + DT, d=d, seconds=0.3)
  assert records == []
  _, records, t, d = run(detector, start=t + DT, d=d, leads=(lead(30.0, 24 * KPH),), seconds=1.0)
  assert records == []


def test_a_lead_that_is_lost_while_it_leaves_the_lane_is_not_reported():
  detector = SlowObjectDetector()
  _, _, t, d = run(detector, leads=(lead(35.0, 24 * KPH),), seconds=1.5)
  records, y = [], -0.8
  for _ in range(60):  # the car in front turns right; the camera drops it when it crosses the line
    y -= 0.05
    t += DT
    leads = (lead(d, 24 * KPH),) if y > -1.2 else ()
    records += detector.update(t, 37 * KPH, 0.0, False, rider(d, y), lane, leads)
    d += -13 * KPH * DT
  assert records == []


def test_an_object_that_becomes_a_lead_is_released_and_keeps_its_number():
  detector, records, t, d = run(d=60.0)
  assert detector.object.object_id == 1
  _, records, t, d = run(detector, start=t + DT, d=d, leads=(lead(40.0, 24 * KPH),), seconds=2.0)
  assert records == [] and detector.object.known_lead  # still reported, marked as known
  _, records, t, d = run(detector, start=t + DT, d=d, leads=(lead(35.0, 24 * KPH),), seconds=1.5)
  assert [(r.kind, r.reason) for _, r in records] == [("end", "became a lead")] and detector.object is None
  _, records, *_ = run(detector, start=t + DT, d=d, seconds=1.0)
  assert [(r.kind, r.object_id) for _, r in records] == [("start", 1)]


# Following a reported object

def reported(**kwargs):
  detector, records, t, d = run(**kwargs)
  assert [r.kind for _, r in records] == ["start"]
  return detector, t, d


def follow(detector, t, points, *, seconds=1.0, geometry=None, v_ego=37 * KPH, **kwargs):
  records = []
  for _ in range(int(round(seconds / DT))):
    t += DT
    records += detector.update(t, v_ego, 0.0, False, points, lambda: geometry or lane(), **kwargs)
  return records, t


def test_an_object_that_slows_down_and_stops_is_kept():
  detector, t, d = reported()
  v = 24 * KPH
  while v > 0:
    v = max(0.0, v - 2.0 * DT)
    t += DT
    assert detector.update(t, v, 0.0, False, rider(d, v=v, v_ego=v), lane) == []
  assert detector.object is not None and detector.lead()["vLead"] == 0.0
  assert follow(detector, t, rider(d, v=0.0, v_ego=0.0), v_ego=0.0, seconds=5.0)[0] == []


def test_following_continues_with_the_blinker_on_until_we_leave_the_lane():
  detector, t, d = reported()
  assert detector.update(t + DT, 30 * KPH, 0.0, True, rider(d, v_ego=30 * KPH), lane) == []
  assert detector.object is not None


@pytest.mark.parametrize("points, geometry, reason, seconds", (
  ((), None, "track lost", 0.7),
  ("outside", None, "left the lane", 0.7),
))
def test_an_object_is_dropped_when(points, geometry, reason, seconds):
  detector, t, d = reported(v=33 * KPH)
  v = 37 * KPH
  if points == "outside":
    for y in (-1.3, -1.8, -2.3):
      t += DT
      assert detector.update(t, v, 0.0, False, rider(d, y, v=v, v_ego=v), lane) == []
    points = rider(d, -2.3, v=v, v_ego=v)
  elif points == "same":
    points = rider(d, v=v, v_ego=v)
  short, t = follow(detector, t, points, geometry=geometry, seconds=seconds - 0.4)
  assert short == [] and detector.object is not None
  records, _ = follow(detector, t, points, geometry=geometry, seconds=0.4)
  assert [(r.kind, r.reason) for r in records] == [("end", reason)] and detector.object is None


def test_a_near_object_straight_ahead_is_kept_without_lane_lines():
  no_lines, v = lane(prob=0.1), 37 * KPH
  for d, y, kept in ((25.0, -1.4, True), (25.0, -2.2, False), (40.0, -0.8, False)):
    detector, t, _ = reported(v=33 * KPH)
    detector._object.point = rider(d, y, v=v, v_ego=v)[0]  # it got there meanwhile
    records, t = follow(detector, t, rider(d, y, v=v, v_ego=v), geometry=no_lines, seconds=0.9)
    assert records == []
    records, t = follow(detector, t, rider(d, y, v=v, v_ego=v), geometry=no_lines, seconds=5.0)
    assert [r.reason for r in records] == ([] if kept else ["lane unknown"])


def test_a_new_track_number_of_the_same_object_is_taken_over():
  detector, t, d = reported()
  for _ in range(20):
    t += DT
    d += -13 * KPH * DT
    assert detector.update(t, 37 * KPH, 0.0, False, rider(d, track_id=77), lane) == []
  assert detector.object.point.track_id == 77 and detector.object.object_id == 1


def test_a_nearer_object_replaces_the_followed_one():
  detector, t, d = reported(d=60.0)
  near_d, records = d - 12.0, []
  for _ in range(24):
    t += DT
    d, near_d = d - 13 * KPH * DT, near_d - 13 * KPH * DT
    records += detector.update(t, 37 * KPH, 0.0, False, rider(d) + rider(near_d, track_id=70), lane)
  assert [(r.kind, r.track_id, r.object_id, r.reason) for r in records] == [("end", 59, 1, "nearer object"), ("start", 70, 2, "")]


def test_an_object_slowing_into_the_alert_band_is_reported_as_new():
  detector, records, t, d = run(v=43 * KPH, v_ego=55 * KPH, d=60.0)
  assert [r.band for _, r in records] == [BAND_REFERENCE] and detector.object is None
  _, records, *_ = run(detector, v=39 * KPH, v_ego=55 * KPH, d=d, start=t + DT)
  assert [(r.kind, r.band, r.reason) for _, r in records] == [("end", BAND_REFERENCE, "slowed down"), ("start", BAND_ALERT, "")]


def test_the_end_record_compares_the_stock_request_with_the_driver():
  detector, t, d = reported(stock_accel=0.4)
  points = rider(d, v=33 * KPH, v_ego=33 * KPH)
  detector._object.point = points[0]
  _, t = follow(detector, t, points, seconds=0.5, stock_accel=0.2)
  _, t = follow(detector, t, points, seconds=1.0, stock_accel=-1.3)
  _, t = follow(detector, t, points, seconds=0.5, stock_accel=-2.0, driver_brake=True)
  [end] = detector.reset()
  assert (end.kind, end.reason, end.min_stock_accel) == ("end", "reset", -2.0)
  assert end.driver_brake_s - end.stock_brake_s == pytest.approx(1.0)
  assert end.held_s == pytest.approx(end.driver_brake_s + 0.45, abs=0.06)


def test_bad_time_and_values_reset_without_raising():
  detector, t, d = reported()
  assert [r.reason for r in detector.update(t + 1.0, 37 * KPH, 0.0, False, rider(d), lane)] == ["reset"]
  detector, t, d = reported()
  assert [r.reason for r in detector.update(t + DT, float("nan"), 0.0, False, rider(d), lane)] == ["reset"]
  assert detector.object is None and detector.reset() == []


# Lead for the planner

SLOW = lead(30.0, 24 * KPH)


@pytest.mark.parametrize("lead_one, lead_two, expected", (
  (None, None, "slow"),
  (lead(60.0, 40 * KPH), None, "slow"),
  (lead(31.0, 25 * KPH), None, "two"),                       # it is leadOne already
  (None, lead(15.0, 20 * KPH), "two"),                       # a nearer, slower second lead
  (None, lead(20.0, 80 * KPH), "slow"),                      # a nearer second lead that limits us less
  (None, {"status": False, "dRel": 0.0, "vLead": 0.0}, "slow"),
))
def test_merge_lead_two(lead_one, lead_two, expected):
  slow = dict(SLOW)
  assert merge_lead_two(slow, lead_one, lead_two) is (slow if expected == "slow" else lead_two)
  assert merge_lead_two(None, lead_one, lead_two) is lead_two


# Inputs from the messages

def model(change="off"):
  def line(y):
    return NS(x=XS, y=flat(y))

  return NS(meta=NS(laneChangeState=change), laneLines=[line(-5), line(-1.7), line(1.7), line(5)],
            laneLineProbs=[.9, .8, .7, .9], roadEdges=[line(-9), line(9)], roadEdgeStds=[.3, .4])


def test_lane_geometry_from_model():
  geometry = lane_geometry_from_model(model())
  assert (geometry.left[0], geometry.right[0], geometry.edge_left[0], geometry.edge_right[0]) == (-1.7, 1.7, -9.0, 9.0)
  assert (geometry.line_prob, geometry.edge_left_std, geometry.edge_right_std) == (.7, .3, .4)
  assert lane_geometry_from_model(model("laneChangeStarting")) is None
  assert lane_geometry_from_model(NS()) is None


def test_points_from_live_tracks():
  def point(source, **kwargs):
    return NS(**{"trackId": 1, "radarSource": source, "dRel": 20.0, "yRel": 0.0, "vRel": -3.0, "vLead": 7.0, "measured": True, **kwargs})
  points = points_from_live_tracks([
    point("frontRadar"), point("corner235"), point("scc"), point("other"), point("frontRadar", measured=False),
    point("frontRadar", vRel=float("nan")), point("frontRadar", dRel=120.0), point("frontRadar", dRel=0.0),
  ])
  assert [p.source for p in points] == ["frontRadar", "corner235", "scc"]


# DPathRadarD hook

class FakeSm(dict):
  def __init__(self, time_s, v_ego, **car_state):
    m = model()
    m.roadEdges[1] = NS(x=XS, y=flat(2.4))  # a wall right behind the right line, as in the tunnel
    m.timestampEof, m.velocity = int(time_s * 1e9), NS(x=(v_ego,))
    m.position = NS(x=(0.0, 100.0), y=(0.0, 0.0))
    m.leadsV3 = (NS(prob=0.1, x=(60.0,), y=(0.0,), v=(v_ego,), xStd=(2.0,), yStd=(0.6,), vStd=(1.5,)),)
    pose = log.LivePose.new_message(inputsOK=True, sensorsOK=True)
    pose.angularVelocityDevice.valid = True
    super().__init__(modelV2=m, carState=car.CarState.new_message(vEgo=v_ego, **car_state), livePose=pose)
    self.logMonoTime = {name: int(time_s * 1e9) for name in ("modelV2", "carState", "liveTracks", "livePose")}

  def all_checks(self):
    return True


def make_radar(monkeypatch, mode):
  class Params:
    def get_int(self, key):
      return {"EnableCornerRadar": 2, "EnableRadarTracks": 2, runtime.SLOW_OBJECT_PARAM: mode}.get(key, 0)

  monkeypatch.setattr(runtime, "Params", Params)
  cp = car.CarParams.new_message(brand="hyundai", flags=int(HyundaiFlags.CANFD), radarDelay=0.0)
  cp.extFlags = int(HyundaiExtFlags.CORNER_RADAR_OBJECTS_180)
  return runtime.DPathRadarD(cp)


def drive(radar, seconds=2.0, y=-1.6, **car_state):
  """A rider at the right edge of the lane: off the path, so that the controller takes no lead."""
  logged, states, v_ego, d = [], [], 37 * KPH, 35.0
  radar.slow_object_log = logged.append
  for i in range(int(seconds / DT)):
    points = [{"trackId": p.track_id, "radarSource": p.source, "dRel": p.d_rel, "yRel": p.y_rel, "vRel": p.v_rel, "vLead": p.v_object,
                   "measured": True, "trackState": 2} for p in rider(d, y)]
    radar.update(FakeSm(100.0 + i * DT, v_ego, **car_state), car.RadarData.new_message(points=points))
    states.append(radar.radar_state.to_dict())
    d += -13 * KPH * DT
  return logged, states


def without_slow_object(states):
  return [{key: value for key, value in state.items() if key != "slowObject"} for state in states]


def test_mode_1_publishes_and_logs_but_leaves_every_lead_alone(monkeypatch):
  off, on = make_radar(monkeypatch, 0), make_radar(monkeypatch, 1)
  assert off.slow_object is None and on.slow_object is not None
  off_logged, off_states = drive(off)
  logged, states = drive(on, stockSccAccel=-1.25, stockSccAccelValid=True)
  assert off_logged == [] and not off.radar_state.slowObject.status
  assert without_slow_object(states) == without_slow_object(off_states)
  assert not states[-1]["leadTwo"]["status"]
  slow = states[-1]["slowObject"]
  assert (slow["status"], slow["objectId"], slow["applied"], slow["knownLead"], slow["radarTrackId"]) == (True, 1, False, False, 59)
  assert slow["vLead"] == pytest.approx(24 * KPH)
  assert [(fields["kind"], fields["stock_accel"], fields["apply"]) for fields in logged] == [("start", -1.25, False)]


def test_an_object_the_controller_already_follows_is_not_added(monkeypatch):
  logged, states = drive(make_radar(monkeypatch, 2), y=-0.4)
  assert states[-1]["leadOne"]["radarTrackId"] == 59
  assert logged == [] and not states[-1]["leadTwo"]["status"] and not any("slowObject" in state for state in states)


def test_mode_2_adds_the_object_as_lead_two(monkeypatch):
  _, plain = drive(make_radar(monkeypatch, 1))
  _, states = drive(make_radar(monkeypatch, 2), stockSccAccel=-1.25)  # not valid: not logged
  applied = [state for state in states if state.get("slowObject", {}).get("applied")]
  assert applied and states[-1]["slowObject"]["applied"]
  for state in applied:
    two = state["leadTwo"]
    assert (two["status"], two["radar"], two["radarTrackId"], two["radarSource"], two["fcw"]) == (True, True, 59, "frontRadar", False)
    assert (two["dRel"], two["vLead"]) == (state["slowObject"]["dRel"], pytest.approx(24 * KPH))
  assert [state["leadOne"] for state in states] == [state["leadOne"] for state in plain]


def test_a_failing_detector_never_stops_the_radar(monkeypatch):
  plain, broken = make_radar(monkeypatch, 0), make_radar(monkeypatch, 2)

  def boom(*args, **kwargs):
    raise RuntimeError("boom")

  monkeypatch.setattr(broken.slow_object, "update", boom)
  _, plain_states = drive(plain)
  _, states = drive(broken)
  assert broken.slow_object is None and broken.radar_state_valid
  assert states == plain_states


def test_invalid_inputs_end_the_report(monkeypatch):
  radar = make_radar(monkeypatch, 2)
  logged, _ = drive(radar)
  sm = FakeSm(200.0, 37 * KPH)
  sm.all_checks = lambda: False
  radar.update(sm, car.RadarData.new_message(points=[]))
  assert [(fields["kind"], fields["reason"]) for fields in logged] == [("start", ""), ("end", "reset")]
  assert not radar.radar_state.slowObject.status and not radar.radar_state.leadTwo.status


def test_param_default_is_alert_only():
  source = (runtime.__file__.rsplit("/selfdrive/", 1)[0]) + "/common/params_keys.h"
  assert '{"SlowObjectAhead", {PERSISTENT, INT, "1"}}' in open(source).read()
