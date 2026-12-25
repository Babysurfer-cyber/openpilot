"""What counts as a vehicle or an object on a line of our lane, and how long."""
import math
from types import SimpleNamespace as NS

import pytest

import openpilot.selfdrive.carrot.radar.radard_dpath as runtime
from openpilot.cereal import car
from openpilot.selfdrive.carrot.radar_motion.line_object import HOLD_S, LineObjectDetector, LineSide
from openpilot.selfdrive.carrot.radar_motion.slow_object import FRONT, SCC, SlowPoint
from openpilot.selfdrive.carrot.tests.test_slow_object import FakeSm
from opendbc.car.hyundai.values import HyundaiExtFlags, HyundaiFlags

DT = 0.05
X = tuple(192.0 * (i / 32) ** 2 for i in range(33))
V = 15.0


def model(probs=(0.9, 0.9), edges=(-5.0, 5.0), stds=(0.4, 0.4), half=1.7, change="off", bend=0.0):
  def curve(y):
    return NS(x=X, y=tuple(y + bend * x * x / 2 for x in X))
  return NS(meta=NS(laneChangeState=change), laneLines=[curve(y) for y in (-3 * half, -half, half, 3 * half)],
            laneLineProbs=(0.5, *probs, 0.5), roadEdges=[curve(y) for y in edges], roadEdgeStds=stds)


def point(side, outside, d=25.0, moving=False, closing=None, source=FRONT, track=7):
  """A radar point `outside` metres beyond the right (side 1) or left (side -1) line."""
  v = 14.0 if moving else 0.0
  return SlowPoint(source, track, d, -side * (1.7 + outside), (v - V) if closing is None else -closing, v)


def see(points, seconds=0.5, detector=None, start=10.0, v_ego=V, blindspot=(False, False), **kw):
  detector = detector or LineObjectDetector()
  for i in range(round(seconds / DT)):
    left, right = detector.update(time_s=start + i * DT, v_ego=v_ego, points=points, model=model(**kw), blindspot=blindspot)
  return left, right


@pytest.mark.parametrize("side", (-1, 1))
@pytest.mark.parametrize("outside, on_line", ((-0.8, False), (-0.5, True), (0.0, True), (0.6, True), (0.9, False), (1.7, False)))
def test_a_standing_vehicle_counts_when_its_point_is_near_the_line(side, outside, on_line):
  sides = see([point(side, outside)])
  assert sides[(side + 1) // 2].status is on_line and not sides[(1 - side) // 2].status
  assert all(s.valid for s in sides)
  if on_line:
    seen = sides[(side + 1) // 2]
    assert not seen.moving and seen.d_rel == 25.0 and seen.outside == pytest.approx(outside)


def test_a_driving_vehicle_counts_when_it_rides_on_the_line():
  assert see([point(1, 0.6, d=12.0, moving=True)])[1].moving
  assert not see([point(1, 1.2, d=12.0, moving=True)])[1].status      # normal driving in the next lane
  assert not see([point(1, 0.6, d=20.0, moving=True, closing=1.0)])[1].status   # far and not closing
  assert see([point(1, 0.6, d=20.0, moving=True, closing=8.0)])[1].status
  assert not see([point(1, 0.6, d=40.0, moving=True, closing=14.0)])[1].status


def test_only_what_is_reached_within_three_seconds_counts():
  assert see([point(1, 0.4, d=44.0)])[1].status and not see([point(1, 0.4, d=46.0)])[1].status
  assert see([point(1, 0.4, d=59.0)], v_ego=30.0)[1].status and not see([point(1, 0.4, d=61.0)], v_ego=30.0)[1].status


def test_the_median_barrier_does_not_count():
  # The model's road edge right behind the point.
  assert not see([point(-1, 0.7)], edges=(-2.5, 5.0))[0].status
  # The edge unknown: one of a row of standing points.
  row = [point(-1, 0.7, d) for d in (8.0, 15.0, 25.0, 36.0)]
  assert not see(row)[0].status and not see(row, edges=(-2.5, 5.0), stds=(1.5, 0.4))[0].status
  # A single object with the edge far behind it, or anything on the line itself, does.
  assert see([point(-1, 0.7)])[0].status
  assert see([*row, point(-1, -0.2, 20.0)])[0].status and see([*row, point(-1, 0.1, 5.0)])[0].status
  assert see([point(-1, -0.2)], edges=(-1.8, 5.0))[0].status


def test_on_the_right_a_row_or_the_edge_is_no_excuse():
  assert see([point(1, 0.7)], edges=(-5.0, 2.5))[1].status            # the edge is drawn along a parked car
  assert see([point(1, 0.7, d) for d in (8.0, 15.0, 25.0)])[1].status   # parked in a row


def test_it_follows_the_bend_of_the_road():
  bent = 0.004 * (25.0 + 1.52) ** 2 / 2
  on_line = SlowPoint(FRONT, 7, 25.0, -(1.7 + 0.3 + bent), -V, 0.0)
  assert see([on_line], bend=0.004)[1].status and not see([on_line])[1].status


def test_one_frame_is_not_enough_and_it_is_held_after_passing():
  detector = LineObjectDetector()
  assert not see([point(1, 0.3)], 0.3, detector)[1].status
  assert see([point(1, 0.3)], 0.1, detector, 10.3)[1].status
  assert see([], HOLD_S - 0.1, detector, 10.4)[1].status
  assert see([], 0.2, detector, 10.4 + HOLD_S - 0.1)[1] == LineSide(True)


def test_a_vehicle_beside_the_car_is_held_while_the_blind_spot_reports_it():
  detector = LineObjectDetector()
  assert see([point(1, 0.3, 4.0, moving=True)], 0.5, detector)[1].status
  assert see([], 8.0, detector, 10.5, blindspot=(False, True))[1].status
  assert not see([], HOLD_S + 0.1, detector, 18.5, blindspot=(True, False))[1].status
  standing = LineObjectDetector()
  assert see([point(1, 0.3)], 0.5, standing)[1].status
  assert not see([], 4.0, standing, 10.5, blindspot=(False, True))[1].status


def test_a_line_that_is_not_seen_is_not_valid():
  detector = LineObjectDetector()
  assert all(s.valid for s in see([], 0.5, detector))
  assert see([], 0.4, detector, 10.5, probs=(0.9, 0.3))[1].valid       # a short gap
  left, right = see([], 0.3, detector, 10.9, probs=(0.9, 0.3))
  assert left.valid and not right.valid
  assert see([], change="laneChangeStarting") == (LineSide(), LineSide())
  assert see([], probs=(math.nan, 0.9))[0] == LineSide()


def test_strange_geometry_and_the_stock_scc_point_are_ignored():
  assert not any(s.status for s in see([point(1, 0.3, source=SCC)]))
  assert not any(s.status for s in see([point(1, 0.3)], half=1.1))
  assert see([point(1, 0.3, source="corner180")])[1].status


def test_a_gap_in_time_starts_over():
  detector = LineObjectDetector()
  assert see([point(1, 0.3)], 0.5, detector)[1].status
  assert not see([], 0.05, detector, 12.0)[1].status


def make_radar(monkeypatch, settings):
  class Params:
    def get_int(self, key):
      return {"EnableCornerRadar": 2, "EnableRadarTracks": 2, **settings}.get(key, 0)
  monkeypatch.setattr(runtime, "Params", Params)
  cp = car.CarParams.new_message(brand="hyundai", flags=int(HyundaiFlags.CANFD), radarDelay=0.0)
  cp.extFlags = int(HyundaiExtFlags.CORNER_RADAR_OBJECTS_180)
  return runtime.DPathRadarD(cp)


def drive(radar, seconds=1.0, start=100.0):
  points = [{"trackId": 9, "radarSource": "frontRadar", "dRel": 25.0, "yRel": -2.0, "vRel": -V, "vLead": 0.0, "measured": True, "trackState": 2}]
  states = []
  for i in range(round(seconds / DT)):
    radar.update(FakeSm(start + i * DT, V), car.RadarData.new_message(points=points))
    states.append(radar.radar_state.to_dict())
  return states


def without_lines(states):
  return [{k: v for k, v in state.items() if not k.startswith("lineObject")} for state in states]


def test_the_radar_process_runs_it_only_with_the_setting(monkeypatch):
  settings = {}
  radar = make_radar(monkeypatch, settings)
  off = drive(radar)
  assert not any(radar.radar_state.lineObjectRight.to_dict().values()) and not radar.radar_state.lineObjectLeft.valid
  settings[runtime.CENTERING_PARAM] = 100          # read while driving, about once a second
  on = drive(radar, 2.0, 101.0)
  right, left = radar.radar_state.lineObjectRight, radar.radar_state.lineObjectLeft
  assert (right.valid, right.status, right.moving, right.dRel, left.valid, left.status) == (True, True, False, 25.0, True, False)
  settings[runtime.CENTERING_PARAM] = 0
  drive(radar, 1.5, 103.0)
  assert not radar.radar_state.lineObjectRight.valid
  # Nothing else in the message changes.
  assert without_lines(off) == without_lines(drive(make_radar(monkeypatch, {runtime.CENTERING_PARAM: 100})))
  assert len(on) == 40


def test_a_failing_detector_leaves_the_radar_running_and_the_lines_invalid(monkeypatch):
  radar = make_radar(monkeypatch, {runtime.CENTERING_PARAM: 100})
  drive(radar)
  assert radar.radar_state.lineObjectRight.status
  monkeypatch.setattr(radar.line_object, "update", lambda **_: 1 / 0)
  drive(radar, 1.5, 101.0)
  assert radar.radar_state_valid and radar.line_object_failed
  assert not radar.radar_state.lineObjectRight.valid and not radar.radar_state.lineObjectLeft.valid
