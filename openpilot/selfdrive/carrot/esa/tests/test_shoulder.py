import math

import pytest

from openpilot.common.constants import CV
from openpilot.selfdrive.carrot.esa.const import (
  BARRIER_CLEARANCE_M, CONFIRM_DIST_M, ENTRY_SPEED, MIN_WIDTH_M, NOISE_DIST_M, OBSTACLE_AFTER_M, WIDTH_NOISE_M)
from openpilot.selfdrive.carrot.esa.shoulder import (GRID_M, HALF_WIDTH_M, RoadGeometry, ShoulderMonitor, Track, entry_speed_for, lateral_target,
                                                     stop_distance)

V = 60 * CV.KPH_TO_MS


def road(width=2.8, line=1.8, **kwargs):
  widths = [width(x) for x in GRID_M] if callable(width) else [width] * len(GRID_M)
  values = {'valid': True, 'right_line': (line,) * len(GRID_M), 'edge': tuple(line + w for w in widths), 'line_prob': 0.9, 'line_std': 0.05, 'edge_std': 0.3}
  return RoadGeometry(**{**values, **kwargs})


class Drive:
  def __init__(self):
    self.m, self.now, self.odo = ShoulderMonitor(), 0.0, 0.0

  def run(self, metres, r=None, line_type=11, tracks=(), v=V, radar_ok=True, verified=True):
    s = None
    for _ in range(max(1, round(metres / (v * 0.05)))):
      self.now += 0.05
      self.odo += v * 0.05
      objects = tuple(Track(x - self.odo, y, speed, i) for i, (x, y, speed) in enumerate(tracks))
      s = self.m.update(r or road(), line_type, objects, radar_ok=radar_ok, verified_clear=verified, v_ego=v, now=self.now, odo=self.odo, moved=v * 0.05)
    return s


def test_stopping_distance_and_its_inverse():
  assert 85 < stop_distance(ENTRY_SPEED) < 95
  for length in (10, 40, 80):
    assert stop_distance(entry_speed_for(length)) == pytest.approx(length)
  assert entry_speed_for(200) == ENTRY_SPEED
  assert entry_speed_for(4) == 0


def test_shape_qualifies_only_after_a_confirmed_distance():
  d = Drive()
  assert d.run(CONFIRM_DIST_M - 5).reason == 'confirming'
  s = d.run(10)
  assert s.shape_ok and s.free_from == 0 and s.free_length > stop_distance(V)


@pytest.mark.parametrize("r,line_type,reason", [
  (road(MIN_WIDTH_M - 0.3), 11, 'narrow'),
  (road(lambda x: 2.8 if x < 50 else 2.3), 11, 'narrow'),            # narrows ahead, inside the stop length
  (road(3.6), 11, 'tooWide'),                                         # an exit lane or a striped gore
  (road(lambda x: 2.6 if x < 50 else 3.4), 11, 'widthChange'),
  (road(edge_std=0.7), 11, 'edgeUnknown'),
  (road(line_prob=0.4), 11, 'laneInfoLost'),
  (road(line_std=0.4), 11, 'laneInfoLost'),
  (road(), -1, 'laneInfoLost'),
  (road(), 10, 'notRightmost'),                                       # dashed: another lane or an exit
  (road(), 21, 'lineUnknown'),
  (road(far_line_prob=0.5), 11, 'notRightmost'),
  (road(curvature=0.004), 11, 'curve'),
  (road(lambda x: math.nan if x > 50 else 2.8), 11, 'edgeUnknown'),
  (RoadGeometry(), 11, 'edgeUnknown'),
])
def test_everything_else_is_refused(r, line_type, reason):
  d = Drive()
  d.run(100)
  s = d.run(1, r, line_type)
  assert s.reason == reason and not s.shape_ok
  assert d.run(CONFIRM_DIST_M - 10).reason == 'confirming', "one bad frame restarts the confirmation"


def test_target_is_the_centre_unless_the_barrier_is_too_close():
  offset, clearance = lateral_target(3.4)
  assert offset == pytest.approx(1.7) and clearance > BARRIER_CLEARANCE_M
  offset, clearance = lateral_target(2.5)
  assert offset - HALF_WIDTH_M > 0, "the mirror stays right of the lane line"
  assert offset < 1.25 and clearance == pytest.approx(BARRIER_CLEARANCE_M)


def test_parked_car_splits_the_shoulder():
  d = Drive()
  d.run(100)
  parked = d.odo + 60
  assert d.run(5, tracks=[(parked, 3.2, 0.0)]).free_length == 0, "neither side fits a stop from 60 km/h"
  far = d.odo + 95
  slow = d.run(5, tracks=[(far, 3.2, 0.0)], v=8.0)
  assert slow.free_from == 0 and slow.free_length < 85, "a slow car may stop before it"


def test_passed_object_blocks_until_it_is_well_behind_even_if_the_radar_loses_it():
  d = Drive()
  d.run(100)
  parked = d.odo + 40
  d.run(10, tracks=[(parked, 3.2, 0.0)])
  for metres in (30, OBSTACLE_AFTER_M - 5):            # beside it and just past it, no radar point any more
    s = d.run(metres)
    assert s.free_from > 0 or s.free_length == 0
  s = d.run(10)
  assert s.free_from == 0 and s.shape_ok


def test_guardrail_points_on_the_edge_and_cars_in_our_lane_are_not_obstacles():
  d = Drive()
  d.run(100)
  s = d.run(1, tracks=[(d.odo + x, 4.6, 0.0) for x in range(10, 90, 5)] + [(d.odo + 40, 0.0, V)])
  assert not s.obstacles


def test_moving_vehicle_on_the_shoulder_blocks():
  d = Drive()
  d.run(100)
  s = d.run(1, tracks=[(d.odo + 20, 3.2, V)])
  assert s.obstacles[0][2] == pytest.approx(V) and s.free_length == 0


def test_radar_fault_and_missing_proof_leave_the_space_unverified():
  d = Drive()
  assert d.run(100).unverified is False
  assert d.run(1, radar_ok=False).unverified
  assert d.run(1, verified=False).unverified


def test_width_noise_holds_but_does_not_restart_the_confirmation():
  d = Drive()
  d.run(30)
  s = d.run(5, road(MIN_WIDTH_M - 0.1))
  assert s.reason == 'narrow', "never an entry below the minimum, not even for one frame"
  assert d.run(10).reason == 'confirming'
  assert d.run(12).shape_ok, "30 + 22 m beside a good shoulder"
  assert d.run(3, road(edge_std=0.55)).reason == 'edgeUnknown' and d.run(1).shape_ok
  # Longer, or more than noise: from the start again.
  for r, metres in ((road(MIN_WIDTH_M - 0.1), NOISE_DIST_M + 3), (road(MIN_WIDTH_M - WIDTH_NOISE_M - 0.05), 1), (road(3.8), 1), (road(edge_std=0.7), 1)):
    d.run(CONFIRM_DIST_M + 5)
    d.run(metres, r)
    assert d.run(CONFIRM_DIST_M - 10).reason == 'confirming'


def test_sign_post_behind_the_guardrail_is_taken_back_by_its_own_track_only():
  """Radar on real drives: 1-2.5 m beside the line from 70-99 m, 3.5-4.8 m (behind the 2.8 m edge) from 40 m on."""
  d = Drive()
  d.run(CONFIRM_DIST_M + 10)
  post = d.odo + 90
  s = d.run(30, tracks=[(post, 1.8 + 1.5, 0)])
  assert s.obstacles and s.free_length == 0
  s = d.run(5, tracks=[(post, 1.8 + 4.0, 0)])
  assert s.obstacles, "one or two samples are not enough"
  assert not d.run(15, tracks=[(post, 1.8 + 4.0, 0)]).obstacles
  # A parked car whose track is lost stays, whatever another track measures behind the guardrail at the same place.
  car = d.odo + 80
  d.run(30, tracks=[(car, 1.8 + 1.5, 0)])
  for _ in range(4):
    s = d.run(5, tracks=[(d.odo + 500, 0, 0), (car + 2, 1.8 + 4.0, 0)])   # id 1
    assert s.obstacles


def test_reused_track_id_is_another_object():
  d = Drive()
  d.run(CONFIRM_DIST_M + 10)
  car = d.odo + 60
  d.run(10, tracks=[(car, 1.8 + 1.5, 0)])
  assert d.run(20, tracks=[(car + 40, 1.8 + 4.5, 0)]).obstacles
