"""Port of ms-xy selfdrive/ui/tests/test_route_progress.cc."""
import math

import pytest

from openpilot.selfdrive.ui.carrot_hud import route_progress as rp
from openpilot.selfdrive.ui.carrot_hud.route_progress import SafeFlow, Snapshot, calculate, safe_flow_update


def near(a, b):
  return abs(a - b) < 1e-6


NORMAL = calculate(True, True, True, False, True, True, 20000, 12600)
REROUTED = calculate(True, True, True, False, True, True, 25000, 18000)


def road(moved):
  return calculate(True, True, True, False, True, True, 2400, 2400 - moved)


def test_calculate():
  assert NORMAL.visible and NORMAL.total_m == 20000 and NORMAL.traveled_m == 7400
  assert abs(NORMAL.fraction - 0.37) < 0.0001
  # A re-route is a fresh snapshot rather than the old traveled-distance accumulator.
  assert REROUTED.visible and REROUTED.traveled_m == 7000
  assert abs(REROUTED.fraction - 0.28) < 0.0001
  assert not calculate(True, True, True, True, True, True, 20000, 12000).visible
  assert not calculate(True, False, True, False, True, True, 20000, 12000).visible
  assert not calculate(True, True, True, False, True, False, 20000, 12000).visible
  assert not calculate(False, True, True, False, True, True, 20000, 12000).visible
  assert not calculate(True, True, True, False, True, True, 20000, 21000).visible
  # CarrotNM can report total=6329m and remaining=6330m at route start: keep the HUD visible at 0% traveled.
  rounded_start = calculate(True, True, True, False, True, True, 6329, 6330)
  assert rounded_start.visible and rounded_start.remaining_m == 6329
  assert rounded_start.traveled_m == 0 and rounded_start.fraction == 0.0
  rounding_limit = calculate(True, True, True, False, True, True, 6329, 6334)
  assert rounding_limit.visible and rounding_limit.fraction == 0.0
  # Do not mask an actual route mismatch or loss of navigation validity.
  assert not calculate(True, True, True, False, True, True, 6329, 6335).visible
  assert not calculate(True, True, True, True, True, True, 6329, 6330).visible
  assert not calculate(True, True, True, False, True, True, 0, 0).visible
  assert calculate(True, True, True, False, True, True, 20000, 20000).fraction == 0.0
  assert not calculate(True, True, True, False, True, True, 2000001, 1000).visible


def test_safe_preview_fixed_scale():
  preview = rp.safe_preview(NORMAL, NORMAL.traveled_m)
  assert preview.visible and preview.total_m == 1000 and preview.remaining_m == 1000
  assert preview.traveled_m == 0 and preview.fraction == 0.0
  # Fixed distance lines sit at 10% and 20% of the 1 km bar.
  assert rp.SAFE_PREVIEW_MARKS_M == (100, 200)
  assert near(rp.SAFE_PREVIEW_MARKS_M[0] / preview.total_m, 0.1)
  assert near(rp.SAFE_PREVIEW_MARKS_M[1] / preview.total_m, 0.2)


@pytest.mark.parametrize("origin,start,length,exp_start,exp_length", [
  (7400, 7000, 300, 0, 0),        # behind
  (7400, 7300, 200, 0, 100),      # spans current position
  (7400, 7600, 400, 200, 400),    # wholly visible
  (7400, 8300, 300, 900, 100),    # spans 1km boundary
  (7400, 8400, 100, 0, 0),        # starts at boundary
  (7400, 8500, 100, 0, 0),        # entirely beyond boundary
  (7400, 7400, 1000, 0, 1000),    # exact horizon
  (7400, 7400, 0, 0, 0),          # invalid segment
  (7400, -1, 100, 0, 0),          # invalid segment
  (-1, 7400, 100, 0, 0),          # invalid origin
  (math.nan, 7400, 100, 0, 0),    # invalid origin
  # A fractional origin moves every boundary by the same sub-metre amount.
  (7412.5, 7600, 400, 187.5, 400),
  (7412.5, 8300, 300, 887.5, 112.5),
])
def test_clip_safe_segment(origin, start, length, exp_start, exp_length):
  s = rp.clip_safe_segment(origin, start, length)
  assert near(s.start_m, exp_start) and near(s.length_m, exp_length)


def test_short_route_preview():
  short_route = calculate(True, True, True, False, True, True, 2000, 450)
  short_preview = rp.safe_preview(short_route, short_route.traveled_m)
  assert short_preview.visible and short_preview.total_m == 1000 and short_preview.remaining_m == 450
  short_clip = rp.clip_safe_segment(short_route.traveled_m, 1900, 100)
  assert near(short_clip.start_m, 350) and near(short_clip.length_m, 100)
  assert not rp.safe_preview(short_route, 1999.5).visible  # under 1 m left
  assert rp.safe_preview(short_route, 1990).remaining_m == 10
  assert not rp.safe_preview(short_route, 2000).visible
  assert not rp.safe_preview(short_route, -1).visible
  assert not rp.safe_preview(short_route, math.nan).visible
  assert not rp.safe_preview(Snapshot(), 0).visible
  # The underlying destination-route snapshot is unchanged.
  assert NORMAL.total_m == 20000 and NORMAL.remaining_m == 12600 and NORMAL.traveled_m == 7400


def test_safe_flow_moves_with_v_ego():
  flow = SafeFlow()
  v = 20.0  # 72 km/h
  # First record: starts exactly at the reported position.
  assert near(safe_flow_update(flow, road(100), 10.0, 10.0, v), 100.0)
  # UI frames at 20 Hz between records move smoothly and monotonically.
  previous = 100.0
  for i in range(1, 21):
    now = 10.0 + 0.05 * i
    origin = safe_flow_update(flow, road(100), 10.0, now, v)
    assert previous < origin < previous + 1.5  # < 1.5 m per frame, no jump
    assert abs(origin - (100.0 + v * (now - 10.0))) < 0.5
    previous = origin
  # A record that agrees with the motion changes nothing visible.
  after = safe_flow_update(flow, road(120), 11.0, 11.05, v)
  assert previous < after < previous + 1.5
  previous = after
  # A record slightly behind the estimate: the bar never steps backwards.
  after = safe_flow_update(flow, road(115), 11.10, 11.10, v)
  assert after >= previous
  previous = after
  for i in range(1, 41):
    after = safe_flow_update(flow, road(115), 11.10, 11.10 + 0.05 * i, v)
    assert previous <= after < previous + 1.5
    previous = after
  # ...and converges back onto the record within a second or two.
  assert abs(after - (115.0 + v * 2.0)) < 3.0


def test_safe_flow_catches_up_gradually():
  v = 20.0
  lag = SafeFlow()
  safe_flow_update(lag, road(300), 20.0, 20.0, v)
  before = safe_flow_update(lag, road(300), 20.0, 20.5, v)   # ~310
  caught = safe_flow_update(lag, road(325), 20.55, 20.55, v)  # record 14 m ahead
  assert before < caught < before + 6.0
  for i in range(1, 21):
    caught = safe_flow_update(lag, road(325), 20.55, 20.55 + 0.05 * i, v)
  assert abs(caught - (325.0 + v * 1.0)) < 2.0


def test_safe_flow_stopped_invalid_speed_pause_and_end():
  v = 20.0
  stop = SafeFlow()
  safe_flow_update(stop, road(500), 30.0, 30.0, 0.0)
  assert near(safe_flow_update(stop, road(500), 30.0, 30.9, 0.0), 500.0)
  # Reversing or invalid speed is never used to move the bar.
  assert near(safe_flow_update(stop, road(500), 30.0, 30.95, -3.0), 500.0)
  assert near(safe_flow_update(stop, road(500), 30.0, 31.0, math.nan), 500.0)
  # Records pause: estimate at most 2 s ahead of the last record.
  pause = SafeFlow()
  safe_flow_update(pause, road(1000), 40.0, 40.0, v)
  paused = 1000.0
  for i in range(1, 101):
    paused = safe_flow_update(pause, road(1000), 40.0, 40.0 + 0.05 * i, v)
  assert paused < 1000.0 + v * rp.SAFE_FLOW_MAX_EXTRAPOLATION_S + v * rp.SAFE_FLOW_TAU_S + 1.0
  # Never past the end of the received road.
  end = SafeFlow()
  safe_flow_update(end, road(2390), 50.0, 50.0, v)
  for i in range(1, 21):
    assert safe_flow_update(end, road(2390), 50.0, 50.0 + 0.05 * i, v) <= 2400.0


def test_safe_flow_restarts():
  v = 20.0
  # A new road (new request) or a big correction starts afresh at the record.
  fresh = SafeFlow()
  safe_flow_update(fresh, road(900), 60.0, 60.0, v)
  safe_flow_update(fresh, road(900), 60.0, 60.5, v)
  new_road = calculate(True, True, True, False, True, True, 2150, 2150 - 15)
  assert near(safe_flow_update(fresh, new_road, 60.55, 60.55, v), 15.0)
  assert near(safe_flow_update(fresh, road(700), 60.6, 60.6, v), 700.0)    # different total again
  assert near(safe_flow_update(fresh, road(760), 60.65, 60.65, v), 760.0)  # 60 m jump > 30 m snap
  # After the bar was hidden for over a second, start from the record again.
  gap = SafeFlow()
  safe_flow_update(gap, road(100), 70.0, 70.0, v)
  assert near(safe_flow_update(gap, road(110), 71.5, 71.5, v), 110.0)
  # A clock that went backwards never moves the bar using a negative age.
  skew = SafeFlow()
  assert near(safe_flow_update(skew, road(200), 80.0, 79.0, v), 200.0)


def test_atc_route_maneuver():
  # Route guidance classification must not depend on ATC control mode (raw CarrotNavi SDK turn types).
  for turn_type in (12, 13, 101, 131, 14, 201):  # left, right, off-ramp, roundabout, U-turn, destination
    assert rp.atc_route_maneuver(turn_type)
  for turn_type in (51, 153, 249, -1, 999):  # notification, tollgates, invalid, unrecognized
    assert not rp.atc_route_maneuver(turn_type)


def test_atc_marker():
  # Current guidance 1000m ahead is at 8400m of the same 20000m route.
  atc = rp.atc_marker(NORMAL, True, True, 1000)
  assert atc.visible and abs(atc.fraction - 0.42) < 0.0001
  # Re-route must always use the new route progress, not cached coordinates.
  rerouted_atc = rp.atc_marker(REROUTED, True, True, 1000)
  assert rerouted_atc.visible and abs(rerouted_atc.fraction - 0.32) < 0.0001
  # Valid far maneuver at the very end of the route is still in-bounds.
  atc_at_end = rp.atc_marker(NORMAL, True, True, NORMAL.remaining_m)
  assert atc_at_end.visible and atc_at_end.fraction == 1.0
  rounded_start = calculate(True, True, True, False, True, True, 6329, 6330)
  assert not rp.atc_marker(Snapshot(), True, True, 1000).visible
  assert not rp.atc_marker(NORMAL, False, True, 1000).visible
  assert not rp.atc_marker(NORMAL, True, False, 1000).visible
  assert not rp.atc_marker(NORMAL, True, True, 0).visible
  assert not rp.atc_marker(NORMAL, True, True, -100).visible
  assert not rp.atc_marker(NORMAL, True, True, NORMAL.remaining_m + 1).visible
  assert not rp.atc_marker(NORMAL, True, True, 2000000).visible
  assert not rp.atc_marker(rounded_start, True, True, 0).visible
