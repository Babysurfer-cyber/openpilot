"""Port of ms-xy selfdrive/ui/tests/test_atc_icon_visibility.cc and test_atc_mode_background.cc.

test_atc_mode_background.cc also expected xTurnInfo 7/8 to blink, which the current ms-xy header and
test_atc_icon_visibility.cc reject (only 1-4 blink); that stale assertion failed in ms-xy too and is ported
as the header behaves.
"""
import math

import pytest

from openpilot.selfdrive.ui.carrot_hud import vehicle_navi_hud
from openpilot.selfdrive.ui.carrot_hud.atc_icon import (atc_display_icon_blink_active, atc_guide_icon_blink_active,
                                                       atc_guide_icon_in_range, atc_icon_display_distance,
                                                       atc_lane_blink, atc_maneuver_icon_visible,
                                                       atc_mode_background_yellow)

KPH = 1 / 3.6


def test_lane_blink_direction():
  for turn in (1, 2, 3, 4):
    for phase in (False, True):
      blink = atc_lane_blink(turn, True, phase)
      assert blink.direction == (1 if turn in (1, 3) else 2)
      assert blink.visible == phase
      assert atc_lane_blink(turn, False, phase).direction == 0
  for turn in (-1, 0, 5, 6, 7, 8):
    assert atc_lane_blink(turn, True, True).direction == 0


@pytest.mark.parametrize("speed_kph,distance_m", [
  (0, 50), (20, 50), (30, 50), (40, 114.285714), (50, 178.571429), (60, 242.857143),
  (70, 307.142857), (80, 371.428571), (90, 435.714286), (100, 500), (120, 500),
])
def test_display_distance_by_speed(speed_kph, distance_m):
  threshold = atc_icon_display_distance(speed_kph * KPH)
  assert abs(threshold - distance_m) < 0.001
  last_visible = int(math.floor(distance_m))
  assert not atc_guide_icon_in_range(last_visible + 1, threshold)
  assert atc_guide_icon_in_range(last_visible, threshold)


def test_display_distance_bounds_and_blink_limits():
  assert atc_icon_display_distance(30.0 * KPH) == 50.0
  assert atc_icon_display_distance(100.0 * KPH) == 500.0
  assert atc_icon_display_distance(30.1 * KPH) > 50.0
  assert atc_icon_display_distance(99.9 * KPH) < 500.0
  low_speed_range = atc_icon_display_distance(20.0 * KPH)
  high_speed_range = atc_icon_display_distance(110.0 * KPH)
  assert not atc_display_icon_blink_active(2, 51, low_speed_range, 160.0, True, False)
  assert atc_display_icon_blink_active(2, 50, low_speed_range, 160.0, True, False)
  assert atc_guide_icon_in_range(500, high_speed_range)
  assert not atc_display_icon_blink_active(2, 351, high_speed_range, 350.0, True, False)
  assert atc_display_icon_blink_active(2, 350, high_speed_range, 350.0, True, False)
  for bad in (-1.0, math.nan, math.inf):
    assert atc_icon_display_distance(bad) == 0.0
  assert not atc_display_icon_blink_active(2, 220, 350.0, 200.0, True, False)
  assert atc_display_icon_blink_active(2, 200, 350.0, 200.0, True, False)
  assert not atc_display_icon_blink_active(2, 180, 160.0, 350.0, True, False)
  assert atc_display_icon_blink_active(2, 160, 160.0, 350.0, True, False)
  assert not atc_display_icon_blink_active(2, 160, 160.0, 350.0, True, True)
  assert not atc_display_icon_blink_active(2, 160, 160.0, 350.0, False, False)


def test_next_maneuver_stays_visible_beyond_blink_limits():
  low_speed_range = atc_icon_display_distance(20.0 * KPH)
  for distance in (51, 160, 501, 2500):
    blinking = atc_display_icon_blink_active(2, distance, low_speed_range, 160.0, True, False)
    assert not blinking
    assert atc_maneuver_icon_visible(distance, blinking, False)
    assert atc_maneuver_icon_visible(distance, blinking, True)
  at_blink_start = atc_display_icon_blink_active(2, 50, low_speed_range, 160.0, True, False)
  assert at_blink_start
  assert not atc_maneuver_icon_visible(50, at_blink_start, False)
  assert atc_maneuver_icon_visible(50, at_blink_start, True)
  assert atc_maneuver_icon_visible(50, False, False)  # no request or canceled
  assert not atc_maneuver_icon_visible(0, False, True)
  assert not atc_maneuver_icon_visible(-1, False, True)


def test_shared_distance_predicate():
  for threshold in (160.0, 200.0, 230.0, 290.0, 350.0):
    d = int(threshold)
    assert not atc_guide_icon_in_range(d + 1, threshold)
    assert atc_guide_icon_in_range(d, threshold)
    assert atc_guide_icon_in_range(100, threshold)
  assert not atc_guide_icon_in_range(0, 160.0)
  assert not atc_guide_icon_in_range(-1, 160.0)
  for bad in (0.0, -10.0, math.nan, math.inf):
    assert not atc_guide_icon_in_range(30, bad)


def test_matching_intent_drives_icon_and_cluster():
  intents = ["turn left", "turn right", "fork left", "fork right"]
  for turn in (1, 2, 3, 4):
    request = vehicle_navi_hud.atc_intent_active(turn, intents[turn - 1])
    assert request
    assert not vehicle_navi_hud.atc_intent_active(turn, intents[turn % 4])
    assert not vehicle_navi_hud.atc_intent_active(turn, "")
    # A speed target without directional intent leaves the icon steady.
    idle = atc_display_icon_blink_active(turn, 100, 150, 100, vehicle_navi_hud.atc_intent_active(turn, ""), False)
    assert not idle and atc_maneuver_icon_visible(100, idle, False)
    assert atc_lane_blink(turn, idle, True).direction == 0
    active = atc_display_icon_blink_active(turn, 100, 150, 100, request, False)
    assert active
    for phase in (False, True):
      lane = atc_lane_blink(turn, active, atc_maneuver_icon_visible(100, active, phase))
      assert lane.direction == (1 if turn % 2 else 2) and lane.visible == phase
    assert not atc_display_icon_blink_active(turn, 100, 99, 150, request, False)
    assert not atc_display_icon_blink_active(turn, 100, 150, 99, request, False)
    assert not atc_display_icon_blink_active(turn, 100, 150, 150, request, True)
  assert vehicle_navi_hud.atc_intent_active(1, "atc left")
  assert vehicle_navi_hud.atc_intent_active(2, "atc right")
  assert not vehicle_navi_hud.atc_intent_active(1, "turn left done")
  assert not vehicle_navi_hud.atc_intent_active(2, "atc right canceled")


def test_guide_blink_only_for_drawn_maneuvers():
  for maneuver in (1, 2, 3, 4):
    assert atc_guide_icon_blink_active(maneuver, 100, 200.0, True, False)
    assert not atc_guide_icon_blink_active(maneuver, 100, 200.0, True, True)
    assert not atc_guide_icon_blink_active(maneuver, 100, 200.0, False, False)
    assert not atc_guide_icon_blink_active(maneuver, 201, 200.0, True, False)
  for maneuver in (-1, 5, 6, 7, 8):
    assert not atc_guide_icon_blink_active(maneuver, 100, 200.0, True, False)


def test_mode_background_steady_while_icon_blinks():
  blinking_icon = atc_guide_icon_blink_active(2, 140, 200.0, True, False)
  assert blinking_icon
  icon_not_blinking = atc_guide_icon_blink_active(2, 140, 200.0, False, False)
  assert not icon_not_blinking
  # The TBT icon still blinks, while both mode badges use the same steady ATC-enabled color.
  for frame in range(140):
    pulse = (frame % 14) < 6
    assert atc_maneuver_icon_visible(140, blinking_icon, pulse) == pulse
    assert atc_maneuver_icon_visible(140, icon_not_blinking, pulse)
    for enabled in (False, True):
      assert atc_mode_background_yellow(enabled) == enabled
  # Preserve the existing icon visibility window.
  for pulse in (False, True):
    blinking = atc_display_icon_blink_active(2, 180, 200.0, 350.0, True, False)
    assert blinking
    assert atc_maneuver_icon_visible(180, blinking, pulse) == pulse
    outside = atc_display_icon_blink_active(2, 180, 160.0, 350.0, True, False)
    assert not outside
    assert atc_maneuver_icon_visible(180, outside, pulse)
  # Canceled, outside-window, invalid-distance, invalid-guide and unrendered cases never blink.
  assert not atc_guide_icon_blink_active(2, 140, 200.0, True, True)
  assert not atc_guide_icon_blink_active(2, 201, 200.0, True, False)
  assert not atc_guide_icon_blink_active(2, 0, 200.0, True, False)
  assert not atc_guide_icon_blink_active(2, 140, 0.0, True, False)
  for maneuver in (5, 6, -1):
    assert not atc_guide_icon_blink_active(maneuver, 140, 200.0, True, False)
