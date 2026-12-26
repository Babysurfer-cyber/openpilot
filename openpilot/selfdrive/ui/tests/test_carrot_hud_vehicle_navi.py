"""Port of ms-xy selfdrive/ui/tests/test_vehicle_navi_hud.cc (layout and ATC type logic).

The Qt carrot.cc source checks of that test are replaced by raylib renderer tests where the box is drawn.
"""
import pytest

from openpilot.selfdrive.ui.carrot_hud import vehicle_navi_hud as hud
from openpilot.selfdrive.ui.carrot_hud.vehicle_navi_hud import Icon, icon_for

SCALE = hud.ICON_SIZE / hud.IMAGE_SIZE
SLOT_CENTER = hud.ICON_SLOT_X + hud.ICON_SIZE / 2.0


def turn_arrow_left(turn):
  return hud.icon_x_for_turn(turn) + (hud.TURN_L_LEFT if turn == 1 else hud.TURN_R_LEFT) * SCALE


def turn_arrow_right(turn):
  return hud.icon_x_for_turn(turn) + (hud.TURN_L_RIGHT if turn == 1 else hud.TURN_R_RIGHT) * SCALE


def icon_arrow_center(icon):
  return hud.icon_x(icon) + (hud.arrow_left(icon) + hud.arrow_right(icon)) / 2.0 * SCALE


def test_icon_selection():
  # turn / prepare -> turn arrow, "atc left/right" -> lane change arrow (waiting or executing alike).
  assert icon_for(1, "turn left prepare") == Icon.TURN_L
  assert icon_for(1, "atc left") == Icon.LANE_CHANGE_L
  assert icon_for(1, "turn left") == Icon.TURN_L
  assert icon_for(2, "turn right prepare") == Icon.TURN_R
  assert icon_for(2, "atc right") == Icon.LANE_CHANGE_R
  assert icon_for(2, "turn right") == Icon.TURN_R
  # Canceled keeps the lane change side (drawn at 35 %).
  assert icon_for(1, "atc left canceled") == Icon.LANE_CHANGE_L and hud.atc_canceled("atc left canceled")
  assert icon_for(2, " ATC Right Canceled ") == Icon.LANE_CHANGE_R and hud.atc_canceled(" ATC Right Canceled ")
  assert not hud.atc_canceled("atc right") and not hud.atc_canceled("turn left prepare")
  # Unknown types, other maneuvers and a side that disagrees with xTurnInfo: the turn arrow of xTurnInfo.
  for t in ("", "none", "fork left", "atc left prepare", "atc leftish", "straight"):
    assert icon_for(1, t) == Icon.TURN_L
    assert icon_for(2, t) == Icon.TURN_R
  assert icon_for(1, "atc right") == Icon.TURN_L and icon_for(2, "atc left") == Icon.TURN_R
  assert icon_for(1, "turn right") == Icon.TURN_L and icon_for(2, "turn left") == Icon.TURN_R
  # A highway exit/fork (xTurnInfo 3/4) always shows the lane change arrow of its side.
  for t in ("fork left prepare", "fork left", "fork left canceled", "", "none", "fork right", "turn left"):
    assert icon_for(3, t) == Icon.LANE_CHANGE_L
  for t in ("fork right prepare", "fork right", " FORK RIGHT CANCELED ", "", "none", "fork left", "turn right"):
    assert icon_for(4, t) == Icon.LANE_CHANGE_R
  assert hud.atc_canceled("fork right canceled") and not hud.atc_canceled("fork right")
  # A roundabout ahead (xTurnInfo 5) has one image, whatever the ATC type.
  for t in ("straight prepare", "straight", "", "none", "atc right", "turn right"):
    assert icon_for(5, t) == Icon.ROUNDABOUT
  # The box draws turns, forks and roundabouts only.
  assert all(hud.drawn_turn(turn) for turn in (1, 2, 3, 4, 5))
  assert not any(hud.drawn_turn(turn) for turn in (-1, 0, 6, 7, 8))
  assert hud.icon_name(Icon.TURN_L) == "ic_turn_l" and hud.icon_name(Icon.TURN_R) == "ic_turn_r"
  assert hud.icon_name(Icon.LANE_CHANGE_L) == "ic_lane_change_l"
  assert hud.icon_name(Icon.LANE_CHANGE_R) == "ic_lane_change_r"
  assert hud.icon_name(Icon.ROUNDABOUT) == "ic_roundabout"


def test_normalized_atc_type_is_ascii_c_locale():
  assert hud.normalized_atc_type("\t ATC Left \r\n") == "atc left"
  assert hud.normalized_atc_type("ÀTC") == "Àtc"  # only ASCII letters change, as C tolower in the C locale


def test_atc_intent_blink():
  for t in ("atc left", "turn left", " ATC LEFT "):
    assert hud.atc_intent_active(1, t) and not hud.atc_intent_active(2, t)
  for t in ("atc right", "turn right", " TURN RIGHT "):
    assert hud.atc_intent_active(2, t) and not hud.atc_intent_active(1, t)
  for t in ("", "none", "turn left prepare", "turn right prepare", "atc left canceled", "atc right canceled",
            "turn left canceled", "turn right canceled", "fork left", "straight"):
    assert not hud.atc_intent_active(1, t) and not hud.atc_intent_active(2, t)
  assert not hud.atc_intent_active(0, "atc left")
  # A fork flashes only while its own ATC is active (inside the window, not canceled).
  assert hud.atc_intent_active(3, "fork left") and hud.atc_intent_active(4, " Fork Right ")
  for t in ("", "none", "fork left prepare", "fork right prepare", "fork left canceled", "fork right canceled",
            "atc left", "atc right", "turn left", "turn right", "straight"):
    assert not hud.atc_intent_active(3, t) and not hud.atc_intent_active(4, t)
  assert not hud.atc_intent_active(3, "fork right") and not hud.atc_intent_active(4, "fork left")
  assert not hud.atc_intent_active(1, "fork left") and not hud.atc_intent_active(2, "fork right")
  # A roundabout ahead has no signal of its own: it never flashes.
  for t in ("straight", "straight prepare", "turn right", "atc right", "turn left", "atc left"):
    assert not hud.atc_intent_active(5, t)


def test_lane_change_icons_centered():
  for icon in Icon:
    # Every icon's visible arrow on the slot center (within rounding), inside the slot, clear of the text.
    assert abs(icon_arrow_center(icon) - SLOT_CENTER) <= 0.5
    left = hud.icon_x(icon) + hud.arrow_left(icon) * SCALE
    right = hud.icon_x(icon) + hud.arrow_right(icon) * SCALE
    assert left >= hud.ICON_SLOT_X and right <= hud.ICON_SLOT_X + hud.ICON_SIZE
    assert hud.TEXT_X - right >= (30.0 if icon == Icon.ROUNDABOUT else 40.0)
  # Glow (alpha >= 1, right edge exclusive): lane_change_l 142-254, lane_change_r 14-126 of 268.
  assert hud.icon_x(Icon.LANE_CHANGE_L) + 142.0 * SCALE >= hud.BOX_X + 16
  assert hud.icon_x(Icon.LANE_CHANGE_L) + 254.0 * SCALE <= hud.TEXT_X - 40
  assert hud.icon_x(Icon.LANE_CHANGE_R) + 14.0 * SCALE >= hud.BOX_X + 16
  assert hud.icon_x(Icon.LANE_CHANGE_R) + 126.0 * SCALE <= hud.TEXT_X - 40
  # Switching between the turn and the lane change arrow of a side does not move the visible arrow.
  assert hud.icon_x(Icon.LANE_CHANGE_L) == hud.icon_x(Icon.TURN_L)
  assert hud.icon_x(Icon.LANE_CHANGE_R) == hud.icon_x(Icon.TURN_R)
  assert hud.icon_x(Icon.TURN_L) == 5 and hud.icon_x(Icon.TURN_R) == 67
  # All four share one axis (left vs right within 1 px).
  assert abs(icon_arrow_center(Icon.LANE_CHANGE_L) - icon_arrow_center(Icon.LANE_CHANGE_R)) <= 1.0
  # The CarrotNavi HUD's +-60 px at 256 px is reproduced by the lane change arrows' measured centers too.
  assert abs(hud.arrow_offset(Icon.LANE_CHANGE_L) * 256.0 / hud.ICON_SIZE - 60.0) < 3.0
  assert abs(hud.arrow_offset(Icon.LANE_CHANGE_R) * 256.0 / hud.ICON_SIZE + 60.0) < 3.0


def test_atc_turn_done():
  # A turn carrot_serv ended has no screen guidance left; only the current turn item of the same side is ended.
  assert hud.atc_turn_done(1, "turn left done") and hud.atc_turn_done(2, "turn right done")
  assert hud.atc_turn_done(1, " Turn Left Done ") and hud.atc_turn_done(2, "TURN RIGHT DONE")
  assert not hud.atc_turn_done(2, "turn left done") and not hud.atc_turn_done(1, "turn right done")
  for turn in (0, 3, 4, 5, 6, 7, 8, -1):
    assert not hud.atc_turn_done(turn, "turn left done") and not hud.atc_turn_done(turn, "turn right done")
  for t in ("turn left", "atc left", "turn left prepare", "atc left canceled", "fork left", "none", "",
            "turn left done canceled", "turn left doneX", "done"):
    assert not hud.atc_turn_done(1, t)
  for t in ("turn right", "atc right", "turn right prepare", "fork right done", "fork right"):
    assert not hud.atc_turn_done(2, t) and not hud.atc_turn_done(4, t)
  # An ended turn is not an active intent (no blinking) either.
  assert not hud.atc_intent_active(1, "turn left done") and not hud.atc_intent_active(2, "turn right done")


def test_turn_arrow_placement_and_box():
  # The distance text keeps its original place (box x + 16 + icon 128 + 12), for every distance.
  assert hud.TEXT_X == hud.BOX_X + 16 + hud.ICON_SIZE + 12
  assert hud.ICON_SLOT_X == hud.BOX_X + 16
  for turn in (1, 2):
    center = (turn_arrow_left(turn) + turn_arrow_right(turn)) / 2.0
    assert abs(center - SLOT_CENTER) <= 0.5
    assert turn_arrow_left(turn) >= hud.ICON_SLOT_X and turn_arrow_right(turn) <= hud.ICON_SLOT_X + hud.ICON_SIZE
    assert hud.TEXT_X - turn_arrow_right(turn) >= 40.0
    # Every non-transparent pixel, glow included (turn_l 147-254, turn_r 13-125 of 268), stays inside the box.
    glow_left = hud.icon_x_for_turn(turn) + (147.0 if turn == 1 else 13.0) * SCALE
    glow_right = hud.icon_x_for_turn(turn) + (254.0 if turn == 1 else 125.0) * SCALE
    assert glow_left >= hud.BOX_X + 16 and glow_right <= hud.TEXT_X - 40
  # Changing direction moves only the image, so the visible arrow stays in the same place.
  assert abs((turn_arrow_left(1) + turn_arrow_right(1)) - (turn_arrow_left(2) + turn_arrow_right(2))) <= 1.0
  assert abs((hud.TEXT_X - turn_arrow_right(1)) - (hud.TEXT_X - turn_arrow_right(2))) <= 2.0
  assert hud.icon_x_for_turn(1) < hud.ICON_SLOT_X < hud.icon_x_for_turn(2)
  # The CarrotNavi HUD's 256 px icons move by -60 (left) and +60 (right): the measured offsets reproduce it.
  assert abs(hud.arrow_offset_for_turn(1) * 256.0 / hud.ICON_SIZE - 60.0) < 3.0
  assert abs(hud.arrow_offset_for_turn(2) * 256.0 / hud.ICON_SIZE + 60.0) < 3.0
  # Fixed box: the position below the SafeGuiding route bar (24 + 80 + 12), with or without the bar.
  assert hud.BOX_Y == hud.SAFE_BAR_Y + hud.SAFE_BAR_H + hud.SAFE_BAR_GAP
  assert (hud.BOX_X, hud.BOX_Y, hud.BOX_W, hud.BOX_H, hud.ICON_SIZE) == (20, 116, 330, 150, 128)


@pytest.mark.parametrize("fields,sections", [
  ((1, 1000.0, 3, 1500.0), [(0, 1000, 1), (1000, 500, 3)]),
  ((1, 4000.0, 0, 0.0), [(0, 2000, 1)]),  # the received horizon is longer than the bar
  ((1, 2300.0, 3, 2800.0), [(0, 2000, 1)]),
  ((2, 803.0, 1, 4000.0), [(0, 805, 2), (805, 1195, 1)]),  # 5 m steps, clipped to the bar
  ((3, 1.0, 2, 300.0), [(0, 300, 2)]),  # the rest of the first section is less than a step
  ((0, 500.0, 3, 900.0), [(500, 400, 3)]),  # unknown at the car, known ahead
  ((1, 700.0, 0, 900.0), [(0, 700, 1)]),
  ((0, 0.0, 0, 0.0), []),
  ((7, 500.0, 0, 0.0), []),
])
def test_traffic_sections_are_known_road_only(fields, sections):
  assert hud.traffic_sections(*fields) == sections
