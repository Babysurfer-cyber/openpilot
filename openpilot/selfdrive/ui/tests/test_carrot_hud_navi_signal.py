"""Port of ms-xy selfdrive/ui/tests/test_navi_signal_hud_standalone.cc."""
import pytest

from openpilot.selfdrive.ui.carrot_hud.navi_signal_hud import FRESH_NS, Lamp, Shade, four_lights, visible

NOW = 10_000_000_000


def L(direction, state, remaining_valid, remaining_seconds, group_index, signal_index):
  return Lamp(direction, state, remaining_valid, remaining_seconds, group_index, signal_index)


def strip_of(lamps):
  return four_lights(True, True, NOW, NOW, lamps)


def test_freshness_and_connection():
  lamps = [L("STRAIGHT", "GREEN", True, 12, 0, 0)]
  strip = four_lights(True, True, NOW, NOW - 100_000_000, lamps)
  assert strip.valid and strip.straight and not strip.left and not strip.red and not strip.amber
  assert strip.remaining_valid and strip.remaining_seconds == 12
  assert not four_lights(False, True, NOW, NOW - 100_000_000, lamps).valid
  assert not four_lights(True, False, NOW, NOW - 100_000_000, lamps).valid
  assert not four_lights(True, True, NOW, NOW - 3_000_000_000, lamps).valid
  assert not four_lights(True, True, NOW, NOW + 1, lamps).valid
  assert four_lights(True, True, NOW, NOW - FRESH_NS, lamps).valid
  assert not four_lights(True, True, NOW, NOW - FRESH_NS - 1, lamps).valid
  assert not visible(True, True, NOW, 0, lamps)
  assert not visible(True, True, NOW, NOW, [])
  assert not visible(True, True, NOW, NOW, [L("STRAIGHT", "RED", False, 0, 0, i) for i in range(5)])


def test_single_lamps():
  strip = strip_of([L("STRAIGHT", "RED", True, 25, 0, 0)])
  assert strip.valid and strip.red and not strip.straight and strip.countdown_shade == Shade.red
  strip = strip_of([L("STRAIGHT", "YELLOW", True, 2, 0, 0)])
  assert strip.valid and strip.amber and not strip.red and not strip.remaining_valid
  strip = strip_of([L("LEFT", "GREEN_BLINK", True, 15, 0, 1)])
  assert strip.valid and strip.left and strip.left_blink and not strip.straight and not strip.remaining_valid


def test_straight_and_left_countdowns():
  # Simultaneous straight + left may have different expiry seconds.
  lamps = [L("STRAIGHT", "RED", True, 25, 0, 0), L("LEFT", "GREEN", True, 15, 0, 1)]
  strip = strip_of(lamps)
  assert strip.valid and strip.red and strip.left and strip.remaining_valid
  assert strip.remaining_seconds == 15 and strip.countdown_shade == Shade.green

  lamps[1].remaining_seconds = 25
  strip = strip_of(lamps)
  assert strip.valid and strip.remaining_valid and strip.remaining_seconds == 25
  assert strip.countdown_shade == Shade.green

  lamps[1].remaining_valid = False
  assert not strip_of(lamps).remaining_valid
  lamps[1].remaining_valid = True

  # A lower-priority missing countdown must not hide the selected green one.
  lamps[0].remaining_valid = False
  strip = strip_of(lamps)
  assert strip.remaining_valid and strip.remaining_seconds == 25
  lamps[0].remaining_valid = True

  # Select by state before testing the six-second threshold. No red fallback.
  lamps[1].remaining_seconds = 4
  strip = strip_of(lamps)
  assert strip.valid and strip.red and strip.left and not strip.remaining_valid

  strip = strip_of([L("STRAIGHT", "GREEN", True, 20, 0, 0), L("LEFT", "RED", True, 30, 0, 1)])
  assert strip.valid and strip.red and strip.straight and not strip.left
  assert strip.remaining_valid and strip.remaining_seconds == 20 and strip.countdown_shade == Shade.green

  strip = strip_of([L("STRAIGHT", "RED", True, 25, 0, 0), L("LEFT", "YELLOW", True, 8, 0, 1)])
  assert strip.valid and strip.red and strip.amber and not strip.straight and not strip.left
  assert strip.remaining_valid and strip.remaining_seconds == 8 and strip.countdown_shade == Shade.yellow


def test_equal_priority_uses_wire_order():
  lamps = [L("LEFT", "GREEN", True, 20, 0, 9), L("STRAIGHT", "GREEN", True, 8, 0, 0)]
  strip = strip_of(lamps)
  assert strip.valid and strip.straight and strip.left and strip.remaining_valid and strip.remaining_seconds == 20
  lamps[0], lamps[1] = lamps[1], lamps[0]
  strip = strip_of(lamps)
  assert strip.remaining_valid and strip.remaining_seconds == 8
  lamps[0].remaining_valid = False
  assert not strip_of(lamps).remaining_valid
  lamps[0].remaining_valid = True
  lamps[0].remaining_seconds = 5
  assert not strip_of(lamps).remaining_valid


def test_blinks_do_not_rank():
  lamps = [L("STRAIGHT", "RED", True, 25, 0, 0), L("LEFT", "GREEN_BLINK", True, 15, 0, 1)]
  strip = strip_of(lamps)
  assert strip.valid and strip.red and strip.left and strip.left_blink
  assert strip.remaining_valid and strip.remaining_seconds == 25 and strip.countdown_shade == Shade.red
  lamps[0].state = "RED_BLINK"
  strip = strip_of(lamps)
  assert strip.valid and strip.red and strip.red_blink and strip.left and strip.left_blink and not strip.remaining_valid


@pytest.mark.parametrize("seconds", [0, 5, 6, 600])
def test_minimum_countdown(seconds):
  strip = strip_of([L("STRAIGHT", "RED", True, seconds, 0, 0)])
  assert strip.valid and strip.red
  assert strip.remaining_valid == (seconds >= 6)
  if strip.remaining_valid:
    assert strip.remaining_seconds == seconds and strip.countdown_shade == Shade.red


def test_all_steady_combinations():
  states = ["RED", "YELLOW", "GREEN"]
  shades = [Shade.red, Shade.yellow, Shade.green]
  for straight in range(3):
    for left in range(3):
      strip = strip_of([L("STRAIGHT", states[straight], True, 12, 0, 0), L("LEFT", states[left], True, 18, 0, 1)])
      assert strip.valid and strip.remaining_valid
      assert strip.red == (straight == 0 or left == 0)
      assert strip.amber == (straight == 1 or left == 1)
      assert strip.straight == (straight == 2)
      assert strip.left == (left == 2)
      assert not (strip.red_blink or strip.amber_blink or strip.straight_blink or strip.left_blink)
      assert strip.remaining_seconds == (12 if straight >= left else 18)
      assert strip.countdown_shade == shades[straight if straight >= left else left]


def test_right_and_u_turn_countdowns_without_lamps():
  lamps = [L("STRAIGHT", "RED", True, 25, 0, 0), L("RIGHT", "GREEN", True, 15, 0, 1)]
  strip = strip_of(lamps)
  assert strip.valid and strip.red and not strip.left and not strip.straight and not strip.amber
  assert strip.remaining_valid and strip.remaining_seconds == 15 and strip.countdown_shade == Shade.green
  lamps[1].state = "YELLOW"
  lamps[1].remaining_seconds = 8
  strip = strip_of(lamps)
  assert strip.red and not strip.amber and strip.remaining_valid and strip.remaining_seconds == 8
  assert strip.countdown_shade == Shade.yellow

  lamps[1].direction = "U_TURN"
  strip = strip_of(lamps)
  assert strip.remaining_valid and strip.remaining_seconds == 25 and strip.countdown_shade == Shade.red
  lamps[1].state = "RED"
  lamps[1].remaining_seconds = 40
  strip = strip_of(lamps)
  assert strip.remaining_valid and strip.remaining_seconds == 25
  lamps[1].state = "GREEN"
  strip = strip_of(lamps)
  assert strip.red and not strip.left and not strip.straight and strip.remaining_valid and strip.remaining_seconds == 40
  lamps[1].remaining_seconds = 4
  assert not strip_of(lamps).remaining_valid


def test_rejects_merges_and_invalid_lamps():
  lamps = [L("STRAIGHT", "RED", True, 25, 0, 0), L("LEFT", "GREEN", True, 15, 0, 1)]
  # Must not merge signals from different junctions or the same approach twice.
  lamps[1].group_index = 1
  assert not strip_of(lamps).valid
  lamps[1].group_index = 0
  lamps[1].direction = "STRAIGHT"
  assert not strip_of(lamps).valid

  assert not strip_of([L("RIGHT", "GREEN", True, 10, 0, 0)]).valid
  assert not strip_of([L("STRAIGHT", "BLUE", True, 10, 0, 0)]).valid
  assert not strip_of([L("STRAIGHT", "RED", True, 700, 0, 0)]).valid
  assert not strip_of([L("STRAIGHT", "RED", True, 10, 8, 0)]).valid
  assert not strip_of([L("STRAIGHT", "RED", True, 10, 0, 12)]).valid

  strip = strip_of([L("STRAIGHT", "RED_BLINK", False, 0, 0, 0), L("LEFT", "GREEN", False, 0, 0, 1)])
  assert strip.valid and strip.red and strip.red_blink and strip.left and not strip.remaining_valid
