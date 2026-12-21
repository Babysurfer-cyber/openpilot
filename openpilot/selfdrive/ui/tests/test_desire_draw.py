"""ms-xy DesireDrawer port: the turn signal icon and the lane change steer prompt (display only)."""
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.carrot_hud import atc_icon
from openpilot.selfdrive.ui.onroad import desire_draw
from openpilot.selfdrive.ui.onroad.desire_draw import DIR_LEFT, DIR_RIGHT, LC_OFF, LC_PRE, LC_STARTING, Icon, desire_icons

ON = 0      # first frame of the 0.7 s pulse
ON_LATE = 5
OFF = 6     # first frame with the pulse off
OVT_STEER_LEFT, OVT_STEER_RIGHT = 4, 5


def meta(state=LC_OFF, direction=0, wait_reason=0, overtake=0):
  return SimpleNamespace(laneChangeState=state, laneChangeDirection=direction, laneChangeWaitReason=wait_reason,
                         autoOvertakeState=overtake)


def car(left_blinker=False, right_blinker=False, left_bsd=False, right_bsd=False):
  return SimpleNamespace(leftBlinker=left_blinker, rightBlinker=right_blinker, leftBlindspot=left_bsd,
                         rightBlindspot=right_bsd)


def names(icons):
  return [icon.name for icon in icons]


@pytest.mark.parametrize("now, phase, pulse", [
  (0.0, 0, True), (0.25, 5, True), (0.30, 6, False), (0.65, 13, False), (0.70, 0, True), (float("nan"), -1, False),
])
def test_blinker_phase_is_the_ms_xy_14_frame_counter(now, phase, pulse):
  assert atc_icon.blinker_phase(now) == phase
  assert atc_icon.blinker_pulse(now) is pulse


@pytest.mark.parametrize("direction, blinker, arrow, sign", [
  (DIR_LEFT, {"left_blinker": True}, "lane_change_l", -1),
  (DIR_RIGHT, {"right_blinker": True}, "lane_change_r", 1),
])
def test_pre_lane_change_shows_steer_and_sliding_arrow(direction, blinker, arrow, sign):
  icons = desire_icons(meta(LC_PRE, direction), car(**blinker), "", ON)
  assert icons == (Icon("steer"), Icon(arrow, sign * desire_draw.OFFSET_READY))
  # the arrow blinks, the steer prompt stays
  assert desire_icons(meta(LC_PRE, direction), car(**blinker), "", OFF) == (Icon("steer"),)


@pytest.mark.parametrize("phase, offset", [(0, 400), (1, 420), (ON_LATE, 500)])
def test_lane_change_starting_slides_the_arrow_from_400_to_500(phase, offset):
  assert desire_icons(meta(LC_STARTING, DIR_RIGHT), car(right_blinker=True), "", phase) == (Icon("lane_change_r", offset),)
  assert desire_icons(meta(LC_STARTING, DIR_LEFT), car(left_blinker=True), "", phase) == (Icon("lane_change_l", -offset),)


def test_lane_change_starting_draws_nothing_while_the_pulse_is_off():
  assert desire_icons(meta(LC_STARTING, DIR_LEFT), car(left_blinker=True), "", OFF) == ()


@pytest.mark.parametrize("car_state, wait_reason", [
  (car(left_blinker=True, left_bsd=True), 0),   # blind spot
  (car(left_blinker=True), 1),                  # BSD hold blocks the start
  (car(left_blinker=True, left_bsd=True), 3),   # unsafe wins over a torque wait reason
])
def test_unsafe_side_shows_inhibit_instead_of_steer(car_state, wait_reason):
  assert desire_icons(meta(LC_PRE, DIR_LEFT, wait_reason), car_state, "", ON) == (Icon("inhibit"),)
  assert desire_icons(meta(LC_PRE, DIR_LEFT, wait_reason), car_state, "", OFF) == (Icon("inhibit"),)


def test_blind_spot_on_the_other_side_does_not_inhibit():
  icons = desire_icons(meta(LC_PRE, DIR_LEFT), car(left_blinker=True, right_bsd=True), "", ON)
  assert names(icons) == ["steer", "lane_change_l"]


def test_wait_reason_one_only_inhibits_its_own_direction():
  icons = desire_icons(meta(LC_PRE, DIR_RIGHT, wait_reason=1), car(right_blinker=True), "", ON)
  assert icons == (Icon("inhibit"),)


@pytest.mark.parametrize("wait_reason", [2, 3, 4])
def test_torque_would_not_start_the_change_so_only_the_turn_signal_icon(wait_reason):
  icons = desire_icons(meta(LC_PRE, DIR_RIGHT, wait_reason), car(right_blinker=True), "", ON)
  assert icons == (Icon("blinker_r"),)
  assert desire_icons(meta(LC_PRE, DIR_RIGHT, wait_reason), car(right_blinker=True), "", OFF) == ()


def test_slide_needs_the_cars_own_turn_signal_of_that_side():
  # turn signal off (or the other side): no steer prompt, no slide
  assert desire_icons(meta(LC_PRE, DIR_LEFT), car(), "", ON) == ()
  assert desire_icons(meta(LC_STARTING, DIR_LEFT), car(right_blinker=True), "", ON) == (Icon("blinker_r"),)


@pytest.mark.parametrize("overtake, arrow, sign", [(OVT_STEER_LEFT, "lane_change_l", -1),
                                                   (OVT_STEER_RIGHT, "lane_change_r", 1)])
def test_auto_overtake_waiting_for_torque_draws_the_steer_prompt_without_a_turn_signal(overtake, arrow, sign):
  icons = desire_icons(meta(LC_OFF, 0, overtake=overtake), car(), "", ON)
  assert icons == (Icon("steer"), Icon(arrow, sign * 400))


def test_auto_overtake_prompt_respects_blind_spot():
  icons = desire_icons(meta(LC_OFF, 0, overtake=OVT_STEER_LEFT), car(left_bsd=True), "", ON)
  assert icons == (Icon("inhibit"),)


def test_running_lane_change_keeps_its_own_icon_over_the_overtake_prompt():
  icons = desire_icons(meta(LC_STARTING, DIR_RIGHT, overtake=OVT_STEER_LEFT), car(right_blinker=True), "", ON)
  assert icons == (Icon("lane_change_r", 400),)


@pytest.mark.parametrize("atc_type, expected", [
  ("fork left", ["blinker_l"]), ("turn left", ["blinker_l"]), ("atc left", ["blinker_l"]),
  ("fork right", ["blinker_r"]), ("turn right", ["blinker_r"]), ("atc right", ["blinker_r"]),
  ("turn left prepare", []), ("Turn Left", []), ("", []),
])
def test_atc_type_lights_the_turn_signal_icon_for_exact_strings_only(atc_type, expected):
  assert names(desire_icons(meta(), car(), atc_type, ON)) == expected
  assert desire_icons(meta(), car(), atc_type, OFF) == ()


def test_both_turn_signals_draw_right_then_left():
  assert names(desire_icons(meta(), car(left_blinker=True, right_blinker=True), "", ON)) == ["blinker_r", "blinker_l"]


def test_pending_lane_change_without_direction_falls_back_to_the_turn_signal_icon():
  assert desire_icons(meta(LC_PRE, 0), car(left_blinker=True), "", ON) == (Icon("blinker_l"),)


def test_invalid_clock_draws_nothing():
  assert desire_icons(meta(), car(left_blinker=True), "", -1) == ()


class FakeSM(dict):
  def __init__(self, alive=True, **messages):
    super().__init__(messages)
    self.alive = dict.fromkeys(("modelV2", "carrotMan", "carState"), alive)


def frame_sm(**kwargs):
  return FakeSM(modelV2=SimpleNamespace(meta=meta()), carState=car(left_blinker=True),
                carrotMan=SimpleNamespace(atcType=None), **kwargs)


def test_frame_icons_uses_the_shared_pulse_clock():
  assert desire_draw.frame_icons(frame_sm(), 0.0) == (Icon("blinker_l"),)
  assert desire_draw.frame_icons(frame_sm(), 0.30) == ()


@pytest.mark.parametrize("service", ["modelV2", "carrotMan", "carState"])
def test_frame_icons_requires_every_service_alive(service):
  sm = frame_sm()
  sm.alive[service] = False
  assert desire_draw.frame_icons(sm, 0.0) == ()


def test_frame_icons_never_raises_on_a_broken_message():
  sm = frame_sm()
  sm["modelV2"] = SimpleNamespace()
  assert desire_draw.frame_icons(sm, 0.0) == ()


def test_draw_centres_each_icon_on_the_rect_with_its_offset(monkeypatch):
  calls = []
  textures = {}

  def texture(path):
    textures[path] = SimpleNamespace(width=200, height=200, path=path)
    return textures[path]

  monkeypatch.setattr(desire_draw.gui_app, "texture", texture)
  monkeypatch.setattr(desire_draw.rl, "draw_texture_pro",
                      lambda tex, src, dst, origin, rot, tint: calls.append((tex.path, dst.x, dst.y, dst.width, dst.height)))
  icons = desire_draw.DesireIcons()
  icons.icons = (Icon("steer"), Icon("lane_change_r", 400))
  icons.draw(SimpleNamespace(x=30.0, y=30.0, width=2100.0, height=1020.0))
  cx, cy = 30 + 1050, 30 + 510
  assert calls == [
    ("images/lane_change_steer.png", cx - 200, cy - 200, 400, 400),
    ("images/lane_change_r.png", cx + 400 - 200, cy - 200, 400, 400),
  ]
  # textures are loaded once
  icons.draw(SimpleNamespace(x=30.0, y=30.0, width=2100.0, height=1020.0))
  assert len(textures) == 2
