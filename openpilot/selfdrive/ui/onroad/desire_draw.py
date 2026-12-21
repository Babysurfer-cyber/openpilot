"""ms-xy DesireDrawer (carrot.cc): the turn signal icon and the lane change steer prompt at the center of the view.

desire_icons() decides what to draw from one frame of messages (pure, testable); DesireIcons draws it. The phase is the
shared ms-xy 0.7 s pulse (6 of 14 frames on, atc_icon.blinker_phase). Display only.
"""
from dataclasses import dataclass

import pyray as rl

from openpilot.selfdrive.ui.carrot_hud import atc_icon, auto_overtake_hud
from openpilot.system.ui.lib.application import gui_app

ICON_SIZE = 400
OFFSET_READY = 400
OFFSET_MOVING = 500
PULSE_ON_FRAMES = atc_icon.BLINKER_PULSE_ON_FRAMES

# cereal LaneChangeState / LaneChangeDirection
LC_OFF, LC_PRE, LC_STARTING = 0, 1, 2
DIR_LEFT, DIR_RIGHT = 1, 2
# laneChangeWaitReason: 1 BSD (or its hold) blocks the start; 2-4 torque would not start the change.
WAIT_BSD = 1

TEXTURES = {"steer": "images/lane_change_steer.png", "inhibit": "images/lane_change_inhibit.png",
            "lane_change_l": "images/lane_change_l.png", "lane_change_r": "images/lane_change_r.png",
            "blinker_l": "images/blink_l.png", "blinker_r": "images/blink_r.png"}
ATC_LEFT = ("fork left", "turn left", "atc left")
ATC_RIGHT = ("fork right", "turn right", "atc right")


@dataclass(frozen=True)
class Icon:
  name: str
  dx: int = 0  # from the view center


def _raw(value) -> int:
  try:
    return int(value.raw) if hasattr(value, "raw") else int(value)
  except (TypeError, ValueError):
    return 0


def desire_icons(meta, car_state, atc_type: str, phase: int) -> tuple[Icon, ...]:
  if phase < 0:
    return ()
  on = phase < PULSE_ON_FRAMES
  state = _raw(meta.laneChangeState)
  direction = _raw(meta.laneChangeDirection)
  # AutoOvertake mode 2 waiting for the driver's torque: the FSM and the turn signal stay off until the approval,
  # but the steer prompt is drawn as for a pending lane change in that direction.
  overtake_steer = auto_overtake_hud.waiting_steer_direction(_raw(meta.autoOvertakeState), state)
  if overtake_steer != 0:
    state, direction = LC_PRE, overtake_steer

  wait_reason = _raw(meta.laneChangeWaitReason)
  left_unsafe = bool(car_state.leftBlindspot) or (direction == DIR_LEFT and wait_reason == WAIT_BSD)
  right_unsafe = bool(car_state.rightBlindspot) or (direction == DIR_RIGHT and wait_reason == WAIT_BSD)
  is_pre, is_in = state == LC_PRE, state == LC_STARTING
  # The slide only runs while the car's own turn signal of that side is on (the waiting overtake keeps it off).
  blinker_on = (overtake_steer != 0 or (direction == DIR_LEFT and bool(car_state.leftBlinker)) or
                (direction == DIR_RIGHT and bool(car_state.rightBlinker)))
  if not blinker_on:
    is_pre = is_in = False
  selected_unsafe = left_unsafe if direction == DIR_LEFT else right_unsafe
  if is_pre and wait_reason >= 2 and not selected_unsafe:
    is_pre = False  # torque would not start the change: no steer prompt, the turn signal icon only

  if is_pre or is_in:
    if direction not in (DIR_LEFT, DIR_RIGHT):
      return ()
    offset = OFFSET_READY
    if is_in and on:
      offset = OFFSET_READY + int((OFFSET_MOVING - OFFSET_READY) * phase / 5.0)
    sign, arrow = (-1, "lane_change_l") if direction == DIR_LEFT else (1, "lane_change_r")
    if is_pre:
      if selected_unsafe:
        return (Icon("inhibit"),)
      return (Icon("steer"),) + ((Icon(arrow, sign * offset),) if on else ())
    return (Icon(arrow, sign * offset),) if on else ()

  if not on:
    return ()
  left = bool(car_state.leftBlinker) or atc_type in ATC_LEFT
  right = bool(car_state.rightBlinker) or atc_type in ATC_RIGHT
  return ((Icon("blinker_r"),) if right else ()) + ((Icon("blinker_l"),) if left else ())


def frame_icons(sm, now_s: float) -> tuple[Icon, ...]:
  try:
    if not (sm.alive["modelV2"] and sm.alive["carrotMan"] and sm.alive["carState"]):
      return ()
    return desire_icons(sm["modelV2"].meta, sm["carState"], str(sm["carrotMan"].atcType or ""),
                        atc_icon.blinker_phase(now_s))
  except Exception:
    return ()


class DesireIcons:
  def __init__(self):
    self.icons: tuple[Icon, ...] = ()
    self._textures: dict[str, rl.Texture] = {}

  def update(self, sm, now_s: float) -> tuple[Icon, ...]:
    self.icons = frame_icons(sm, now_s)
    return self.icons

  def _texture(self, name: str):
    if name not in self._textures:
      self._textures[name] = gui_app.texture(TEXTURES[name])
    return self._textures[name]

  def draw(self, rect) -> None:
    cx, cy = rect.x + rect.width / 2.0, rect.y + rect.height / 2.0
    for icon in self.icons:
      tex = self._texture(icon.name)
      rl.draw_texture_pro(tex, rl.Rectangle(0, 0, float(tex.width), float(tex.height)),
                          rl.Rectangle(float(int(cx) + icon.dx - ICON_SIZE // 2), float(int(cy) - ICON_SIZE // 2),
                                       float(ICON_SIZE), float(ICON_SIZE)), rl.Vector2(0, 0), 0.0, rl.WHITE)
