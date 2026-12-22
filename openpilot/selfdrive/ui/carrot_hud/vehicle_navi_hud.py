"""Layout of the stock-navigation (vehicle navi) ATC HUD: a turn arrow and its distance in one box
(ms-xy vehicle_navi_hud.h). Pure constants and functions so the placement can be tested without a renderer."""
from enum import IntEnum

# The SafeGuiding 1 km route bar (CarrotNavi safe driving).
SAFE_BAR_X = 20
SAFE_BAR_Y = 24
SAFE_BAR_H = 80
SAFE_BAR_GAP = 12  # between the route bar and the stock-navigation box

# The stock-navigation box keeps the position it has below the route bar whether or not the bar is drawn,
# so the bar appearing or disappearing never moves it.
BOX_X = SAFE_BAR_X
BOX_Y = SAFE_BAR_Y + SAFE_BAR_H + SAFE_BAR_GAP
BOX_W = 330
BOX_H = 150
ICON_SIZE = 128

# The stock-navigation traffic bar: the look and size of the SafeGuiding bar on a fixed 4 km scale (the horizon the
# stock navigation describes), drawn right below whatever CarrotNavi or stock-navigation HUD is at the top left.
TRAFFIC_BAR_SCALE_M = 4000
TRAFFIC_BAR_MARKS_M = (1000, 2000, 3000)
TRAFFIC_BAR_STEP_M = 5  # distances are drawn in these steps (a pixel is 7 m), so the HUD layer is not repainted for less


def traffic_bar_y(panel_bottom: int | None, box_shown: bool) -> int:
  """panel_bottom: lower edge of the compact CarrotNavi panel, None without it. box_shown: the stock-navigation box
  or the traffic event box beside it is drawn. Without either, the bar sits where it is right below the SafeGuiding
  bar, whether or not that bar is drawn."""
  if panel_bottom is not None:
    return panel_bottom + SAFE_BAR_GAP
  return BOX_Y + BOX_H + SAFE_BAR_GAP if box_shown else BOX_Y


def traffic_sections(level: int, level_end: float, next_level: int, next_end: float) -> list[tuple[int, int, int]]:
  """(start, length, level) in m from the car of carState's stock traffic fields; unknown road is left out (gray)."""
  step = TRAFFIC_BAR_STEP_M
  end = min(max(0, round(level_end / step) * step), TRAFFIC_BAR_SCALE_M)
  sections = [(0, end, level)]
  if next_end > level_end:
    sections.append((end, min(round(next_end / step) * step, TRAFFIC_BAR_SCALE_M) - end, next_level))
  return [s for s in sections if s[1] > 0 and 1 <= s[2] <= 3]


# The icon slot starts 16 px into the box and the text starts 12 px after the slot, left-aligned.
ICON_SLOT_X = BOX_X + 16
TEXT_X = ICON_SLOT_X + ICON_SIZE + 12

# Visible arrow inside turn_l.png / turn_r.png (268 x 268, alpha >= 64), in image pixels. The arrows sit
# off-center in their images (left arrow right of center, right arrow left of center).
IMAGE_SIZE = 268
TURN_L_LEFT, TURN_L_RIGHT = 152.0, 245.0
TURN_R_LEFT, TURN_R_RIGHT = 24.0, 115.0
# lane_change_l.png / lane_change_r.png: the same kind of off-center arrow, whose center is within 0.5 image px
# of the turn arrow's, so all four icons land on the same visible center of the slot.
LANE_L_LEFT, LANE_L_RIGHT = 157.0, 241.0
LANE_R_LEFT, LANE_R_RIGHT = 27.0, 111.0


class Icon(IntEnum):
  """Which image the box shows: the ATC lane change toward the turn lane ("atc left/right") and a highway
  exit/fork (xTurnInfo 3/4) show the lane change arrow, everything else the turn arrow of xTurnInfo."""
  TURN_L = 0
  TURN_R = 1
  LANE_CHANGE_L = 2
  LANE_CHANGE_R = 3


_ICON_NAMES = {Icon.TURN_L: "ic_turn_l", Icon.TURN_R: "ic_turn_r",
               Icon.LANE_CHANGE_L: "ic_lane_change_l", Icon.LANE_CHANGE_R: "ic_lane_change_r"}
_ARROW_EXTENTS = {Icon.TURN_L: (TURN_L_LEFT, TURN_L_RIGHT), Icon.TURN_R: (TURN_R_LEFT, TURN_R_RIGHT),
                  Icon.LANE_CHANGE_L: (LANE_L_LEFT, LANE_L_RIGHT), Icon.LANE_CHANGE_R: (LANE_R_LEFT, LANE_R_RIGHT)}
_C_SPACE = " \t\n\v\f\r"
_CANCELED_SUFFIX = " canceled"


def drawn_turn(turn: int) -> bool:
  """xTurnInfo values the stock-navigation box draws: 1 turn left, 2 turn right, 3 fork left, 4 fork right."""
  return 1 <= turn <= 4


def icon_name(icon: Icon) -> str:
  return _ICON_NAMES.get(icon, "ic_lane_change_r")


def normalized_atc_type(atc_type: str) -> str:
  """Trim C whitespace and lower-case ASCII letters only, as the C++ helper did."""
  out = atc_type.strip(_C_SPACE)
  return "".join(chr(ord(c) + 32) if "A" <= c <= "Z" else c for c in out)


def atc_canceled(atc_type: str) -> bool:
  return normalized_atc_type(atc_type).endswith(_CANCELED_SUFFIX)


def atc_turn_done(turn: int, atc_type: str) -> bool:
  """A turn the car has already made (AtcTurnBlinkerOff 1): carrot_serv turns the current turn item of that side
  into "turn left/right done". Its guidance is over on screen too: no stock-navigation box, no TBT icon or
  distance and no route bar marker for it, until navigation moves on to the next item."""
  t = normalized_atc_type(atc_type)
  return (turn == 1 and t == "turn left done") or (turn == 2 and t == "turn right done")


def atc_intent_active(turn: int, atc_type: str) -> bool:
  """Only an active, direction-matched ATC intent flashes. Preparation, cancellation, unknown types and
  speed-only mode ("none") retain the steady arrow."""
  t = normalized_atc_type(atc_type)
  return ((turn == 1 and t in ("atc left", "turn left")) or
          (turn == 2 and t in ("atc right", "turn right")) or
          (turn == 3 and t == "fork left") or
          (turn == 4 and t == "fork right"))


def icon_for(turn: int, atc_type: str) -> Icon:
  """A fork always shows the lane change arrow of its side. For a turn, "atc left/right" (also while waiting or
  canceled) shows the lane change arrow of that side; anything else keeps the turn arrow of xTurnInfo."""
  if turn == 3:
    return Icon.LANE_CHANGE_L
  if turn == 4:
    return Icon.LANE_CHANGE_R
  t = normalized_atc_type(atc_type)
  if t.endswith(_CANCELED_SUFFIX):
    t = t[:-len(_CANCELED_SUFFIX)]
  if turn == 1 and t == "atc left":
    return Icon.LANE_CHANGE_L
  if turn == 2 and t == "atc right":
    return Icon.LANE_CHANGE_R
  return Icon.TURN_L if turn == 1 else Icon.TURN_R


def _as_icon(icon_or_turn: Icon | int, is_turn: bool) -> Icon:
  if is_turn:
    return Icon.TURN_L if icon_or_turn == 1 else Icon.TURN_R
  return Icon(icon_or_turn)


def arrow_left(icon: Icon) -> float:
  return _ARROW_EXTENTS[Icon(icon)][0]


def arrow_right(icon: Icon) -> float:
  return _ARROW_EXTENTS[Icon(icon)][1]


def arrow_offset(icon: Icon) -> float:
  """How far the visible arrow's center is from the image center at ICON_SIZE (positive: right of center)."""
  center = (arrow_left(icon) + arrow_right(icon)) / 2.0
  return (center - IMAGE_SIZE / 2.0) * ICON_SIZE / IMAGE_SIZE


def arrow_offset_for_turn(turn: int) -> float:
  return arrow_offset(_as_icon(turn, True))


def icon_x(icon: Icon) -> int:
  """Left edge of the image so its visible arrow is centered in the original icon slot, for every icon."""
  x = ICON_SLOT_X - arrow_offset(icon)
  return int(x + (0.5 if x >= 0.0 else -0.5))


def icon_x_for_turn(turn: int) -> int:
  return icon_x(_as_icon(turn, True))
