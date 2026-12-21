"""Navigation traffic-signal strip (ms-xy navi_signal_hud.h). Informational overlay only:
never consumed by controls, cruise, or ATC."""
from dataclasses import dataclass
from enum import Enum

FRESH_NS = 2_500_000_000
MIN_COUNTDOWN_SECONDS = 6


class Shade(Enum):
  unknown = 0
  red = 1
  yellow = 2
  green = 3


@dataclass
class Lamp:
  direction: str = ""
  state: str = ""
  remaining_valid: bool = False
  remaining_seconds: int = 0
  group_index: int = 0
  signal_index: int = 0


_DIRECTION_LABELS = {"STRAIGHT": "직진", "LEFT": "좌회전", "RIGHT": "우회전", "U_TURN": "유턴"}
_STATE_LABELS = {"RED": "빨강", "YELLOW": "노랑", "GREEN": "초록",
                 "RED_BLINK": "빨강 점멸", "YELLOW_BLINK": "노랑 점멸", "GREEN_BLINK": "초록 점멸"}


def shade(state: str) -> Shade:
  if state in ("RED", "RED_BLINK"):
    return Shade.red
  if state in ("YELLOW", "YELLOW_BLINK"):
    return Shade.yellow
  if state in ("GREEN", "GREEN_BLINK"):
    return Shade.green
  return Shade.unknown


def direction_label(direction: str) -> str | None:
  return _DIRECTION_LABELS.get(direction)


def state_label(state: str) -> str | None:
  return _STATE_LABELS.get(state)


def visible(connected: bool, signal_present: bool, now_ns: int, receive_ns: int, lamps: list[Lamp]) -> bool:
  if (not connected or not signal_present or receive_ns == 0 or now_ns < receive_ns or
      now_ns - receive_ns > FRESH_NS or not lamps or len(lamps) > 4):
    return False
  for lamp in lamps:
    if (direction_label(lamp.direction) is None or state_label(lamp.state) is None or
        not 0 <= lamp.group_index <= 7 or not 0 <= lamp.signal_index <= 11 or
        (lamp.remaining_valid and not 0 <= lamp.remaining_seconds <= 600)):
      return False
  return True


@dataclass
class FourLights:
  """Four *positions* in the compact pill: red / amber / left arrow / straight green.

  These are explicit indicators; no first-result-wins assumption about lanes."""
  valid: bool = False
  red: bool = False
  amber: bool = False
  left: bool = False
  straight: bool = False
  red_blink: bool = False
  amber_blink: bool = False
  left_blink: bool = False
  straight_blink: bool = False
  remaining_valid: bool = False
  remaining_seconds: int = 0
  countdown_shade: Shade = Shade.unknown


def countdown_priority(lamp: Lamp) -> int:
  """Match the SDK's steady-state icon eligibility, including directions with no dedicated position in this
  compact strip. Blinks have priority 0."""
  if lamp.direction == "U_TURN" and lamp.state != "GREEN":
    return 0
  return {"GREEN": 3, "YELLOW": 2, "RED": 1}.get(lamp.state, 0)


def four_lights(connected: bool, present: bool, now: int, received: int, lamps: list[Lamp]) -> FourLights:
  result = FourLights()
  if not visible(connected, present, now, received, lamps):
    return result
  group = lamps[0].group_index
  seen_left = seen_straight = recognized = False
  countdown = None
  selected_priority = 0

  for lamp in lamps:
    if lamp.group_index != group:
      return FourLights()
    # Choose before checking its countdown, so a short/missing high-priority value never falls back to a
    # lower-priority signal's longer countdown.
    priority = countdown_priority(lamp)
    if priority > selected_priority:
      countdown = lamp
      selected_priority = priority
    # Data for a different approach cannot be projected onto a straight/left lamp.
    if lamp.direction not in ("STRAIGHT", "LEFT"):
      continue
    if lamp.direction == "STRAIGHT":
      if seen_straight:
        return FourLights()  # conflicting indications for the same approach
      seen_straight = True
    else:
      if seen_left:
        return FourLights()
      seen_left = True
    recognized = True
    c = shade(lamp.state)
    blink = "_BLINK" in lamp.state
    if c == Shade.red:
      result.red = True
      result.red_blink |= blink
    elif c == Shade.yellow:
      result.amber = True
      result.amber_blink |= blink
    elif lamp.direction == "LEFT":
      result.left = True
      result.left_blink = blink
    else:
      result.straight = True
      result.straight_blink = blink
  result.valid = recognized
  if recognized and countdown is not None:
    result.remaining_seconds = countdown.remaining_seconds
    result.countdown_shade = shade(countdown.state)
    result.remaining_valid = countdown.remaining_valid and countdown.remaining_seconds >= MIN_COUNTDOWN_SECONDS
  return result
