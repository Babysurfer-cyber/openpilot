"""Tap handling of the onroad view (ms-xy OnroadWindow::mousePressEvent).

Coordinates are those of the whole onroad view, border included, as in ms-xy.
"""
from enum import Enum

DEVICE_INFO_RIGHT_MARGIN = 280   # QRect(width() - 280, 255, 250, 550)
DEVICE_INFO_TOP = 255
DEVICE_INFO_WIDTH = 250
DEVICE_INFO_HEIGHT = 550
INDICATOR_WIDTH = 250            # QRect(width() - 250, 0, 250, 255)
INDICATOR_HEIGHT = 255
CAR_WIDTH = 250                  # the car icon with its tire pressures, from the bottom right corner
CAR_HEIGHT = 250
RAPID_TAP_INTERVAL = 0.5         # seconds between taps that keep counting
RAPID_TAP_RESTART_COUNT = 3      # ms-xy restarts when its counter reaches 3 (the 4th rapid tap)


class TouchRegion(Enum):
  DEVICE_INFO = "device_info"    # CPU / DISK / MEM / VOLT column: toggles ShowDeviceState
  INDICATOR = "indicator"        # experimental-mode indicator: a tap there does nothing
  CAR = "car"                    # lower right car icon: starts and stops the screen recording
  OTHER = "other"                # rest of the view: sidebar, rapid-tap restart


def _inside(x: float, y: float, left: float, top: float, width: float, height: float) -> bool:
  return left <= x < left + width and top <= y < top + height


def touch_region(x: float, y: float, rect, car_shown: bool = False) -> TouchRegion:
  rx, ry = x - rect.x, y - rect.y
  if _inside(rx, ry, rect.width - DEVICE_INFO_RIGHT_MARGIN, DEVICE_INFO_TOP, DEVICE_INFO_WIDTH, DEVICE_INFO_HEIGHT):
    return TouchRegion.DEVICE_INFO
  if _inside(rx, ry, rect.width - INDICATOR_WIDTH, 0, INDICATOR_WIDTH, INDICATOR_HEIGHT):
    return TouchRegion.INDICATOR
  if car_shown and _inside(rx, ry, rect.width - CAR_WIDTH, rect.height - CAR_HEIGHT, CAR_WIDTH, CAR_HEIGHT):
    return TouchRegion.CAR
  return TouchRegion.OTHER


def next_device_state(show_device_state: int) -> int:
  return (int(show_device_state) + 1) % 2


class RapidTapCounter:
  """ms-xy click_count: taps under 0.5 s apart count up; reaching 3 asks for a restart."""

  def __init__(self):
    self._last_tap: float | None = None
    self._count = 0

  def tap(self, now: float) -> bool:
    if self._last_tap is not None and now - self._last_tap < RAPID_TAP_INTERVAL:
      self._count += 1
    else:
      self._count = 0
    self._last_tap = now
    if self._count == RAPID_TAP_RESTART_COUNT:
      self._count = 0
      return True
    return False
