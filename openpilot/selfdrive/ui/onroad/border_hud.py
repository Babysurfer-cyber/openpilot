"""ms-xy BorderDrawer (carrot.cc) rules for the onroad border: turn lamp boxes, deceleration bar, steering marker.

Pure state/decision helpers; AugmentedRoadView draws them. Display only.
"""
import math
from dataclasses import dataclass

STEER_MARKER_HALF = 50
DECEL_BAR_MIN_WIDTH = 1.0


def border_lamps(car_state, live: bool, pulse: bool) -> tuple[bool, bool]:
  """Border boxes mirror the vehicle lamps, never navigation/ATC intent.

  With raw lamp feedback (CAN-FD) the actual lamp phase is shown, and nothing while that feedback is invalid.
  Without it, the held turn signal state blinks on the shared 0.7 s pulse.
  """
  if not live:
    return False, False
  if bool(getattr(car_state, "blinkerLampMonitorAvailable", False)):
    if not bool(getattr(car_state, "blinkerLampFeedbackValid", False)):
      return False, False
    return bool(car_state.leftBlinkerLampRaw), bool(car_state.rightBlinkerLampRaw)
  return bool(car_state.leftBlinker) and pulse, bool(car_state.rightBlinker) and pulse


def corner_texts(sm, params) -> tuple[str, str, str, str]:
  """Top left, top right, bottom left and bottom right texts; params is a BorderParamSnapshot.

  No centre texts: ms-xy removed the lateral plan debug line at the bottom, and the cruise log (logCarrot) at the top
  is removed at the owner's request.
  """
  top_left = params.top_left
  try:
    if sm.alive["carParams"] and sm["carParams"].openpilotLongitudinalControl:
      top_left = params.top_left_op_long
  except Exception:
    pass

  parts = []
  try:
    if sm.alive["liveDelay"]:
      live_delay = sm["liveDelay"]
      parts.append(f"LD[{live_delay.calPerc:.0f}%,{live_delay.lateralDelay:.2f}]")
    if sm.alive["liveTorqueParameters"]:
      ltp = sm["liveTorqueParameters"]
      parts.append(f"LT[{ltp.calPerc:.0f}%,{'ON' if ltp.liveValid else 'OFF'}]" +
                   f"({ltp.latAccelFactorFiltered:.2f}/{ltp.frictionCoefficientFiltered:.2f})")
    if sm.alive["liveParameters"]:
      parts.append(f"SR({sm['liveParameters'].steerRatio:.1f},{params.custom_sr:.1f})")
  except Exception:
    parts = []
  return top_left, ", ".join(parts), params.bottom_left, params.bottom_right


@dataclass(frozen=True)
class BorderBars:
  decel_x: int | None   # bottom bar, None when hidden; x relative to the border rect
  decel_width: int
  steer_x: int          # top marker
  steer_width: int


class BorderBarFilter:
  """Per-frame 0.5 smoothing of the ms-xy deceleration bar and steering marker (the UI runs at 20 Hz)."""

  def __init__(self):
    self.a_ego_width = 0.0
    self.steering_angle_pos = 0.0

  def update(self, a_ego: float, steering_angle_deg: float, width: float) -> BorderBars:
    # A non-finite sample keeps the previous filter state (int() of NaN would break the frame).
    if math.isfinite(a_ego):
      # The bar grows only while decelerating and is always red.
      target = width * abs(a_ego) / 4.0 if a_ego < 0.0 else 0.0
      self.a_ego_width = self.a_ego_width * 0.5 + target * 0.5
    decel_x = None
    decel_width = int(self.a_ego_width)
    if self.a_ego_width > DECEL_BAR_MIN_WIDTH:
      decel_x = int(width / 2) - int(self.a_ego_width / 2)

    if math.isfinite(steering_angle_deg):
      self.steering_angle_pos = self.steering_angle_pos * 0.5 + (width / 2.0 - width / 2.0 * steering_angle_deg / 90.0) * 0.5
    x_st = int(self.steering_angle_pos) - STEER_MARKER_HALF
    x_ed = int(self.steering_angle_pos) + STEER_MARKER_HALF
    w = int(width)
    if x_st < 0:
      x_st = 0
    if x_ed < STEER_MARKER_HALF:
      x_ed = STEER_MARKER_HALF
    if x_st > w - STEER_MARKER_HALF:
      x_st = w - STEER_MARKER_HALF
    if x_ed > w:
      x_ed = w
    return BorderBars(decel_x, decel_width, x_st, x_ed - x_st)
