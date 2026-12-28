"""Bars under the cars the radar sees, for ShowRadarInfo 0 on the raylib driving screen.

The same bar as on the modern screen (onroad_native road/radar_target.rs): the thin light that sits under the
speed number at level 1, without the number, on the road under the car and as wide as the car. Its colour is that
of the number: yellow for a car slower than us, red for an oncoming one, else white.
"""
from __future__ import annotations

import math
from functools import lru_cache
from itertools import pairwise

import pyray as rl

WHITE = (247, 245, 242)
YELLOW = (245, 200, 76)
RED = (240, 56, 78)
CLOSING = 2.5  # m/s slower than us

MIN_DISTANCE = 2.5
MAX_DISTANCE = 110.0
STILL_SPEED = 3.0
# The car inside the lead box.
LEAD_DISTANCE = 4.5
LEAD_LATERAL = 1.5

BAR_H = 4.2
CAR_HALF = 0.95     # m
MIN_HALF, MAX_HALF = 30.0, 296.0  # of the length on the screen
BAR_ALPHA = 0.78
MID, MID_LIGHT = 0.56, 0.55
HALO_ALPHA = BAR_ALPHA * 0.36
HALO_REACH = BAR_H * 3.2
HALO_ROW = 1.0
STOPS = (-1.0, -MID, 0.0, MID, 1.0)


def bar_light(k: float) -> float:
  """Light of the bar at `k`: 0 its middle, 1 its end."""
  k = abs(k)
  return 1.0 - (1.0 - MID_LIGHT) * k / MID if k < MID else MID_LIGHT * (1.0 - k) / (1.0 - MID)


def has_bar(car, lead) -> bool:
  """A driving car in range that the lead box does not frame already."""
  d_rel, y_rel = float(car.dRel), float(car.yRel)
  if not MIN_DISTANCE < d_rel <= MAX_DISTANCE or math.hypot(car.vLeadK, car.vLat) <= STILL_SPEED:
    return False
  return not (lead.status and abs(lead.dRel - d_rel) < LEAD_DISTANCE and abs(lead.yRel - y_rel) < LEAD_LATERAL)


def bar_color(v_lead: float, v_ego: float) -> tuple[int, int, int]:
  if v_lead < 0.0:
    return RED
  return YELLOW if v_lead < v_ego - CLOSING else WHITE


@lru_cache(maxsize=3)
def bar_pieces(ink: tuple[int, int, int]) -> tuple[tuple[float, float, float, float, rl.Color, rl.Color], ...]:
  """The bar around (0, 0) as (x, y, width, height, left colour, right colour), x and width in half lengths."""
  def tint(alpha: float) -> rl.Color:
    return rl.Color(*ink, round(255 * alpha))

  pieces = [(k0, -BAR_H / 2, k1 - k0, BAR_H, tint(BAR_ALPHA * bar_light(k0)), tint(BAR_ALPHA * bar_light(k1)))
            for k0, k1 in pairwise(STOPS)]

  # A flat ellipse around the bar that fades away from its middle line.
  radius_y = HALO_REACH * 0.65
  rows = int(radius_y // HALO_ROW)
  for row in range(-rows, rows + 1):
    dy = row * HALO_ROW
    reach = 0.95 * math.sqrt(1.0 - (dy / radius_y) ** 2)
    color = tint(HALO_ALPHA * (1.0 - abs(dy) / HALO_REACH))
    pieces.append((-reach, dy - HALO_ROW / 2, 2 * reach, HALO_ROW, color, color))
  return tuple(pieces)


def draw_bar(x: float, y: float, half: float, ink: tuple[int, int, int]) -> None:
  for dx, dy, width, height, left, right in bar_pieces(ink):
    rl.draw_rectangle_gradient_ex((x + dx * half, y + dy, width * half, height), left, left, right, right)


def draw_radar_bars(renderer, sm) -> None:
  if not sm.valid['radarState'] or not sm.valid['modelV2']:
    return
  model, radar_state, v_ego = sm['modelV2'], sm['radarState'], float(sm['carState'].vEgo)
  if len(model.laneLines) < 3:
    return
  lane_x, lane_z = list(model.laneLines[2].x), list(model.laneLines[2].z)
  for cars in (radar_state.leadsLeft, radar_state.leadsRight, radar_state.leadsCenter):
    for car in cars:
      if not has_bar(car, radar_state.leadOne):
        continue
      d_rel = float(car.dRel)
      # The lane line lies on the road.
      z = next((z for x, z in zip(reversed(lane_x), reversed(lane_z), strict=False) if x <= d_rel), None)
      if z is None:
        continue
      y = -float(car.yRel)
      at = renderer._map_to_screen(d_rel, y, float(z))
      # The car's side towards the middle of the screen, so it is on the screen whenever the car is.
      side = renderer._map_to_screen(d_rel, y - math.copysign(CAR_HALF, y), float(z))
      if at is not None and side is not None:
        half = min(max(abs(side[0] - at[0]), MIN_HALF), MAX_HALF)
        draw_bar(at[0], at[1] + BAR_H, half, bar_color(float(car.vLeadK), v_ego))
