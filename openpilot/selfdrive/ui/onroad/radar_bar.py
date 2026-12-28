"""Bars under the cars the radar sees, for ShowRadarInfo 0 on the raylib driving screen.

The same bar as on the modern screen (onroad_native road/radar_target.rs): the thin light that sits under the
speed number at level 1, without the number and on the road under the car. Its colour tells the radar:
orange the front radar, violet a corner radar, orange that blends into violet ends both.
"""
from __future__ import annotations

import math
from functools import lru_cache
from itertools import pairwise

import pyray as rl

FRONT = (255, 174, 66)
CORNER = (199, 163, 255)

MIN_DISTANCE = 2.5
MAX_DISTANCE = 110.0
STILL_SPEED = 3.0
# The car inside the lead box.
LEAD_DISTANCE = 4.5
LEAD_LATERAL = 1.5

BAR_H = 4.2
FRONT_HALF = 49.0   # half length under "99"
CORNER_HALF = 83.0  # under "C 99"
BAR_ALPHA = 0.78
MID, MID_LIGHT = 0.56, 0.55
HALO_ALPHA = BAR_ALPHA * 0.36
HALO_REACH = BAR_H * 3.2
HALO_ROW = 1.0
# A bar of both radars: the front radar's colour alone up to CORE of the half length, the corner radar's from EDGE.
CORE, EDGE = 0.1, 0.6

ONE_COLOR_STOPS = (-1.0, -MID, 0.0, MID, 1.0)
BLEND_STOPS = tuple(k / 8 for k in range(-8, 9))
HALO_STOPS = (-1.0, -EDGE, -CORE, CORE, EDGE, 1.0)

Rgb = tuple[float, float, float]


def bar_colors(corner: bool, front_seen: bool) -> tuple[Rgb, Rgb, float]:
  """(ends, middle, half length)"""
  if not corner:
    return FRONT, FRONT, FRONT_HALF
  return CORNER, FRONT if front_seen else CORNER, CORNER_HALF


def bar_light(k: float) -> float:
  """Light of the bar at `k`: 0 its middle, 1 its end."""
  k = abs(k)
  return 1.0 - (1.0 - MID_LIGHT) * k / MID if k < MID else MID_LIGHT * (1.0 - k) / (1.0 - MID)


def blend(ends: Rgb, middle: Rgb, k: float) -> Rgb:
  near = min(max((abs(k) - CORE) / (EDGE - CORE), 0.0), 1.0)
  near *= near * (3.0 - 2.0 * near)
  return tuple(m + (e - m) * near for e, m in zip(ends, middle, strict=True))


def has_bar(car, lead) -> bool:
  """A driving car in range that the lead box does not frame already."""
  d_rel, y_rel = float(car.dRel), float(car.yRel)
  if not MIN_DISTANCE < d_rel <= MAX_DISTANCE or math.hypot(car.vLeadK, car.vLat) <= STILL_SPEED:
    return False
  return not (lead.status and abs(lead.dRel - d_rel) < LEAD_DISTANCE and abs(lead.yRel - y_rel) < LEAD_LATERAL)


def _color(rgb: Rgb, alpha: float) -> rl.Color:
  return rl.Color(*(round(c) for c in rgb), round(255 * alpha))


@lru_cache(maxsize=4)
def bar_pieces(corner: bool, front_seen: bool) -> tuple[tuple[float, float, float, float, rl.Color, rl.Color], ...]:
  """The bar around (0, 0) as (x, y, width, height, left colour, right colour)."""
  ends, middle, half = bar_colors(corner, front_seen)
  two_tone = ends != middle
  pieces = []

  def fill(k0: float, k1: float, y: float, length: float, height: float, light) -> None:
    left, right = (_color(blend(ends, middle, k), light(k)) for k in (k0, k1))
    pieces.append((length * k0, y - height / 2, length * (k1 - k0), height, left, right))

  for k0, k1 in pairwise(BLEND_STOPS if two_tone else ONE_COLOR_STOPS):
    fill(k0, k1, 0.0, half, BAR_H, lambda k: BAR_ALPHA * bar_light(k))

  # A flat ellipse around the bar that fades away from its middle line.
  radius_y = HALO_REACH * 0.65
  rows = int(radius_y // HALO_ROW)
  for row in range(-rows, rows + 1):
    dy = row * HALO_ROW
    reach = math.sqrt(1.0 - (dy / radius_y) ** 2)
    alpha = HALO_ALPHA * (1.0 - abs(dy) / HALO_REACH)
    stops = [min(max(k, -reach), reach) for k in HALO_STOPS] if two_tone else [-reach, reach]
    for k0, k1 in pairwise(stops):
      if k1 > k0:
        fill(k0, k1, dy, half * 0.95, HALO_ROW, lambda _, alpha=alpha: alpha)
  return tuple(pieces)


def draw_bar(x: float, y: float, corner: bool, front_seen: bool) -> None:
  for dx, dy, width, height, left, right in bar_pieces(corner, corner and front_seen):
    rl.draw_rectangle_gradient_ex((x + dx, y + dy, width, height), left, left, right, right)


def draw_radar_bars(renderer, sm, corner_radar_source) -> None:
  if not sm.valid['radarState'] or not sm.valid['modelV2']:
    return
  model, radar_state = sm['modelV2'], sm['radarState']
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
      at = None if z is None else renderer._map_to_screen(d_rel, -float(car.yRel), float(z))
      if at is not None:
        draw_bar(at[0], at[1] + BAR_H, corner_radar_source(car.radarSource), bool(car.frontRadarSeen))
