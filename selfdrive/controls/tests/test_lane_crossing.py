"""LaneChangeCrossing: positive lane-crossing evidence that survives the model's mid-change line dropout.

The logged traces are the line on the side opposite the change (laneLines[2] for left, laneLines[1] for right,
distance from the car in meters, positive away from the target lane) for the four one-touch lane changes of
log 00000da7, from 1.5 s after laneChangeStarting. ManualBoundaryCrossing needs every frame over probability
0.5 and so never detected these crossings.
"""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.desire_lib import lane_crossing
from openpilot.selfdrive.controls.lib.desire_lib.lane_crossing import LaneChangeCrossing

BASE_NS = 1_000_000_000

# (direction, model time after laneChangeStarting [ms], distance [m], probability, detection [ms],
#  car-side blink hold release (desire < 0.9 after the peak) [ms])
LOGGED = (
  ('left',
   [1549, 1599, 1649, 1699, 1749, 1799, 1849, 1899, 1951, 1999, 2049, 2102, 2152, 2199, 2249, 2301, 2349, 2399, 2451,
    2499, 2549, 2601, 2650, 2701, 2749, 2799, 2849, 2901, 2952, 2999, 3052, 3099, 3149, 3200, 3251, 3301, 3350, 3401,
    3452, 3500, 3550],
   [2.08, 2.14, 2.17, 2.26, 2.34, 2.4, 2.54, 2.64, 2.76, 2.82, 2.83, 2.84, 2.82, 2.86, 2.86, 2.81, 2.75, 2.7, 2.62, 2.54,
    2.19, 1.74, 1.2, 0.5, 0.46, 0.48, 0.49, 0.51, 0.51, 0.48, 0.53, 0.57, 0.63, 0.61, 0.63, 0.64, 0.65, 0.67, 0.68,
    0.73, 0.73],
   [0.01, 0.01, 0.01, 0.01, 0.0, 0.0, 0.0, 0.01, 0.02, 0.03, 0.03, 0.04, 0.05, 0.06, 0.06, 0.05, 0.07, 0.11, 0.12, 0.15,
    0.35, 0.48, 0.58, 0.73, 0.81, 0.88, 0.9, 0.92, 0.9, 0.89, 0.89, 0.92, 0.92, 0.93, 0.95, 0.96, 0.97, 0.97, 0.97,
    0.96, 0.96],
   2749, 3052),
  ('left',
   [1500, 1553, 1600, 1651, 1700, 1751, 1800, 1850, 1900, 1950, 2000, 2050, 2100, 2150, 2200, 2250, 2300, 2350, 2400,
    2450, 2500, 2550, 2600, 2650, 2700, 2750, 2800, 2850, 2900, 2950, 3000, 3050, 3101, 3151, 3200, 3250, 3300, 3350,
    3400, 3450, 3500, 3550, 3600],
   [2.39, 2.5, 2.62, 2.64, 2.65, 2.59, 2.7, 2.64, 2.75, 2.72, 2.66, 2.69, 2.53, 1.97, 1.86, 0.78, 0.45, 0.32, 0.4, 0.43,
    0.51, 0.53, 0.62, 0.66, 0.69, 0.77, 0.82, 0.88, 1.02, 1.11, 1.25, 1.43, 1.42, 1.3, 1.35, 1.35, 1.4, 1.48, 1.45,
    1.51, 1.54, 1.57, 1.63],
   [0.06, 0.04, 0.08, 0.08, 0.08, 0.05, 0.03, 0.02, 0.01, 0.03, 0.04, 0.05, 0.11, 0.25, 0.36, 0.65, 0.76, 0.81, 0.87,
    0.93, 0.93, 0.93, 0.93, 0.94, 0.95, 0.95, 0.94, 0.94, 0.9, 0.86, 0.78, 0.76, 0.78, 0.87, 0.81, 0.83, 0.82, 0.85,
    0.91, 0.9, 0.92, 0.91, 0.87],
   2300, 2250),
  ('right',
   [1549, 1599, 1649, 1699, 1749, 1799, 1849, 1899, 1949, 1999, 2049, 2099, 2150, 2198, 2249, 2299, 2349, 2398, 2449,
    2499, 2548, 2599, 2648, 2700, 2748, 2799, 2848, 2898, 2948, 2999, 3048, 3098, 3149, 3198, 3248, 3298, 3348, 3398,
    3448, 3498, 3548, 3598],
   [2.13, 2.12, 2.18, 2.24, 2.29, 2.39, 2.41, 2.47, 2.53, 2.54, 2.58, 2.68, 2.71, 2.71, 2.7, 2.73, 2.77, 2.96, 3.11, 3.2,
    3.12, 3.0, 2.57, 1.65, 0.99, 0.56, 0.34, 0.28, 0.24, 0.24, 0.33, 0.37, 0.41, 0.44, 0.47, 0.52, 0.54, 0.52, 0.51,
    0.59, 0.69, 0.79],
   [0.01, 0.01, 0.01, 0.01, 0.02, 0.02, 0.03, 0.02, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.02, 0.02,
    0.04, 0.05, 0.13, 0.17, 0.36, 0.39, 0.4, 0.39, 0.5, 0.68, 0.8, 0.81, 0.89, 0.93, 0.93, 0.93, 0.94, 0.93, 0.94, 0.93,
    0.93, 0.94, 0.94],
   2999, 2799),
  ('right',
   [1548, 1598, 1648, 1697, 1748, 1798, 1848, 1898, 1948, 1997, 2048, 2098, 2147, 2198, 2248, 2297, 2347, 2397, 2447,
    2497, 2548, 2600, 2649, 2699, 2747, 2798, 2847, 2897, 2947, 2998, 3048, 3098, 3148, 3198, 3247, 3297, 3347, 3397,
    3448, 3497, 3547, 3597],
   [2.06, 2.1, 2.11, 2.19, 2.23, 2.18, 2.29, 2.32, 2.47, 2.5, 2.52, 2.59, 2.65, 2.79, 2.89, 2.9, 2.93, 3.11, 3.08, 2.98,
    2.97, 2.91, 2.86, 2.87, 2.84, 2.84, 2.69, 2.63, 2.09, 0.92, 0.55, 0.52, 0.41, 0.42, 0.47, 0.36, 0.43, 0.46, 0.45,
    0.47, 0.51, 0.67],
   [0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.0, 0.0, 0.0, 0.0, 0.01, 0.01,
    0.01, 0.01, 0.01, 0.01, 0.01, 0.02, 0.02, 0.06, 0.17, 0.46, 0.41, 0.43, 0.49, 0.7, 0.72, 0.73, 0.7, 0.75, 0.77, 0.79,
    0.81, 0.8],
   3247, 2897),
)


def frame(direction, distance, probability, ms):
  """A model frame whose line opposite the change is `distance` m from the car; the other lines are absent."""
  index, sign = (2, 1.) if direction == 'left' else (1, -1.)
  ys = [[-5.4], [-1.8], [1.8], [5.4]]
  probs = [0.] * 4
  ys[index], probs[index] = [sign * distance], probability
  return NS(laneLines=[NS(y=y) for y in ys], laneLineProbs=probs, timestampEof=BASE_NS + int(ms * 1e6))


def run(direction, points, begin=True):
  """points: (ms, distance, probability). Return the ms of the first frame reported as crossed, or None."""
  detector = LaneChangeCrossing()
  if begin:
    detector.begin(direction)
  for ms, distance, probability in points:
    if detector.update(frame(direction, distance, probability, ms), direction):
      return ms
  return None


def steady(distances, probability=.9, start_ms=0):
  return [(start_ms + 50 * i, d, probability) for i, d in enumerate(distances)]


@pytest.mark.parametrize('direction,times,distances,probs,detected_ms,hold_release_ms', LOGGED)
def test_logged_one_touch_crossings_are_detected(direction, times, distances, probs, detected_ms, hold_release_ms):
  assert run(direction, list(zip(times, distances, probs, strict=True))) == detected_ms
  # The crossed line is detected within 0.35 s of the end of the car-side blink hold.
  assert abs(detected_ms - hold_release_ms) <= 350
  # Every logged change dropped the lines below the 0.5 probability ManualBoundaryCrossing needs on every frame.
  assert min(probs) < .5


def test_not_detected_before_the_car_moved_toward_the_target_lane():
  # The opposite line is near from the start (car drives close to it) and never moves away: not armed.
  assert run('left', steady([0.9, 0.8, 0.7, 0.6, 0.5, 0.5, 0.5])) is None
  assert run('right', steady([1.5] * 10 + [0.5] * 10)) is None


def test_needs_two_confident_frames_in_a_row():
  far = [2.5] * 5
  assert run('left', steady(far + [0.5, 2.5, 0.5, 2.5])) is None
  assert run('left', steady(far + [0.5, 0.5])) == 50 * 6
  low = steady(far, .9) + [(250, .5, .5), (300, .5, .5)]  # probability must be over 0.5
  assert run('left', low) is None


def test_the_crossed_line_must_be_on_the_side_opposite_the_change():
  # The line reads negative: on the change side, not the crossed line behind the car.
  assert run('left', steady([2.5] * 5 + [-0.5] * 5)) is None


def test_frame_gap_restarts_the_confirmation_but_keeps_the_arming():
  points = steady([2.5] * 5) + [(250, .5, .9), (500, .5, .9)]  # a 250 ms gap between the two near frames
  assert run('left', points) is None
  assert run('left', points + [(550, .5, .9)]) == 550


def test_idle_until_begin_and_for_the_other_direction():
  points = steady([2.5] * 5 + [0.5] * 5)
  assert run('left', points, begin=False) is None
  detector = LaneChangeCrossing()
  detector.begin('right')
  assert not any(detector.update(frame('left', d, p, ms), 'left') for ms, d, p in points)
  detector.begin('none')
  assert not any(detector.update(frame('left', d, p, ms), 'left') for ms, d, p in points)


def test_invalid_values_are_not_a_crossing():
  points = steady([2.5] * 5) + [(250, float('nan'), .9), (300, .5, float('nan')), (350, float('inf'), .9)]
  assert run('left', points) is None
  detector = LaneChangeCrossing()
  detector.begin('left')
  assert not detector.update(NS(laneLines=[], laneLineProbs=[], timestampEof=BASE_NS), 'left')


def test_stays_crossed_until_the_next_begin():
  detector = LaneChangeCrossing()
  detector.begin('left')
  points = steady([2.5] * 5 + [0.5] * 2 + [2.5] * 3)
  results = [detector.update(frame('left', d, p, ms), 'left') for ms, d, p in points]
  assert results == [False] * 6 + [True] * 4
  detector.begin('left')
  assert not detector.crossed


def test_thresholds():
  assert (lane_crossing.FAR_M, lane_crossing.NEAR_M, lane_crossing.MIN_LINE_PROB) == (2.0, 1.0, 0.5)
  assert lane_crossing.CONFIRM_FRAMES == 2
