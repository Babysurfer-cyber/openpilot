"""Rear-side monitor (rear_side.RearSideMonitor) on the EV6 display corner radar: 20 m saturation, far approach, receding
pass, jumps, invalid data and time-to-contact. Values follow the EV6 drives (0.1 m resolution, 19.9/20.0 saturation)."""
import math

import pytest

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib import rear_side as rs
from openpilot.selfdrive.controls.lib.desire_lib.rear_side import RearSideMonitor

V_EGO = 100 * CV.KPH_TO_MS


def frames(seconds):
  return int(round(seconds / DT_MDL))


def feed(monitor, values, lat=3.0, valid=True, v_ego=V_EGO):
  for d in values:
    monitor.update(d, lat, valid, v_ego)
  return monitor.status()


def ramp(start, stop, step):
  n = int(round((stop - start) / step))
  return [round(start + i * step, 2) for i in range(n + 1)]


def test_nothing_reported_is_clear():
  status = feed(RearSideMonitor("left"), [0.0] * 40)
  assert not status.blocked and status.reason == "" and not status.saturated


def test_never_updated_is_invalid():
  status = RearSideMonitor("right").status()
  assert status.blocked and status.reason == "right rear data invalid"


@pytest.mark.parametrize("value", [19.9, 20.0])
def test_saturation_without_a_receding_car_is_a_far_approach(value):
  monitor = RearSideMonitor("left")
  feed(monitor, [0.0] * 5)
  status = feed(monitor, [value])
  assert status.saturated and status.blocked and status.reason == "left rear car approaching from far"
  assert monitor.new_risk
  # stays blocked while the display stays saturated
  assert feed(monitor, [value] * frames(10.0)).blocked


def test_the_reference_24_85_m_threshold_is_not_used():
  # The EV6 never shows more than 20.0 m; the reference branch's 24.85 m far threshold would never fire here.
  assert rs.REAR_SAT_M < 20.0 <= 24.85
  monitor = RearSideMonitor("left")
  feed(monitor, [0.0])
  assert feed(monitor, [20.0]).reason == "left rear car approaching from far"


def test_far_block_holds_one_second_after_the_saturation_ends():
  monitor = RearSideMonitor("left")
  feed(monitor, [0.0, 20.0, 20.0])
  for _ in range(frames(rs.FAR_HOLD_S) - 1):
    assert feed(monitor, [0.0]).reason == "left rear car approaching from far"
    assert not monitor.new_risk  # a hold, not a new risk
  assert not feed(monitor, [0.0, 0.0]).blocked


def test_a_passed_car_receding_into_saturation_is_not_an_approach():
  monitor = RearSideMonitor("right")
  status = feed(monitor, ramp(12.0, 19.8, 0.2))
  assert status.reason == "right rear car within 20 m"   # measured in the adjacent lane band
  status = feed(monitor, [19.9, 20.0])
  assert status.saturated and monitor.receded_out and not monitor.far_blocked and not monitor.new_risk
  # the near hold (2 s) after the last measured value, then clear while it stays saturated
  status = feed(monitor, [20.0] * frames(rs.REAR_NEAR_HOLD_S))
  assert not status.blocked
  # leaving the display afterwards is clear too
  assert not feed(monitor, [0.0] * 5).blocked


def test_a_closing_car_just_below_saturation_then_saturated_is_still_an_approach():
  # 19.0 -> 18.7 (closing) -> 20.0: not a smooth recession
  monitor = RearSideMonitor("left")
  feed(monitor, [19.0, 18.7])
  feed(monitor, [20.0])
  assert monitor.far_approaching


def test_a_short_dropout_between_the_receding_car_and_the_saturation_is_bridged():
  monitor = RearSideMonitor("right")
  feed(monitor, ramp(17.0, 19.8, 0.2) + [20.0, 0.0, 0.0, 20.0])
  assert monitor.receded_out and not monitor.far_approaching


def test_a_long_dropout_is_not_bridged():
  monitor = RearSideMonitor("right")
  feed(monitor, ramp(17.0, 19.8, 0.2) + [20.0] + [0.0] * (frames(rs.RECEDE_GRACE_S) + 2) + [20.0])
  assert monitor.far_approaching


def test_far_car_becoming_measurable_hands_over_to_near_and_ttc():
  monitor = RearSideMonitor("left")
  feed(monitor, [0.0, 20.0, 20.0, 20.0])
  status = feed(monitor, [19.6])
  assert status.blocked and status.reason == "left rear car within 20 m"
  assert monitor.ttc_hold > 0  # handoff: no unguarded frames while the TTC estimator fills


def test_measured_car_in_the_adjacent_lane_band_blocks_and_holds_two_seconds():
  monitor = RearSideMonitor("right")
  assert feed(monitor, [15.0]).reason == "right rear car within 20 m"
  for _ in range(frames(rs.REAR_NEAR_HOLD_S) - 1):
    assert feed(monitor, [0.0]).blocked
  assert not feed(monitor, [0.0, 0.0]).blocked


@pytest.mark.parametrize("lat", [0.5, 1.7, 5.5, 8.0])
def test_measured_car_outside_the_adjacent_lane_band_is_not_near(lat):
  monitor = RearSideMonitor("right")
  status = feed(monitor, [15.0] * 3, lat=lat)
  assert not monitor.near_blocked
  if lat <= rs.ADJ_LAT_MAX_M:
    assert status.reason in ("", "right rear TTC")


def test_ttc_approaching_car():
  # a car closing at 5 m/s from 19 m: TTC < 4.5 s within the window
  values = [19.0 - 5.0 * DT_MDL * i for i in range(12)]
  monitor = RearSideMonitor("left")
  feed(monitor, values, lat=7.0, v_ego=80 * CV.KPH_TO_MS)   # two lanes over: neither near nor TTC
  assert not monitor.ttc_approaching and not monitor.near_blocked
  monitor = RearSideMonitor("left")
  feed(monitor, values, lat=3.0, v_ego=80 * CV.KPH_TO_MS)
  assert monitor.ttc_approaching and monitor.new_risk
  assert 4.0 < monitor.closing < 6.0 and monitor.ttc < rs.TTC_BASE_S


def test_ttc_uses_the_longer_threshold_at_high_speed():
  # closing 3.2 m/s from 17 m: TTC ~5.0 s -> blocks only at >= 95 km/h (5.5 s), not below (4.5 s)
  values = [17.0 - 3.2 * DT_MDL * i for i in range(10)]
  slow, fast = RearSideMonitor("left"), RearSideMonitor("left")
  feed(slow, values, v_ego=90 * CV.KPH_TO_MS)
  feed(fast, values, v_ego=100 * CV.KPH_TO_MS)
  assert not slow.ttc_approaching and fast.ttc_approaching


def test_slow_closing_is_not_ttc():
  monitor = RearSideMonitor("left")
  feed(monitor, [10.0 - 1.0 * DT_MDL * i for i in range(12)])
  assert not monitor.ttc_approaching and monitor.closing < rs.TTC_MIN_CLOSING_MPS


def test_a_jump_is_another_object_and_restarts_the_ttc_window():
  monitor = RearSideMonitor("left")
  feed(monitor, [18.0, 17.9, 17.8, 17.7, 17.6, 17.5])
  assert len(monitor.history) == 6
  feed(monitor, [12.0])   # 5.5 m step: another object
  assert len(monitor.history) == 1 and monitor.closing == 0.0 and not monitor.ttc_approaching


@pytest.mark.parametrize("value", [math.nan, math.inf, -1.0])
def test_unusable_values_never_clear(value):
  monitor = RearSideMonitor("right")
  feed(monitor, [0.0] * 5)
  status = feed(monitor, [value])
  assert status.blocked and status.reason == "right rear data invalid" and status.dist == 0.0


def test_invalid_data_blocks_and_forgets_the_history():
  monitor = RearSideMonitor("right")
  feed(monitor, ramp(17.0, 19.8, 0.2) + [20.0] * frames(3.0))
  assert monitor.receded_out and not monitor.status().blocked
  status = feed(monitor, [20.0], valid=False)
  assert status.blocked and status.reason == "right rear data invalid" and not monitor.new_risk
  # valid again while the display is still saturated: the receding history is gone, so it may be a car from far
  status = feed(monitor, [20.0])
  assert status.reason == "right rear car approaching from far"


def test_summary_is_short_and_has_the_flags():
  monitor = RearSideMonitor("left")
  feed(monitor, [0.0, 20.0])
  assert monitor.summary.startswith("Lr 20.0m") and "F" in monitor.summary and "S" in monitor.summary
  monitor.update(0.0, 0.0, False, V_EGO)
  assert "X" in monitor.summary


def test_ev6_replay_of_the_dc9_left_rear_before_bsd():
  """Shape of 00000dc9's left rear before the canceled overtake (relative times): the display showed 20.0 for about
  four seconds with no receding car before it, then BSD lit. The monitor blocks from the first saturated frame."""
  monitor = RearSideMonitor("left")
  feed(monitor, [0.0] * frames(2.0))
  blocked_at = None
  for i, d in enumerate([20.0] * frames(4.0) + [19.9, 19.6, 19.1]):
    monitor.update(d, 2.9, True, V_EGO)
    if blocked_at is None and monitor.status().blocked:
      blocked_at = i
  assert blocked_at == 0
