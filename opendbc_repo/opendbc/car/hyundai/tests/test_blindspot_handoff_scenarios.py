"""Synthetic EV6 display-radar BSD checks without per-object track IDs."""

import pytest

from opendbc.car.hyundai.blindspot import CornerBsdSupplement
from opendbc.car.hyundai.blindspot_inputs import CORNERS, CornerSample


class BsdTrace:
  def __init__(self, rate=20):
    self.bsd = CornerBsdSupplement()
    self.now = 1_000_000_000
    self.interval_ns = 1_000_000_000 // rate

  def step(self, *, elapsed_ns=None, source="ADRV_0x1ea", **distances):
    self.now += self.interval_ns if elapsed_ns is None else elapsed_ns
    samples = {corner: CornerSample(distances.get(corner, 0.0), 0.0, self.now, source) for corner in CORNERS}
    return self.bsd.update(self.now, samples)


@pytest.mark.parametrize("rate", (10, 20, 100))
@pytest.mark.parametrize("speed", (0.0, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0))
@pytest.mark.parametrize("corner", ("LF", "LR"))
def test_measured_relative_speed_sets_finite_bridge_at_each_message_rate(rate, speed, corner):
  trace = BsdTrace(rate)
  for index in range(rate // 5 + 1):
    # End at 2.6 m after 0.2 s. Every sample is inside the zone even at 10 m/s.
    distance = 2.6 + speed * (0.2 - index / rate)
    assert trace.step(**{corner: distance}) == {"L": True, "R": False}
  assert trace.bsd.velocities[corner] == pytest.approx(-speed)
  assert trace.step()["L"]
  hold_s = 6.0 / max(speed, 0.5)
  if corner == "LR":
    hold_s = max(3.0, min(6.0, hold_s))
  assert trace.step(elapsed_ns=round(hold_s * 1e9) - 10_000_000)["L"]
  assert not trace.step(elapsed_ns=20_000_000)["L"]


@pytest.mark.parametrize("corner", CORNERS)
def test_measured_parallel_motion_replaces_old_fast_approach(corner):
  trace = BsdTrace()
  side = corner[0]
  for distance in (4.25, 4.0, 3.75, 3.5, 3.25, 3.0):
    assert trace.step(**{corner: distance})[side]
  assert trace.bsd.velocities[corner] == pytest.approx(-5.0)
  for _ in range(60):
    assert trace.step(**{corner: 3.0})[side]
  assert trace.bsd.velocities[corner] == pytest.approx(0.0)
  assert trace.step()[side]
  # Reusing 5 m/s would have ended the hold by 1.2 s (front) or 3 s (rear).
  assert trace.step(elapsed_ns=3_500_000_000)[side]
  assert not trace.step(elapsed_ns=9_000_000_000)[side]


@pytest.mark.parametrize("corner", ("LF", "LR"))
def test_unmeasured_velocity_after_source_switch_does_not_inherit_old_approach(corner):
  trace = BsdTrace()
  for distance in (4.25, 4.0, 3.75, 3.5, 3.25, 3.0):
    assert trace.step(**{corner: distance})["L"]
  assert trace.step(source="CCNC_0x162", **{corner: 2.75})["L"]
  assert trace.step(source="CCNC_0x162")["L"]
  # A single reading cannot establish velocity, including measured zero.
  assert trace.step(elapsed_ns=3_500_000_000, source="CCNC_0x162")["L"]
  assert not trace.step(elapsed_ns=1_100_000_000, source="CCNC_0x162")["L"]


def test_two_vehicles_overtake_ego_in_sequence():
  trace = BsdTrace()
  for index in range(10):
    assert trace.step(LR=4.0 - index * 0.1)["L"]
  for _ in range(5):
    assert trace.step()["L"]
  for index in range(17):
    assert trace.step(LF=3.0 + index * 0.1)["L"]
  # The follower starts coming through the rear corner before the first
  # vehicle clears the front corner.
  for index in range(10):
    assert trace.step(LF=4.7 + index * 0.1, LR=4.0 - index * 0.1)["L"]
  for _ in range(5):
    assert trace.step()["L"]
  for index in range(20):
    result = trace.step(LF=2.9 + index * 0.1)
    if index < 4:
      assert result["L"]
  assert not result["L"]


def test_ego_overtakes_two_vehicles_in_sequence():
  trace = BsdTrace()
  for index in range(10):
    assert trace.step(LF=4.0 - index * 0.1)["L"]
  for _ in range(5):
    assert trace.step()["L"]
  for index in range(25):
    assert trace.step(LR=2.5 + index * 0.1)["L"]
  for index in range(10):
    assert trace.step(LF=4.0 - index * 0.1, LR=5.0 + index * 0.1)["L"]
  for _ in range(5):
    assert trace.step()["L"]
  for index in range(25):
    assert trace.step(LR=2.5 + index * 0.1)["L"]
  assert trace.step(LR=5.0)["L"]
  assert trace.step(LR=5.1)["L"]
  assert not trace.step(elapsed_ns=12_500_000_000)["L"]


def test_departing_front_vehicle_does_not_clear_a_new_rear_approach():
  trace = BsdTrace()
  for index in range(10):
    assert trace.step(RF=3.4 + index * 0.1)["R"]
  for index in range(10):
    assert trace.step(RF=4.4 + index * 0.1, RR=4.0 - index * 0.1)["R"]
  for index in range(10):
    assert trace.step(RF=5.4 + index * 0.1)["R"]


def test_simultaneous_front_and_rear_targets_have_independent_departure_evidence():
  trace = BsdTrace()
  for _ in range(5):
    assert trace.step(LF=3.0, LR=3.3)["L"]
  # The rear disappears while the front vehicle visibly departs. The front
  # observations do not establish what happened to the earlier rear return.
  for index in range(26):
    assert trace.step(LF=3.0 + index * 0.1)["L"]
  assert not trace.step(elapsed_ns=12_500_000_000)["L"]


def test_new_close_observation_after_brief_loss_can_start_a_full_bridge():
  trace = BsdTrace()
  for distance in (4.25, 4.0, 3.75, 3.5, 3.25, 3.0):
    assert trace.step(LR=distance)["L"]
  for _ in range(10):
    assert trace.step()["L"]
  for index in range(6):
    assert trace.step(LR=3.5 - 0.01 * index)["L"]
  for _ in range(80):
    assert trace.step()["L"]
  assert not trace.step(elapsed_ns=2_100_000_000)["L"]


def test_long_vehicle_keeps_warning_while_near_observations_continue():
  trace = BsdTrace(rate=10)
  for _ in range(100):
    assert trace.step(RF=3.1)["R"]
  for _ in range(10):
    assert trace.step()["R"]
  for _ in range(1_200):
    assert trace.step(RR=3.2)["R"]
  assert trace.step()["R"]
  assert not trace.step(elapsed_ns=12_500_000_000)["R"]


def test_alternating_near_and_far_returns_do_not_prove_departure():
  trace = BsdTrace()
  for _ in range(5):
    assert trace.step(LR=4.0)["L"]
  # Repeated switching is inside the 1.5 m jump threshold.
  for _ in range(20):
    assert trace.step(LR=5.2)["L"]
    assert trace.step(LR=4.0)["L"]
  # Sustained outward motion still permits ordinary release.
  for distance in (4.1, 4.3, 4.5, 4.7, 4.9, 5.1, 5.3, 5.5):
    result = trace.step(LR=distance)
  assert not result["L"]


def test_simultaneous_left_and_right_passes_keep_independent_holds():
  trace = BsdTrace()
  for index in range(6):
    assert trace.step(LF=3.0, RR=4.25 - index * 0.25) == {"L": True, "R": True}
  assert trace.step() == {"L": True, "R": True}
  assert trace.step(elapsed_ns=3_500_000_000) == {"L": True, "R": False}
  assert trace.step(RF=2.2) == {"L": True, "R": True}
  assert trace.step(elapsed_ns=5_000_000_000) == {"L": True, "R": False}
  assert trace.step(elapsed_ns=4_000_000_000) == {"L": False, "R": False}


@pytest.mark.parametrize("final_speed", (-5.0, 2.0))
def test_relative_acceleration_replaces_previous_speed_and_direction(final_speed):
  trace = BsdTrace()
  for index in range(6):
    assert trace.step(LR=4.25 - index * 0.25)["L"]
  assert trace.bsd.velocities["LR"] == pytest.approx(-5.0)
  for index in range(6):
    assert trace.step(LR=3.0 + index * 0.025)["L"]
  assert trace.bsd.velocities["LR"] == pytest.approx(0.5)
  for index in range(6):
    assert trace.step(LR=3.125 + index * final_speed * 0.05)["L"]
  assert trace.bsd.velocities["LR"] == pytest.approx(final_speed)
  assert trace.step()["L"]
  assert trace.step(elapsed_ns=2_950_000_000)["L"]
  assert not trace.step(elapsed_ns=100_000_000)["L"]


def test_bounded_bridge_does_not_restart_at_a_late_update():
  trace = BsdTrace()
  for index in range(6):
    assert trace.step(LR=4.0 - index * 0.05)["L"]
  assert trace.bsd.velocities["LR"] == pytest.approx(-1.0)
  # The sensor ages out in 300 ms, followed by the existing six-second hold.
  # A long pause between update calls cannot move either deadline forward.
  assert not trace.bsd.update(trace.now + 6_300_000_001, {})["L"]


def test_cached_fallback_cannot_refresh_hold_after_a_source_change():
  trace = BsdTrace()
  assert trace.step(LR=3.0)["L"]
  previous = CornerSample(3.0, 0.0, trace.now, "ADRV_0x1ea")
  assert trace.step(LR=3.0, source="CCNC_0x162")["L"]
  trace.now += 100_000_000
  assert trace.bsd.update(trace.now, {"LR": previous})["L"]
  # The fallback is still a usable observation, but the newest real sample's
  # 4.5 s deadline stays fixed.
  assert not trace.step(elapsed_ns=4_400_000_001)["L"]


def test_new_rear_vehicle_after_missed_expiry_can_release_normally():
  trace = BsdTrace()
  for index in range(6):
    assert trace.step(LF=4.0 - index * 0.1)["L"]
  for _ in range(5):
    assert trace.step()["L"]
  for index in range(6):
    assert trace.step(LR=2.5 + index * 0.1)["L"]
  # No intermediate callback reports loss or clears the expired episode.
  assert trace.step(elapsed_ns=12_500_000_000, LR=3.0)["L"]
  for index in range(1, 25):
    result = trace.step(LR=3.0 + index * 0.1)
  assert not result["L"]


def test_new_near_return_does_not_inherit_old_occupancy_on_distance_jump():
  trace = BsdTrace()
  for _ in range(5):
    assert trace.step(LR=3.0)["L"]
  # A different return can still be near after the existing 1.5 m jump
  # filter rejects continuity. Its confirmed departure says nothing about
  # the unresolved vehicle previously seen at 3.0 m.
  assert trace.step(LR=4.6)["L"]
  for distance in (4.8, 5.0, 5.2, 5.4):
    assert trace.step(LR=distance)["L"]
  assert trace.step(elapsed_ns=5_700_000_000)["L"]
  assert not trace.step(elapsed_ns=150_000_000)["L"]


def test_front_to_rear_handoff_survives_replacement_by_far_front_return():
  trace = BsdTrace()
  for index in range(7):
    assert trace.step(RF=2.4 - index * 0.3, RR=11.6 + index * 0.2)["R"]
  # An EV6 capture showed a near front return disappear at 0.6 m while the
  # same sensor already saw a far return. The near rear appeared 50 ms later.
  assert trace.step(RF=27.1)["R"]
  for index in range(25):
    assert trace.step(RF=26.8 - index * 0.3, RR=0.2 + index * 0.3)["R"]
  assert not trace.step(elapsed_ns=2_000_000_000)["R"]


def test_stable_far_return_does_not_link_a_later_rear_vehicle():
  trace = BsdTrace()
  for index in range(6):
    assert trace.step(RF=3.5 - index * 0.5, RR=11.8 + index * 0.2)["R"]
  for _ in range(9):
    assert trace.step(RF=27.1)["R"]
  # The front has repeatedly reported the same far return for 450 ms
  # before the first near rear reading. Independent rear departure applies.
  for index in range(29):
    result = trace.step(RF=27.1, RR=0.2 + index * 0.2)
    if index < 24:
      assert result["R"]
  assert not result["R"]


def test_unavailable_front_sample_cannot_confirm_a_handoff_to_the_rear():
  trace = BsdTrace()
  for index in range(6):
    assert trace.step(RF=3.5 - index * 0.5, RR=11.8 + index * 0.2)["R"]
  # Unlike a fresh empty or a clearly replaced front return, an unavailable
  # sample does not establish that the old vehicle was seen moving behind us.
  for index in range(29):
    trace.now += trace.interval_ns
    rear = CornerSample(0.2 + index * 0.2, 0.0, trace.now, "ADRV_0x1ea")
    result = trace.bsd.update(trace.now, {"RR": rear})
    if index < 24:
      assert result["R"]
  assert not result["R"]


def test_consecutive_far_replacement_handoffs_follow_separate_rear_episodes():
  trace = BsdTrace()
  for index in range(7):
    assert trace.step(RF=2.4 - index * 0.3, RR=12.8)["R"]
  assert trace.step(RF=27.1)["R"]
  for index in range(42):
    assert trace.step(RF=12.9 - index * 0.3, RR=0.2 + index * 0.3)["R"]
  # Both corners saw distinct near returns during the first pass. Its rear
  # episode has already cleared by the time the second front reaches 0.6 m.
  assert trace.step(RF=27.1)["R"]
  for index in range(25):
    assert trace.step(RF=26.8 - index * 0.3, RR=0.2 + index * 0.3)["R"]
  assert not trace.step(elapsed_ns=2_000_000_000)["R"]
