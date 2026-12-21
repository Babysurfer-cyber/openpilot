import pytest
import itertools
from openpilot.common.parameterized import parameterized_class

from openpilot.cereal import log

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  DANGER_ZONE_COST, LongitudinalMpc, blended_follow_danger_cost, desired_follow_distance,
)
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver


def run_following_distance_simulation(v_lead, t_end=100.0, e2e=False, personality=0):
  man = Maneuver(
    '',
    duration=t_end,
    initial_speed=float(v_lead),
    lead_relevancy=True,
    initial_distance_lead=100,
    speed_lead_values=[v_lead],
    breakpoints=[0.],
    e2e=e2e,
    personality=personality,
  )
  valid, output = man.evaluate()
  assert valid
  return output[-1,2] - output[-1,1], man.following_policy


@parameterized_class(("e2e", "personality", "speed"), itertools.product(
                      [True, False], # e2e
                      [log.LongitudinalPersonality.relaxed, # personality
                       log.LongitudinalPersonality.standard,
                       log.LongitudinalPersonality.aggressive],
                      [0,10,35])) # speed
class TestFollowingDistance:
  def test_following_distance(self):
    v_lead = float(self.speed)
    simulation_steady_state, policy = run_following_distance_simulation(v_lead, e2e=self.e2e, personality=self.personality)
    comfort_brake, stop_distance, t_follow = policy
    correct_steady_state = desired_follow_distance(v_lead, v_lead, comfort_brake, stop_distance, t_follow)
    err_ratio = 0.2 if self.e2e else 0.1
    assert simulation_steady_state == pytest.approx(correct_steady_state, abs=err_ratio * correct_steady_state + .5)


@pytest.mark.parametrize(("v_ego", "primary", "secondary", "multiplier"), [
  (35.0, None, None, 1.0),
  (35.0, None, 35.0, 1.0),
  (25.0, 35.0, None, 1.0),
  (35.0, 25.0, None, 1.0),
  (35.0, 35.0, 0.0, 1.0),
  (30.0, 35.0, None, 1.5),
  (35.0, 35.0, 30.0, 1.5),
  (35.0, 35.0, None, 2.0),
  (40.0, 40.0, None, 2.0),
  (float("nan"), 35.0, None, 1.0),
  (35.0, float("inf"), None, 1.0),
])
def test_blended_follow_cost_uses_the_slowest_active_speed(v_ego, primary, secondary, multiplier):
  radar = log.RadarState.new_message()
  for lead, speed in ((radar.leadOne, primary), (radar.leadTwo, secondary)):
    if speed is not None:
      lead.status = True
      lead.radar = True
      lead.dRel = 50.0
      lead.vLead = speed
  assert blended_follow_danger_cost(v_ego, radar) == DANGER_ZONE_COST * multiplier


def test_blended_follow_cost_requires_reliable_lead():
  radar = log.RadarState.new_message()
  radar.leadOne.status = True
  radar.leadOne.dRel = 50.0
  radar.leadOne.vLead = 35.0
  radar.leadOne.modelProb = 0.25
  assert blended_follow_danger_cost(35.0, radar) == DANGER_ZONE_COST
  radar.leadOne.modelProb = 0.8
  assert blended_follow_danger_cost(35.0, radar) == DANGER_ZONE_COST * 2
  radar.leadOne.dRel = float("nan")
  assert blended_follow_danger_cost(35.0, radar) == DANGER_ZONE_COST


def test_extra_cost_applies_only_to_blended_weights():
  mpc = LongitudinalMpc.__new__(LongitudinalMpc)
  mpc.a_change_cost = 1.0
  costs = []
  mpc.set_cost_weights = lambda _, constraints: costs.append(constraints)
  mpc.mode = "acc"
  mpc.set_weights(blended_danger_cost=DANGER_ZONE_COST * 2)
  mpc.mode = "blended"
  mpc.set_weights(blended_danger_cost=DANGER_ZONE_COST * 2)
  mpc.set_weights()
  assert costs[0] == costs[2]
  assert costs[1][:3] == costs[0][:3]
  assert costs[1][3] == DANGER_ZONE_COST * 2
