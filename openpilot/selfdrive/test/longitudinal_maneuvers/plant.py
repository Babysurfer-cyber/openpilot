#!/usr/bin/env python3
import time
from collections import defaultdict
import numpy as np

from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import Ratekeeper, DT_MDL
from openpilot.common.params import Params
from openpilot.selfdrive.carrot.carrot_functions import CarrotPlanner
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import _LEAD_ACCEL_TAU


class SimulationInputs(dict):
  """Current synthetic messages with the same freshness API as SubMaster."""
  def __init__(self, messages, frame):
    super().__init__(messages)
    self.frame = frame
    now = time.monotonic()
    self.seen = defaultdict(bool, dict.fromkeys(messages, True))
    self.valid = defaultdict(bool, dict.fromkeys(messages, True))
    self.alive = defaultdict(bool, dict.fromkeys(messages, True))
    self.updated = defaultdict(bool, dict.fromkeys(messages, True))
    self.recv_time = defaultdict(float, dict.fromkeys(messages, now))
    self.logMonoTime = defaultdict(int, {name: int(now * 1e9) for name in messages})

  def all_checks(self, service_list=None):
    names = self if service_list is None else service_list
    return all(self.seen[name] and self.valid[name] and self.alive[name] for name in names)


def free_flow_model_plan(speed, cruise_speed):
  """Independent synthetic model: bounded acceleration toward cruise speed."""
  target = max(0., float(cruise_speed)) if np.isfinite(cruise_speed) else speed
  accel = float(np.clip(target - speed, -1., 1.))
  reach_time = (target - speed) / accel if accel != 0. else 0.
  times = np.array(ModelConstants.T_IDXS)
  accelerating_time = np.minimum(times, reach_time)
  position = (speed * accelerating_time + .5 * accel * accelerating_time ** 2
              + target * (times - accelerating_time))
  velocity = speed + accel * accelerating_time
  acceleration = np.where(times < reach_time, accel, 0.)
  return position, velocity, acceleration


class Plant:
  messaging_initialized = False

  def __init__(self, lead_relevancy=False, speed=0.0, distance_lead=2.0,
               enabled=True, only_lead2=False, only_radar=False, e2e=False, personality=0, force_decel=False):
    self.rate = 1. / DT_MDL

    if not Plant.messaging_initialized:
      Plant.radar = messaging.pub_sock('radarState')
      Plant.controls_state = messaging.pub_sock('controlsState')
      Plant.selfdrive_state = messaging.pub_sock('selfdriveState')
      Plant.car_state = messaging.pub_sock('carState')
      Plant.plan = messaging.sub_sock('longitudinalPlan')
      Plant.messaging_initialized = True

    self.v_lead_prev = 0.0

    self.distance = 0.
    self.speed = speed
    self.should_stop = False
    self.acceleration = 0.0

    # lead car
    self.lead_relevancy = lead_relevancy
    self.distance_lead = distance_lead
    self.enabled = enabled
    self.only_lead2 = only_lead2
    self.only_radar = only_radar
    self.e2e = e2e
    self.personality = personality
    self.force_decel = force_decel

    self.rk = Ratekeeper(self.rate, print_delay_threshold=100.0)
    self.ts = 1. / self.rate
    time.sleep(0.1)
    self.sm = messaging.SubMaster(['longitudinalPlan'])

    from opendbc.car.honda.values import CAR
    from opendbc.car.honda.interface import CarInterface

    # These simulations bypass manager_init. Use its registered defaults,
    # retaining any explicit parameters supplied by an individual test.
    params = Params()
    for key in params.all_keys():
      default = params.get_default_value(key)
      if default is not None and params.get(key) is None:
        params.put(key, default)
    self.model_action_t = params.get_float("LongActuatorDelay") * .01 + DT_MDL
    self.model_stopping_speed = params.get_float("VEgoStopping") * .01
    self.carrot = CarrotPlanner()
    self.planner = LongitudinalPlanner(CarInterface.get_non_essential_params(CAR.HONDA_CIVIC), init_v=self.speed)

  @property
  def current_time(self):
    return float(self.rk.frame) / self.rate

  def step(self, v_lead=0.0, prob_lead=1.0, v_cruise=50., pitch=0.0, prob_throttle=1.0):
    # ******** publish a fake model going straight and fake calibration ********
    # note that this is worst case for MPC, since model will delay long mpc by one time step
    radar = messaging.new_message('radarState')
    control = messaging.new_message('controlsState')
    ss = messaging.new_message('selfdriveState')
    car_state = messaging.new_message('carState')
    lp = messaging.new_message('liveParameters')
    car_control = messaging.new_message('carControl')
    model = messaging.new_message('modelV2')
    a_lead = (v_lead - self.v_lead_prev)/self.ts
    self.v_lead_prev = v_lead

    if self.lead_relevancy:
      d_rel = np.maximum(0., self.distance_lead - self.distance)
      v_rel = v_lead - self.speed
      if self.only_radar:
        status = True
      elif prob_lead > .5:
        status = True
      else:
        status = False
    else:
      d_rel = 200.
      v_rel = 0.
      prob_lead = 0.0
      status = False

    lead = log.RadarState.LeadData.new_message()
    lead.dRel = float(d_rel)
    lead.yRel = 0.0
    lead.vRel = float(v_rel)
    lead.aRel = float(a_lead - self.acceleration)
    lead.vLead = float(v_lead)
    lead.vLeadK = float(v_lead)
    lead.aLeadK = float(a_lead)
    # TODO use real radard logic for this
    lead.aLeadTau = float(_LEAD_ACCEL_TAU)
    lead.status = status
    lead.modelProb = float(prob_lead)
    if not self.only_lead2:
      radar.radarState.leadOne = lead
    radar.radarState.leadTwo = lead

    # A free-flow model follows the original cruise target; radar/MPC must
    # still enforce the lead constraint. All model fields describe one plan.
    model_x, model_v, model_a = free_flow_model_plan(self.speed, v_cruise)
    position = log.XYZTData.new_message()
    position.x = model_x.tolist()
    position.y = [0.] * ModelConstants.IDX_N
    position.z = [0.] * ModelConstants.IDX_N
    position.t = list(ModelConstants.T_IDXS)
    model.modelV2.position = position
    velocity = log.XYZTData.new_message()
    velocity.x = model_v.tolist()
    velocity.y = velocity.z = [0.] * ModelConstants.IDX_N
    velocity.t = list(ModelConstants.T_IDXS)
    model.modelV2.velocity = velocity
    acceleration = log.XYZTData.new_message()
    acceleration.x = model_a.tolist()
    acceleration.t = list(ModelConstants.T_IDXS)
    model.modelV2.acceleration = acceleration
    model.modelV2.orientationRate.z = [0.] * ModelConstants.IDX_N
    desired_accel, should_stop, _, desired_velocity = get_accel_from_plan(
      model_v, model_a, ModelConstants.T_IDXS,
      action_t=self.model_action_t, vEgoStopping=self.model_stopping_speed,
    )
    model.modelV2.action.desiredAcceleration = float(desired_accel)
    model.modelV2.action.desiredVelocity = float(desired_velocity)
    model.modelV2.action.shouldStop = bool(should_stop)
    model.modelV2.meta.disengagePredictions.gasPressProbs = [float(prob_throttle) for _ in range(6)]

    control.controlsState.longControlState = LongCtrlState.pid if self.enabled else LongCtrlState.off
    ss.selfdriveState.experimentalMode = self.e2e
    ss.selfdriveState.personality = self.personality
    ss.selfdriveState.enabled = ss.selfdriveState.active = self.enabled
    control.controlsState.forceDecel = self.force_decel
    car_state.carState.vEgo = float(self.speed)
    car_state.carState.vEgoCluster = float(self.speed)
    car_state.carState.aEgo = float(self.acceleration)
    car_state.carState.canValid = True
    car_state.carState.gearShifter = 'drive'
    car_state.carState.vCluRatio = 1.0
    car_state.carState.cruiseState.enabled = self.enabled
    car_state.carState.cruiseState.available = True
    car_state.carState.standstill = bool(self.speed < 0.01)
    car_state.carState.vCruise = float(v_cruise * 3.6)
    car_control.carControl.orientationNED = [0., float(pitch), 0.]
    car_control.carControl.enabled = self.enabled
    car_control.carControl.longActive = self.enabled

    # ******** get controlsState messages for plotting ***
    sm = SimulationInputs({'radarState': radar.radarState,
          'carState': car_state.carState,
          'carControl': car_control.carControl,
          'controlsState': control.controlsState,
          'selfdriveState': ss.selfdriveState,
          'liveParameters': lp.liveParameters,
          'modelV2': model.modelV2}, self.rk.frame)
    model.modelV2.timestampEof = sm.logMonoTime['modelV2']
    self.planner.update(sm, self.carrot)
    self.acceleration = self.planner.output_a_target
    self.speed = self.speed + self.acceleration * self.ts
    self.should_stop = self.planner.output_should_stop
    fcw = self.planner.fcw
    self.distance_lead = self.distance_lead + v_lead * self.ts

    # ******** run the car ********
    #print(self.distance, speed)
    if self.speed <= 0:
      self.speed = 0
      self.acceleration = 0
    self.distance = self.distance + self.speed * self.ts

    # *** radar model ***
    if self.lead_relevancy:
      d_rel = np.maximum(0., self.distance_lead - self.distance)
      v_rel = v_lead - self.speed
    else:
      d_rel = 200.
      v_rel = 0.

    # print at 5hz
    # if (self.rk.frame % (self.rate // 5)) == 0:
    #   print("%2.2f sec   %6.2f m  %6.2f m/s  %6.2f m/s2   lead_rel: %6.2f m  %6.2f m/s"
    #         % (self.current_time, self.distance, self.speed, self.acceleration, d_rel, v_rel))


    # ******** update prevs ********
    self.rk.monitor_time()

    return {
      "distance": self.distance,
      "speed": self.speed,
      "acceleration": self.acceleration,
      "should_stop": self.should_stop,
      "distance_lead": self.distance_lead,
      "fcw": fcw,
    }

# simple engage in standalone mode
def plant_thread():
  plant = Plant()
  while 1:
    plant.step()


if __name__ == "__main__":
  plant_thread()
