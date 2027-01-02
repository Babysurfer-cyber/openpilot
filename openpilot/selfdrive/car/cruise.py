import math
import time
import numpy as np

from openpilot.cereal import car, log
from openpilot.common.constants import CV
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.can_cruise_recovery import CanErrorCruiseRecovery
from openpilot.selfdrive.car.model_speed_request import ModelSpeedRequest
from openpilot.selfdrive.carrot.bluetooth.model import BLUETOOTH_CANCEL, CommandReader, REMOTE_BUTTONS
from openpilot.selfdrive.carrot.navi_congestion_cruise import NaviCongestionCruiseCap
from openpilot.selfdrive.carrot.route_congestion_cruise import LeadRecognition
from openpilot.selfdrive.carrot.cruise_gap import cruise_gap_levels, next_gap_personality, supported_gap_levels
from opendbc.car.hyundai.values import HyundaiFlags

from opendbc.car import structs
GearShifter = structs.CarState.GearShifter


# WARNING: this value was determined based on the model's training distribution,
#          model predictions above this speed can be unpredictable
# V_CRUISE's are in kph
V_CRUISE_MIN = 8
V_CRUISE_MAX = 145
V_CRUISE_UNSET = 255
V_CRUISE_INITIAL = 40
V_CRUISE_INITIAL_EXPERIMENTAL_MODE = 105
IMPERIAL_INCREMENT = round(CV.MPH_TO_KPH, 1)  # round here to avoid rounding errors incrementing set speed

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
CRUISE_LONG_PRESS = 50
# carrot-wip b45201291: keep automatic re-engagement out of parking/full-lock turns. Hyundai EPS
# fault avoidance begins at 85 degrees, so leave margin below that boundary.
AUTO_CRUISE_MAX_STEERING_ANGLE = 70.0
# Bluetooth remote (carrot-wip): a held remote button repeats twice a second, the wheel button steps once a second.
BLUETOOTH_LONG_STEP_FRAMES = 95
CRUISE_NEAREST_FUNC = {
  ButtonType.accelCruise: math.ceil,
  ButtonType.decelCruise: math.floor,
}
CRUISE_INTERVAL_SIGN = {
  ButtonType.accelCruise: +1,
  ButtonType.decelCruise: -1,
}


def is_hold_interlock_active(CS) -> bool:
  # carrot-wip d5543dda1/a6690917c: AutoHold (AVH) or the parking brake owns longitudinal control.
  return CS.brakeHoldActive or CS.parkingBrake

# Mode 5 holds its set speed during a 4A3 camera announcement (MapSource 2).
# The hold is released once per camera after the car has stayed at or below
# the live HDA final camera target this long (card runs at 100 Hz).
AUTO_CAMERA_RELEASE_FRAMES = 30  # 0.3 s
# Why the camera hold is still in place. Logged when the reason changes.
AUTO_CAMERA_HOLD_TARGET = "HDA target not reached"
AUTO_CAMERA_HOLD_HDA = "HDA camera control inactive"
AUTO_CAMERA_HOLD_4A3 = "4A3 camera data invalid"
AUTO_CAMERA_HOLD_DRIVER = "driver override"
AUTO_CAMERA_HOLD_CARROT = "Carrot Cruise restore pending"
AUTO_CAMERA_HOLD_SECTION = "section camera or unknown section state"
AUTO_CAMERA_HOLD_DONE = "already done for this camera"
AUTO_CAMERA_HOLD_LONG = "longitudinal control inactive"


class VCruiseHelper:
  def __init__(self, CP):
    self.CP = CP
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.v_cruise_kph_last = 0
    self.button_timers = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0}
    self.button_change_states = {btn: {"standstill": False, "enabled": False} for btn in self.button_timers}

  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def update_v_cruise(self, CS, enabled, is_metric):
    self.v_cruise_kph_last = self.v_cruise_kph

    if CS.cruiseState.available:
      if not self.CP.pcmCruise:
        # if stock cruise is completely disabled, then we can use our own set speed logic
        self._update_v_cruise_non_pcm(CS, enabled, is_metric)
        self.v_cruise_cluster_kph = self.v_cruise_kph
        self.update_button_timers(CS, enabled)
      else:
        self.v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
        self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH
        if CS.cruiseState.speed == 0:
          self.v_cruise_kph = V_CRUISE_UNSET
          self.v_cruise_cluster_kph = V_CRUISE_UNSET
        elif CS.cruiseState.speed == -1:
          self.v_cruise_kph = -1
          self.v_cruise_cluster_kph = -1
    else:
      self.v_cruise_kph = V_CRUISE_UNSET
      self.v_cruise_cluster_kph = V_CRUISE_UNSET

  def _update_v_cruise_non_pcm(self, CS, enabled, is_metric):
    # handle button presses. TODO: this should be in state_control, but a decelCruise press
    # would have the effect of both enabling and changing speed is checked after the state transition
    if not enabled:
      return

    long_press = False
    button_type = None

    v_cruise_delta = 1. if is_metric else IMPERIAL_INCREMENT

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers and not b.pressed:
        if self.button_timers[b.type.raw] > CRUISE_LONG_PRESS:
          return  # end long press
        button_type = b.type.raw
        break
    else:
      for k, timer in self.button_timers.items():
        if timer and timer % CRUISE_LONG_PRESS == 0:
          button_type = k
          long_press = True
          break

    if button_type is None:
      return

    # Don't adjust speed when pressing resume to exit standstill
    cruise_standstill = self.button_change_states[button_type]["standstill"] or CS.cruiseState.standstill
    if button_type == ButtonType.accelCruise and cruise_standstill:
      return

    # Don't adjust speed if we've enabled since the button was depressed (some ports enable on rising edge)
    if not self.button_change_states[button_type]["enabled"]:
      return

    v_cruise_delta = v_cruise_delta * (5 if long_press else 1)
    if long_press and self.v_cruise_kph % v_cruise_delta != 0:  # partial interval
      self.v_cruise_kph = CRUISE_NEAREST_FUNC[button_type](self.v_cruise_kph / v_cruise_delta) * v_cruise_delta
    else:
      self.v_cruise_kph += v_cruise_delta * CRUISE_INTERVAL_SIGN[button_type]

    # If set is pressed while overriding, clip cruise speed to minimum of vEgo
    if CS.gasPressed and button_type in (ButtonType.decelCruise, ButtonType.setCruise):
      self.v_cruise_kph = max(self.v_cruise_kph, CS.vEgo * CV.MS_TO_KPH)

    self.v_cruise_kph = np.clip(round(self.v_cruise_kph, 1), V_CRUISE_MIN, V_CRUISE_MAX)

  def update_button_timers(self, CS, enabled):
    # increment timer for buttons still pressed
    for k in self.button_timers:
      if self.button_timers[k] > 0:
        self.button_timers[k] += 1

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers:
        # Start/end timer and store current state on change of button pressed
        self.button_timers[b.type.raw] = 1 if b.pressed else 0
        self.button_change_states[b.type.raw] = {"standstill": CS.cruiseState.standstill, "enabled": enabled}

  def initialize_v_cruise(self, CS, experimental_mode: bool) -> None:
    # initializing is handled by the PCM
    if self.CP.pcmCruise:
      return

    initial = V_CRUISE_INITIAL_EXPERIMENTAL_MODE if experimental_mode else V_CRUISE_INITIAL

    if any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents) and self.v_cruise_initialized:
      self.v_cruise_kph = self.v_cruise_kph_last
    else:
      self.v_cruise_kph = int(round(np.clip(CS.vEgo * CV.MS_TO_KPH, initial, V_CRUISE_MAX)))

    self.v_cruise_cluster_kph = self.v_cruise_kph



from openpilot.common.params import Params
#from openpilot.selfdrive.selfdrived.events import Events
#EventName = log.OnroadEvent.EventName

class VCruiseCarrot:
  # ms-xy1.0: carrot-wip 5d3f83bd2/8ab916ca7. Class defaults keep VCruiseCarrot.__new__ test helpers working;
  # update_v_cruise sets them per instance.
  _road_limit_live = False
  _speed_up_limit = 0

  def __init__(self, CP):
    self.CP = CP
    self.frame = 0
    self.params_memory = Params("/dev/shm/params")
    self.params = Params()
    self.can_cruise_recovery = CanErrorCruiseRecovery()
    self.can_error_cruise_resume = self.params.get_int("CanErrorCruiseResume") > 0
    self.v_cruise_kph = 20 #V_CRUISE_UNSET
    self.v_cruise_cluster_kph = 20 #V_CRUISE_UNSET
    self.v_cruise_kph_last = 20

    self.enabled_last = False

    self.long_pressed = False
    self.button_cnt = 0
    self.button_prev = ButtonType.unknown
    self.button_long_time = 50

    # Bluetooth remote buttons mapped to cruise actions (Carrot Web > Tools > Bluetooth), read only while engaged.
    self.bluetooth_commands = CommandReader('cruise')
    self._bluetooth_command = None
    self._bluetooth_long_frame = -BLUETOOTH_LONG_STEP_FRAMES

    self.is_metric = True

    self.v_ego_kph_set = 0
    self._cruise_speed_min, self._cruise_speed_max = 5, 161
    self._cruise_speed_unit = 10
    self._cruise_speed_unit_basic = 1
    self._cruise_button_mode = 2
    self._cancel_button_mode = 0
    self._lfa_button_mode = 0

    self._gas_pressed_count = 0
    self._gas_pressed_count_last = 0
    self._gas_pressed_value = 0
    self._gas_tok_timer = int(0.4 / 0.01) # 0.4 sec
    self._gas_tok = False
    self._brake_pressed_count = 0
    self._soft_hold_count = 0
    self._soft_hold_active = 0
    self._cruise_ready = False
    self._cruise_cancel_state = False
    self._pause_auto_speed_up = False
    self._activate_cruise = 0
    self._hold_interlock_active = False
    self._steering_interlock_active = False
    self._lat_enabled = self.params.get_int("AutoEngage") > 0
    self._v_cruise_kph_at_brake = 0
    self.cruise_state_available_last = False

    self._paddle_decel_active = False
    self.carrot_cruise_active = False
    self.carrot_cruise_min_timer = 0  # <--- [추가] 5초 타이머 변수
    # OpenPilot's requested set speed immediately before Carrot Cruise starts.
    # Independent of the brake/resume backup and the temporary coast setpoint.
    self._carrot_cruise_saved_op_speed = None
    # A fresh, actually tracked lead is required to conclude that a stopped
    # vehicle has been continuously present. Missing radar is never evidence.
    self._carrot_lead_fresh = False

    #self.events = []
    self.xState = 0
    self.trafficState = 0
    self.aTarget = 0
    self.nRoadLimitSpeed = 30
    self.desiredSpeed = 250
    self._hda_camera_snapshot = None
    self.vturn_speed = 250
    self.road_limit_kph = 30
    self.nRoadLimitSpeed_last = 30

    self.carrot_cmd_index_last = 0
    self.carrot_cmd_index = 0
    self.carrot_cmd = ""
    self.carrot_arg = ""


    self._cancel_timer = 0
    self.d_rel = 0
    self.v_rel = 0
    self.v_lead_kph = 0
    self.model_v_kph = 0
    self.model_speed_request = ModelSpeedRequest()

    self._log_timer = 0
    self._log_timeout = int(3/0.01)
    self.log = ""

    self.autoCruiseControl = 0
    self.autoCruiseControl_cancel_timer = 0
    self.AutoSpeedUptoRoadSpeedLimit = 0.0

    self.current_driving_mode = self.params.get_int("MyDrivingMode")
    # Traffic decisions and holds are logged on state changes only, never per frame.
    self.route_congestion_cap = NaviCongestionCruiseCap(
      debug_log=lambda fields: cloudlog.event("route_congestion", **fields))
    self.congestion_lead = LeadRecognition()
    self._auto_mode_manual_speed_change = False
    self._auto_mode_notification_sent = False
    self._auto_mode_automatic_target_change = False
    self._auto_mode_notice_limit: float | None = None
    self.auto_speed_offset = 10.0
    self._auto_mode_active_last = False
    self.auto_mode_option = 1  # AutoModeOption: mode-5 road limit source, see _auto_pure_source
    self._auto_from_motorway = False  # the last road that was no IC/JC ramp was a motorway (option 4)
    self._reset_auto_mode_session()

    self._atc_toggle_enabled = self.params.get_bool("AutoTurnControlEnabled")


  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def _add_log(self, log):
    if len(log) == 0:
      self._log_timer = max(0, self._log_timer - 1)
      if self._log_timer <= 0:
        self.log = ""
        #self.event = -1
    else:
      self.log = log
      #self.event = event
      self._log_timer = self._log_timeout

  def update_params(self, is_metric):
    unit_factor = 1.0 if is_metric else CV.MPH_TO_KPH
    if self.frame % 10 == 0:
      self.autoCruiseControl = self.params.get_int("AutoCruiseControl") * unit_factor
      self.can_error_cruise_resume = self.params.get_int("CanErrorCruiseResume") > 0
      self.autoGasTokSpeed = self.params.get_int("AutoGasTokSpeed") * unit_factor
      self.autoGasSyncSpeed = self.params.get_int("AutoGasSyncSpeed")
      self.applyModelSpeed = self.params.get_float("ApplyModelSpeed") * 0.01
      self.autoSpeedUptoRoadSpeedLimit = self.params.get_float("AutoSpeedUptoRoadSpeedLimit") * 0.01
      self.autoRoadSpeedAdjust = self.params.get_float("AutoRoadSpeedAdjust") * 0.01
      self.auto_mode_option = self.params.get_int("AutoModeOption")

      self.speed_from_pcm = self.params.get_int("SpeedFromPCM")
      self._cruise_speed_unit = self.params.get_int("CruiseSpeedUnit")
      self._cruise_button_long_delay = self.params.get_int("CruiseButtonLongDelay")
      self._cruise_speed_unit_basic = self.params.get_int("CruiseSpeedUnitBasic")
      self._paddle_mode = self.params.get_int("PaddleMode")
      self._cruise_button_mode = self.params.get_int("CruiseButtonMode")
      self._cancel_button_mode = self.params.get_int("CancelButtonMode")
      self._lfa_button_mode = self.params.get_int("LfaButtonMode")
      self.autoRoadSpeedLimitOffset = self.params.get_int("AutoRoadSpeedLimitOffset")
      self.autoNaviSpeedSafetyFactor = self.params.get_float("AutoNaviSpeedSafetyFactor") * 0.01
      self.autoNaviSpeedCtrlEnd = self.params.get_int("AutoNaviSpeedCtrlEnd")
      self.cruiseOnDist = self.params.get_float("CruiseOnDist") * 0.01
      cruiseSpeed1 = self.params.get_float("CruiseSpeed1") * unit_factor
      cruiseSpeed2 = self.params.get_float("CruiseSpeed2") * unit_factor
      cruiseSpeed3 = self.params.get_float("CruiseSpeed3") * unit_factor
      cruiseSpeed4 = self.params.get_float("CruiseSpeed4") * unit_factor
      cruiseSpeed5 = self.params.get_float("CruiseSpeed5") * unit_factor
      if cruiseSpeed1 <= 0:
        if self.autoRoadSpeedLimitOffset < 0:
          cruiseSpeed1 = self.nRoadLimitSpeed * self.autoNaviSpeedSafetyFactor
        else:
          cruiseSpeed1 = self.nRoadLimitSpeed + self.autoRoadSpeedLimitOffset
      self._cruise_speed_table = [cruiseSpeed1, cruiseSpeed2, cruiseSpeed3, cruiseSpeed4, cruiseSpeed5]

  def update_v_cruise(self, CS, sm, is_metric):
    self._add_log("")
    self._auto_mode_notification_sent = False
    self._auto_mode_automatic_target_change = False
    self._auto_mode_notice_limit = None
    self.update_params(is_metric)
    self.frame += 1
    if CS.gearShifter != GearShifter.drive:
      self.autoCruiseControl_cancel_timer = 20 * 100  # 20 sec
    else:
      self.autoCruiseControl_cancel_timer = max(0, self.autoCruiseControl_cancel_timer - 1)

    CC = sm['carControl']
    self._hda_camera_snapshot = None
    if sm.alive['carrotMan'] and sm.valid.get('carrotMan', True):
      carrot_man = sm['carrotMan']
      self.nRoadLimitSpeed = carrot_man.nRoadLimitSpeed
      self._road_limit_live = self._carrot_road_limit_live(carrot_man)
      self.desiredSpeed = carrot_man.desiredSpeed
      self.desiredSource = carrot_man.desiredSource
      # carrotMan has no frequency-based alive timeout. Require a recent
      # valid message explicitly before using it for a camera setpoint event.
      if (sm.valid.get('carrotMan', False)
          and 0 <= time.monotonic() - sm.recv_time.get('carrotMan', -math.inf) <= 0.25
          and carrot_man.desiredSource == "HDA" and carrot_man.xSpdType == 1):
        self._hda_camera_snapshot = (carrot_man.xSpdLimit, carrot_man.xSpdDist,
                                     carrot_man.desiredSpeed)
      self.vturn_speed = carrot_man.vTurnSpeed
      self.carrot_cmd_index = carrot_man.carrotCmdIndex
      self.carrot_cmd = carrot_man.carrotCmd
      self.carrot_arg = carrot_man.carrotArg
    else:
      # Never keep treating the previous VTRUN signal as current after
      # CarrotMan disappears; stale navigation may terminate Carrot Cruise.
      self.desiredSource = ""
      self.desiredSpeed = 250
      self.vturn_speed = 250
      self._road_limit_live = False
    self._speed_up_limit = self._live_road_limit(CS)  # 0 = carrot_serv's limit may be stale: no model speed-up raise
    if sm.alive['longitudinalPlan']:
      lp = sm['longitudinalPlan']
      self.xState = lp.xState
      self.trafficState = lp.trafficState
      self.aTarget = lp.aTarget
    self._carrot_lead_fresh = False
    if sm.alive['radarState'] and sm.valid.get('radarState', False):
      lead = sm['radarState'].leadOne
      self.d_rel = lead.dRel if lead.status else 0
      self.v_rel = lead.vRel if lead.status else 0
      self.v_lead_kph = lead.vLeadK * CV.MS_TO_KPH if lead.status else 0
      self._carrot_lead_fresh = bool(
        lead.status and 0 <= time.monotonic() - sm.recv_time['radarState'] <= 0.25
      )
    # Only the return-condition freshness flag is invalidated on loss.
    # Leave legacy lead values for other control paths unchanged.
    if sm.alive['drivingModelData']:
      self.model_v_kph = sm['drivingModelData'].action.desiredVelocity * CV.MS_TO_KPH

    self.v_cruise_kph_last = self.v_cruise_kph
    self.is_metric = is_metric

    self._cancel_timer = max(0, self._cancel_timer - 1)

    #self.events = []
    self.v_ego_kph_set = int(CS.vEgoCluster * CV.MS_TO_KPH + 0.5)
    self._activate_cruise = 0
    self._hold_interlock_active = is_hold_interlock_active(CS)
    self._steering_interlock_active = abs(CS.steeringAngleDeg) >= AUTO_CRUISE_MAX_STEERING_ANGLE
    if self._hold_interlock_active:
      # Drop queued automatic engagement state while AVH or the parking brake
      # owns longitudinal control.
      self._cruise_ready = False
      self._paddle_decel_active = False
      self._soft_hold_active = 0
    self._prepare_brake_gas(CS, CC)
    if CC.enabled:
      self._cruise_ready = False

    # 버튼 입력을 처리해서 v_cruise_kph를 가져오는 기존 코드
    recovery_user_command = (self.carrot_cmd_index != self.carrot_cmd_index_last
                             and self.carrot_cmd in ("CRUISE", "SPEED"))
    v_cruise_kph = self._update_cruise_buttons(CS, CC, self.v_cruise_kph, defer_auto_notice=True)

    # The event is one-shot. The active zone separately limits automatic
    # increases from road limits and from all Carrot Cruise restore paths.
    traffic = self.route_congestion_cap
    mode5_set_speed = self.current_driving_mode == 5 and (not self.CP.pcmCruise or self.speed_from_pcm != 1)
    if not mode5_set_speed:
      traffic.release_restriction("auto_mode_ended")
    elif CS.gearShifter != GearShifter.drive:
      traffic.release_restriction("left_drive")
    elif self._cruise_cancel_state:
      traffic.release_restriction("cruise_canceled")
    before_traffic_speed = float(v_cruise_kph)
    lead_recognized = self.congestion_lead.update(sm['radarState'].leadOne if self._carrot_lead_fresh else None,
                                                  time.monotonic())
    v_cruise_kph, traffic_action = traffic.update(
      before_traffic_speed, float(CS.vEgo) * CV.MS_TO_KPH, sm,
      engaged=(mode5_set_speed and CC.enabled and CS.cruiseState.available
               and CS.gearShifter == GearShifter.drive and CS.canValid
               and not CS.brakePressed and not CS.regenBraking
               and not self._cruise_cancel_state and self._activate_cruise >= 0),
      manual_speed_change=self._auto_mode_manual_speed_change,
      gas_pressed=CS.gasPressed,
      clear_target_kph=self._route_clear_target(CS), lead_recognized=lead_recognized,
      car_state=CS, now_s=time.monotonic(),
    )

    # Allow zero only when the selected target explicitly requests it.
    dynamic_min = 0 if v_cruise_kph == 0 else self._cruise_speed_min
    if CS.cruiseState.available and not self.cruise_state_available_last:
      self._lat_enabled = True
      if not traffic_action:
        v_cruise_kph = self.v_ego_kph_set
    requested_speed = float(v_cruise_kph)
    if mode5_set_speed:
      v_cruise_kph = traffic.limit_automatic_increase(
        requested_speed, float(self.v_cruise_kph_last), manual=self._auto_mode_manual_speed_change,
        limit_4a3=float(CS.navSpeedLimit), limit_4be=float(CS.speedLimit),
      )
    blocked_increase = v_cruise_kph < requested_speed

    if self._activate_cruise > 0:
      #self.events.append(EventName.buttonEnable)
      self._cruise_ready = False
    elif self._activate_cruise < 0:
      #self.events.append(EventName.buttonCancel)
      self._cruise_ready = True if self._activate_cruise == -2 else False

    if CS.cruiseState.available:
      if not self.CP.pcmCruise:
        # if stock cruise is completely disabled, then we can use our own set speed logic
        self.v_cruise_kph = np.clip(v_cruise_kph, dynamic_min, self._cruise_speed_max)
        self.v_cruise_cluster_kph = self.v_cruise_kph
      else:
        if self.speed_from_pcm == 1:
          self.v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
          self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH
        else:
          self.v_cruise_kph = np.clip(v_cruise_kph, 30, self._cruise_speed_max)
          self.v_cruise_cluster_kph = self.v_cruise_kph
    else:
      self.v_cruise_kph = np.clip(v_cruise_kph, dynamic_min, self._cruise_speed_max)
      self.v_cruise_cluster_kph = self.v_cruise_kph

    applied_speed = float(self.v_cruise_kph)
    if traffic_action:
      self._add_log(f"Auto traffic {traffic_action}: {self.v_cruise_kph_last:g} -> {applied_speed:g} km/h")

    # Notify from the applied speed. A road-limit event superseded by traffic
    # must not announce an increase or emit a second chime.
    if (mode5_set_speed and applied_speed != self.v_cruise_kph_last and not blocked_increase
        and not self._auto_mode_notification_sent and not self._auto_mode_manual_speed_change
        and CC.enabled and CS.cruiseState.available
        and CS.gearShifter == GearShifter.drive and CS.canValid
        and not CS.brakePressed and not CS.regenBraking and not self._cruise_cancel_state
        and self._activate_cruise >= 0):
      if traffic_action and (abs(applied_speed - before_traffic_speed) >= 0.5
                             or traffic_action in ("slow_restore", "clear")):
        self._auto_mode_chime()
      else:
        if self._auto_mode_notice_limit is not None and not traffic_action:
          self._add_log(f"Auto speed: {self._auto_mode_notice_limit:g} -> {applied_speed:g} km/h")
          self._auto_mode_prompt(f"오토 속도 변경: {int(self._auto_mode_notice_limit)}km/h 🔔")
        if self._auto_mode_automatic_target_change and not self._auto_mode_notification_sent:
          if not traffic_action:
            self._add_log(f"Auto target change: {self.v_cruise_kph_last:g} -> {applied_speed:g} km/h")
          self._auto_mode_chime()

    self._update_model_speed_request(CS, CC, sm)
    self._update_can_cruise_recovery(CS, CC, sm, driver_command=recovery_user_command or self._bluetooth_command is not None)
    self.cruise_state_available_last = CS.cruiseState.available
    self.enabled_last = CC.enabled

  def _model_speed_limit(self, CS):
    """The road limit an offer may reach (+10 %): in Auto Mode the one its set speed follows, otherwise the live one."""
    if self.current_driving_mode == 5 and CS.navDataValid and self._auto_pure_source(CS.navLinkClass):
      limit = self._auto_road_limit(CS.navSpeedLimit)
      if limit > 0:
        return limit
    # carrot-wip 5d3f83bd2/8ab916ca7: only a live road limit counts, 0 when it may be stale.
    return self._speed_up_limit

  def _update_model_speed_request(self, CS, CC, sm):
    """ApplyModelSpeed never changes the set speed by itself: it offers a higher one, and RES + takes it."""
    wanted = 0.0
    # Only while RES + would otherwise be the plain step up: then one press has one meaning.
    if (self.applyModelSpeed > 0.0 and not self._pause_auto_speed_up
        and CC.enabled and CS.cruiseState.available and CS.canValid
        and sm.alive['drivingModelData'] and CS.gearShifter == GearShifter.drive
        and not CS.standstill and not CS.cruiseState.standstill
        and not CS.gasPressed and not CS.brakePressed and not CS.regenBraking
        and not self._cruise_cancel_state and self._activate_cruise >= 0 and not self._cruise_ready
        and not self._paddle_decel_active and not self.carrot_cruise_active and self._soft_hold_active == 0
        and self._v_cruise_kph_at_brake <= self.v_cruise_kph
        and not (self.CP.pcmCruise and self.speed_from_pcm == 1)
        # Not against an announced camera, a speed section, or what Auto Mode holds down on purpose.
        and CS.mapSource != 2 and not (CS.navSectionValid and CS.navSectionActive)
        and not self.camera_pending and self.auto_sync_speed is None and self._carrot_restore_deferred_target is None
        and self.route_congestion_cap.automatic_cap_kph is None):
      # Never above what a camera, a curve or the navigation allows right now.
      wanted = min(self.model_v_kph * self.applyModelSpeed, self._model_speed_limit(CS) * 1.1,
                   self.desiredSpeed, self._cruise_speed_max)
    if self.model_speed_request.update(float(wanted), float(self.v_cruise_kph), button_held=self.button_cnt > 0):
      self._add_log(f"Model speed {self.model_speed_request.offer_kph:g} km/h: RES +")
      self._auto_mode_chime()

  def _update_can_cruise_recovery(self, CS, CC, sm, driver_command=False):
    now_s = time.monotonic()
    events = sm['onroadEvents']
    event_name = log.OnroadEvent.EventName
    transient = (event_name.canError, event_name.commIssue, event_name.commIssueAvgFreq,
                 event_name.locationdTemporaryError)
    events_fresh = (sm.valid['onroadEvents'] and sm.alive['onroadEvents']
                    and 0 <= now_s - sm.recv_time['onroadEvents'] <= 1.5)
    can_fault = (not CS.canValid and not CS.canTimeout and events_fresh
                 and any(e.name == event_name.canError for e in events))
    blocked = (CS.brakePressed or CS.gasPressed or CS.regenBraking or CS.steeringPressed
               or CS.doorOpen or CS.seatbeltUnlatched or CS.canTimeout
               or self._cruise_cancel_state or self.autoCruiseControl_cancel_timer > 0
               or any(e.userDisable or ((e.immediateDisable or e.softDisable) and e.name not in transient)
                      for e in events))
    driver_input = (driver_command or self.button_cnt > 0 or any(b.type != ButtonType.unknown for b in CS.buttonEvents)
                    or self._activate_cruise != 0)
    manual_enable = any(b.type in (ButtonType.accelCruise, ButtonType.decelCruise,
                                   ButtonType.resumeCruise, ButtonType.lfaButton)
                        for b in CS.buttonEvents)
    allowed = (self.can_error_cruise_resume and self.CP.brand == 'hyundai'
               and self.CP.flags & HyundaiFlags.CANFD and self.CP.openpilotLongitudinalControl
               and not self.CP.pcmCruise and not self.CP.passive
               and CS.gearShifter == GearShifter.drive and not CS.standstill
               and math.isfinite(CS.vEgo) and CS.vEgo > 0
               and self._lat_enabled and CS.latEnabled and CC.latActive and CS.cruiseState.available)
    panda_ok = bool(sm['pandaStates']) and all(not p.safetyRxChecksInvalid and not p.faults and not p.heartbeatLost
                                             for p in sm['pandaStates'])
    # onroadEvents is event-driven: a legitimate burst must not fail a 1 Hz frequency check.
    critical = ('selfdriveState', 'pandaStates', 'carControl', 'longitudinalPlan', 'radarState', 'modelV2')
    fresh = all(0 <= now_s - sm.recv_time[name] <= (0.25 if name == 'pandaStates' else 0.15)
                and (self.can_cruise_recovery.pending_since is None
                     or sm.recv_time[name] >= self.can_cruise_recovery.pending_since)
                for name in critical)
    ready = (CS.canValid and not CS.canTimeout and sm.all_checks(critical) and events_fresh and fresh
             and sm['selfdriveState'].engageable and not any(e.noEntry for e in events) and panda_ok)
    previous_status = self.can_cruise_recovery.status
    target = self.can_cruise_recovery.update(
      now_s=now_s, enabled=CC.enabled, set_speed_kph=self.v_cruise_kph,
      can_fault=can_fault, blocked=blocked, ready=ready, allowed=bool(allowed),
      driver_input=driver_input, manual_enable=manual_enable,
    )
    if target is not None:
      # This is a request through carSpecific/StateMachine, never a forced enabled state or a fake + button.
      self._activate_cruise = 1
      self._cruise_ready = False
      self.v_cruise_kph = self.v_cruise_cluster_kph = target
      self._add_log(f"CAN recovery requested: {target:.0f} km/h")
    elif self.can_cruise_recovery.status != previous_status:
      self._add_log(f"CAN recovery: {self.can_cruise_recovery.status}")

  def initialize_v_cruise(self, CS, experimental_mode: bool) -> None:
    return
    # initializing is handled by the PCM
    if self.CP.pcmCruise and self.speed_from_pcm == 1:
      return

    initial = V_CRUISE_INITIAL_EXPERIMENTAL_MODE if experimental_mode else CS.vEgoCluster * CV.MS_TO_KPH

    v_ego_kph = int(round(np.clip(CS.vEgoCluster * CV.MS_TO_KPH, initial, V_CRUISE_MAX)))
    print(CS.buttonEvents)
    if any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents): # and self.v_cruise_initialized:
      self.v_cruise_kph = max(self._v_cruise_kph_at_brake, v_ego_kph) if self._v_cruise_kph_at_brake > 0 else self.v_cruise_kph_last
      self._add_log(f"{self.v_cruise_kph},{self._v_cruise_kph_at_brake} Cruise resume")
    else:
      self.v_cruise_kph = v_ego_kph
      self._add_log(f"{self.v_cruise_kph} Cruise Set")

    self.v_cruise_kph = np.clip(self.v_cruise_kph, self._cruise_speed_min, self._cruise_speed_max)
    self.v_cruise_cluster_kph = self.v_cruise_kph

  def _read_bluetooth_command(self, CS, CC):
    """One remote button press as a cruise action, or None. The wheel buttons have priority.

    A remote is heard only while openpilot drives the cruise: a pressed, stuck or faulty button never engages it."""
    remote = self.bluetooth_commands.read(allowed=(CC.enabled and CS.canValid and CS.cruiseState.available
                                                   and CS.gearShifter == GearShifter.drive
                                                   and not CS.buttonEvents and self.button_cnt == 0))
    if remote is None or remote == 'none':
      return None
    if remote in ('accelCruiseLong', 'decelCruiseLong'):
      if self.bluetooth_commands.is_repeat and self.frame - self._bluetooth_long_frame < BLUETOOTH_LONG_STEP_FRAMES:
        return None
      self._bluetooth_long_frame = self.frame
    return remote

  def _prepare_buttons(self, CS, v_cruise_kph, remote=None):
    button_kph = v_cruise_kph
    button_type = 0
    buttonEvents = CS.buttonEvents
    if remote:
      if remote.endswith('Long') and remote[:-4] in REMOTE_BUTTONS:
        # One long-press step of the wheel button. No held state is left behind.
        button_type = getattr(ButtonType, remote[:-4])
        if button_type == ButtonType.accelCruise:
          button_kph += 30
        elif button_type == ButtonType.decelCruise:
          button_kph = max(self._cruise_speed_min, button_kph - 30) if button_kph > 0 else 0
        return button_kph, button_type, True
      if remote in REMOTE_BUTTONS:
        buttonEvents = [ButtonEvent.new_message(type=remote, pressed=True), ButtonEvent.new_message(type=remote, pressed=False)]

    SPEED_UP_UNIT = self._cruise_speed_unit_basic
    SPEED_DOWN_UNIT = self._cruise_speed_unit if self._cruise_button_mode in [1, 2, 3] else self._cruise_speed_unit_basic
    V_CRUISE_DELTA = 30  #크루즈버튼 롱클릭 변경 단위
    is_metric = self.is_metric

    # long press tracking
    if self.button_cnt > 0:
      self.button_cnt += 1

    for b in buttonEvents:
      bt = b.type

      # ▼▼▼ [삭제] 패들 즉시 반응 로직 6줄 삭제 (또는 주석 처리) ▼▼▼
      # if bt in [ButtonType.paddleLeft, ButtonType.paddleRight] and b.pressed:
      #   # Paddle: 즉시 이벤트 발생
      #   button_type = bt
      #   self.long_pressed = False
      #   self.button_cnt = 0
      #   continue
      # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

      # ▼▼▼ [수정] 아래 리스트에 패들 버튼 2개를 추가해 줍니다 ▼▼▼
      if b.pressed and self.button_cnt == 0 and bt in [
        ButtonType.accelCruise, ButtonType.decelCruise,
        ButtonType.gapAdjustCruise, ButtonType.cancel,
        ButtonType.lfaButton,
        ButtonType.paddleLeft, ButtonType.paddleRight  # <--- 추가됨!
      ]:

        self.button_cnt = 1
        self.button_prev = bt
        self.button_long_time = (
          self._cruise_button_long_delay if bt in [ButtonType.accelCruise, ButtonType.decelCruise] else self._cruise_button_long_delay + 30
        )

      elif not b.pressed and self.button_cnt > 0 and bt == self.button_prev:
        if bt == ButtonType.cancel:
          button_type = bt
        elif not self.long_pressed:
          if bt == ButtonType.accelCruise:
            unit = SPEED_UP_UNIT if is_metric else SPEED_UP_UNIT * CV.MPH_TO_KPH
            button_kph = math.ceil((button_kph + 0.01) / unit) * unit
          elif bt == ButtonType.decelCruise:
            unit = SPEED_DOWN_UNIT if is_metric else SPEED_DOWN_UNIT * CV.MPH_TO_KPH
            new_kph = math.floor((button_kph - 0.01) / unit) * unit
            # [수정] 짧게 누를 땐 평소처럼 최소 5km/h 방어 (이미 0이라면 0 유지)
            button_kph = max(self._cruise_speed_min, new_kph) if button_kph > 0 else 0
          button_type = bt
        self.long_pressed = False
        self.button_cnt = 0

    # Long press 처리
    if self.button_cnt > self.button_long_time:
      self.long_pressed = True
      bt = self.button_prev

      if bt in [ButtonType.accelCruise, ButtonType.decelCruise]:
        # 1초(100프레임) 주기마다 계속해서 속도가 조절되도록 변경
        if (self.button_cnt - self.button_long_time) % 100 == 1:
          if bt == ButtonType.accelCruise:
            button_kph += 30
          else:
            new_kph = button_kph - 30
            # [수정] 일반 롱프레스 시에도 무조건 최소 5km/h 방어
            button_kph = max(self._cruise_speed_min, new_kph) if button_kph > 0 else 0
          button_type = bt

        # [우회 핵심] 딱 3초(300프레임) 입력되는 순간에만 방어막 뚫고 0 세팅!
        if self.button_cnt == 300 and bt == ButtonType.decelCruise:
          button_kph = 0
          button_type = bt

      else:
        if self.button_cnt == self.button_long_time + 1:
          button_type = bt

    return button_kph, button_type, self.long_pressed

  def _carrot_command(self, v_cruise_kph, button_type, long_pressed):
    if self.carrot_cmd_index_last != self.carrot_cmd_index:
      self.carrot_cmd_index_last = self.carrot_cmd_index
      print(f"Carrot command(cruise.py): {self.carrot_cmd} {self.carrot_arg}")
      if self.carrot_cmd == "CRUISE":
        if self.carrot_arg == "OFF":
          self._cruise_control(-2, -1, "Cruise off (carrot command)")
        elif self.carrot_arg == "ON":
          self._cruise_control(1, -1, "Cruise on (carrot command)")
        elif self.carrot_arg == "GO":
          if button_type == 0:
            button_type = ButtonType.accelCruise
            long_pressed = False
            self._add_log("Cruise accelCruise (carrot command)")
        elif self.carrot_arg == "STOP":
          v_cruise_kph = 5
          self._add_log("Cruise stop (carrot command)")

      elif self.carrot_cmd == "SPEED":
        if self.carrot_arg == "UP":
          v_cruise_kph = v_cruise_kph + 5 if self.current_driving_mode == 5 else self._auto_speed_up(v_cruise_kph)
          self._add_log("Cruise speed up (carrot command)")
        elif self.carrot_arg == "DOWN":
          if v_cruise_kph > 20: #이부분 20에서 10으로 수정
            v_cruise_kph -= 10
            self._add_log("Cruise speed downup (carrot command)")
        else:
          speed_kph = int(self.carrot_arg)
          if 0 < speed_kph < 200:
            v_cruise_kph = speed_kph
            self._add_log(f"Cruise speed set to {v_cruise_kph} (carrot command)")

    return v_cruise_kph, button_type, long_pressed

  def _toggle_atc_enabled(self):
    # Change only the effective ATC state; preserve configured mode (0..3).
    self._atc_toggle_enabled = not self._atc_toggle_enabled
    self.params.put_bool_nonblocking("AutoTurnControlEnabled", self._atc_toggle_enabled)
    configured_mode = self.params.get_int("AutoTurnControl")
    if self._atc_toggle_enabled and configured_mode == 0 and self.params.get_int("AutoOvertake") > 0:
      self._add_log("ATC OFF / OVT ON")
    else:
      self._add_log(f"ATC {'ON' if self._atc_toggle_enabled and configured_mode > 0 else 'OFF'}")

  def _update_cruise_buttons(self, CS, CC, v_cruise_kph, *, defer_auto_notice=False):
    if self.frame % 10 == 0:
      self.current_driving_mode = self.params.get_int("MyDrivingMode")
    remote = self._bluetooth_command = self._read_bluetooth_command(CS, CC)
    button_kph, button_type, long_pressed = self._prepare_buttons(CS, v_cruise_kph, remote)

    # Preserve the physical input before remote commands and restore actions
    # translate buttons. Only a real +/- action may teach the auto offset.
    # A Bluetooth remote's +/- is the driver's own choice, like the wheel buttons.
    physical_speed_button = button_type in (ButtonType.accelCruise, ButtonType.decelCruise)
    remote_speed_command = (self.carrot_cmd_index != self.carrot_cmd_index_last
                            and (self.carrot_cmd == "SPEED" or (self.carrot_cmd == "CRUISE" and self.carrot_arg == "GO")))
    auto_restore_speed = None
    automatic_carrot_restore_target = None
    lfa_carrot_restored = False
    carrot_restore_button = False
    model_speed_taken = False

    v_cruise_kph, button_type, long_pressed = self._carrot_command(v_cruise_kph, button_type, long_pressed)

    self.button_type_pressed = button_type  # ▼▼▼ [핵심 추가] 오토모드 오프셋 조절을 위해 눌린 버튼 기억 ▼▼▼

    # ▼▼▼ [추가] 당근크루즈 상태에서 LFA 버튼을 누르면 '+' 버튼처럼 작동하게 치환 ▼▼▼
    carrot_toggle = remote == 'carrotCruise'  # the remote's own Carrot Cruise button works like the LFA button in mode 2
    if carrot_toggle or (not long_pressed and button_type == ButtonType.lfaButton and getattr(self, '_lfa_button_mode', 0) == 2):
      if getattr(self, 'carrot_cruise_active', False):
        saved_speed = self._carrot_cruise_saved_op_speed
        if saved_speed is not None:
          auto_restore_speed = v_cruise_kph
          automatic_carrot_restore_target = saved_speed
          v_cruise_kph = max(v_cruise_kph, saved_speed)
          button_kph = v_cruise_kph
        self._carrot_cruise_saved_op_speed = None
        self._v_cruise_kph_at_brake = 0
        self.carrot_cruise_active = False
        lfa_carrot_restored = True
        carrot_restore_button = True
        button_type = ButtonType.accelCruise
        self._add_log("Carrot Cruise OFF & Restore Speed (LFA toggle)")
      elif carrot_toggle:
        self.carrot_cruise_active = True
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

    if button_type in [ButtonType.accelCruise, ButtonType.decelCruise]:
      self._paddle_decel_active = False
      if self.autoCruiseControl_cancel_timer > 0:
        self._add_log(f"AutoCruiseControl cancel timer RESET {button_type}")
        self.autoCruiseControl_cancel_timer = 0
      if self._cruise_cancel_state:
        self._add_log(f"Cruise Cancel state RESET {button_type}")
        self._cruise_cancel_state = False

    if not long_pressed:
      if button_type == ButtonType.accelCruise:
        self._lat_enabled = True
        self._pause_auto_speed_up = False
        if lfa_carrot_restored:
          # LFA has already restored the target; it is not an extra '+'.
          self._soft_hold_active = 0
        elif self.carrot_cruise_active:
          self._soft_hold_active = 0
          saved_speed = self._carrot_cruise_saved_op_speed
          if saved_speed is not None:
            auto_restore_speed = v_cruise_kph
            automatic_carrot_restore_target = saved_speed
            v_cruise_kph = max(v_cruise_kph, saved_speed)
          # A '+' restore is not a new manual set-speed choice. Preserve
          # high-speed 4A3 selection and don't teach a new auto offset.
          carrot_restore_button = True
          # Never fall back to a possibly stale brake backup in Carrot Cruise.
          self._carrot_cruise_saved_op_speed = None
          self._v_cruise_kph_at_brake = 0
          self.carrot_cruise_active = False
        elif self._soft_hold_active > 0:
          self._soft_hold_active = 0
        elif self._v_cruise_kph_at_brake > 0 and v_cruise_kph < self._v_cruise_kph_at_brake:
          auto_restore_speed = v_cruise_kph
          v_cruise_kph = self._v_cruise_kph_at_brake
          self._v_cruise_kph_at_brake = 0
          self.carrot_cruise_active = False
        elif self._cruise_ready or not CC.enabled or CS.cruiseState.standstill or self.carrot_cruise_active:

          # 최초 작동 시 제한속도 +10 로직
          if not CC.enabled and getattr(self, 'is_first_activation', True):
            self.is_first_activation = False
            if self.nRoadLimitSpeed > 0:
              v_cruise_kph = self.nRoadLimitSpeed + 10
            else:
              v_cruise_kph = 50

          if False:
            road_limit_kph = self.nRoadLimitSpeed * self.autoSpeedUptoRoadSpeedLimit
            if road_limit_kph > 1.0:
              v_cruise_kph = max(v_cruise_kph, road_limit_kph)

        elif physical_speed_button and (offer := self.model_speed_request.take()):
          v_cruise_kph = offer
          model_speed_taken = True
          self._add_log(f"Model speed {offer:g} km/h approved")
        elif self._cruise_button_mode in [0, 1]:
          v_cruise_kph = button_kph
        else:
          # ▼▼▼ [수정] v_cruise_kph 대신 증가된 속도인 button_kph를 넣어야 정확히 올라갑니다! ▼▼▼
          v_cruise_kph = self._v_cruise_desired(CS, button_kph)
        self.carrot_cruise_active = False

      elif button_type == ButtonType.decelCruise:
        self._lat_enabled = True
        self._pause_auto_speed_up = True

        if self.carrot_cruise_active:
          self.carrot_cruise_active = False
          v_cruise_kph = max(self.v_ego_kph_set, self._cruise_speed_min)
          self._add_log("Carrot Cruise OFF & Set to current speed")
        else:
          if self._soft_hold_active > 0:
            self._cruise_control(-1, -1, "Cruise off,softhold mode (decelCruise)")
          elif self._cruise_ready:
            self._paddle_decel_active = True
            pass
          elif not CC.enabled:
            v_cruise_kph = max(self.v_ego_kph_set, self._cruise_speed_min)
            self.is_first_activation = False
          elif self.v_ego_kph_set > v_cruise_kph + 2 and self._cruise_button_mode in [2, 3]:
            v_cruise_kph = max(self.v_ego_kph_set, self._cruise_speed_min)
          elif self._cruise_button_mode in [0, 1]:
            v_cruise_kph = button_kph
          elif self.v_ego_kph_set < 1.0:
            self.carrot_cruise_active = True
          elif self.v_ego_kph_set > self._cruise_speed_min and v_cruise_kph > self.v_ego_kph_set:
            v_cruise_kph = self.v_ego_kph_set
          else:
            self.carrot_cruise_active = True

        self._v_cruise_kph_at_brake = 0

      elif button_type == ButtonType.gapAdjustCruise:
        # carrot-wip 8a679162c: the driver may shorten the gap cycle (CruiseGapLevels) under openpilot long.
        # carrot-wip 08a12dedb: openpilot long cycles its own gap; stock ACC still follows the car's gap.
        longitudinalPersonalityMax = supported_gap_levels(self.params.get_int("LongitudinalPersonalityMax"))
        gap_levels = cruise_gap_levels(self.params.get_int("CruiseGapLevels"), longitudinalPersonalityMax)
        if not self.CP.openpilotLongitudinalControl:
          gap_levels = longitudinalPersonalityMax
        if self.CP.openpilotLongitudinalControl or CS.pcmCruiseGap == 0 or gap_levels < longitudinalPersonalityMax:
          personality = next_gap_personality(self.params.get_int('LongitudinalPersonality'), gap_levels, longitudinalPersonalityMax)
        else:
          personality = int(np.clip(CS.pcmCruiseGap - 1, 0, longitudinalPersonalityMax - 1))
        self.params.put_int_nonblocking('LongitudinalPersonality', personality)
      elif button_type == ButtonType.lfaButton:
        if self._lfa_button_mode == 0:
          self._lat_enabled = not self._lat_enabled
          self._add_log("Lateral " + "enabled" if self._lat_enabled else "disabled")
        elif self._lfa_button_mode == 2:
          self.carrot_cruise_active = True
        else:
          if False:
            self._paddle_decel_active = False
          else:
            self._paddle_decel_active = True
      elif button_type == ButtonType.cancel:
        self._paddle_decel_active = False
        if self._cancel_button_mode in [1]:
          self._lat_enabled = False
          self._add_log("Lateral " + "enabled" if self._lat_enabled else "disabled")
        self._cruise_cancel_state = True
        self.carrot_cruise_active = False
    else:
      if button_type == ButtonType.accelCruise:
        v_cruise_kph = button_kph
        self._v_cruise_kph_at_brake = 0
      elif button_type == ButtonType.decelCruise:
        self._pause_auto_speed_up = True
        v_cruise_kph = button_kph
        self._v_cruise_kph_at_brake = 0
        if v_cruise_kph == 0:
          self.carrot_cruise_active = False # [수정] 0일 땐 타력주행 방어 로직과 충돌 차단
      elif button_type == ButtonType.gapAdjustCruise:
        current_mode = self.params.get_int("MyDrivingMode")
        new_mode = 5 if current_mode == 3 else 3
        self.params.put_int_nonblocking("MyDrivingMode", new_mode)
        self.current_driving_mode = new_mode
        if current_mode == 5 and new_mode == 3:
          # This callback runs only once at the long-press threshold.
          # A dedicated event plays tici_disengaged.wav, never the ordinary
          # auto speed-change bell; no new navigation text is displayed.
          self._auto_mode_off_chime()

      elif button_type == ButtonType.lfaButton:
        # A long press generates one event; short-press behavior is unchanged.
        self._toggle_atc_enabled()

      elif button_type == ButtonType.cancel:
        self._cruise_cancel_state = True
        self._lat_enabled = False
        self._paddle_decel_active = False
        self.carrot_cruise_active = False
        self._add_log("Lateral " + "enabled" if self._lat_enabled else "disabled")

    if remote == 'paddleDecel':
      self._cruise_control(-2, -1, "Cruise off & Ready (Bluetooth paddle)")
      self._paddle_decel_active = True
    elif self._paddle_mode > 0 and button_type in [ButtonType.paddleLeft, ButtonType.paddleRight]:
      if long_pressed:
        self._paddle_decel_active = False
      else:
        if self._paddle_mode == 3:
          self.carrot_cruise_active = True
        else:
          self._cruise_control(-2, -1, "Cruise off & Ready (paddle)")
          if self._paddle_mode == 2:
            self._paddle_decel_active = True

    elif self._paddle_decel_active:
      if not CC.enabled:
        self._cruise_control(1, -1, "Cruise on (paddle decel)")

    if not hasattr(self, 'prev_carrot_active'):
      self.prev_carrot_active = False

    # Braking cancels Carrot Cruise, but must not replace the saved OpenPilot
    # target with the zero vehicle/coast speed. This only restores the stored
    # setpoint; it never requests cruise engagement or vehicle acceleration.
    if not self.carrot_cruise_active and self.prev_carrot_active:
      if CS.brakePressed and button_type == 0 and self._carrot_cruise_saved_op_speed is not None:
        v_cruise_kph = self._carrot_cruise_saved_op_speed
      self._carrot_cruise_saved_op_speed = None

    if getattr(self, 'carrot_cruise_active', False) and not self.prev_carrot_active:
      # Capture the previous OpenPilot v_cruise, not cluster SCC speed or vEgo.
      # An unset/zero setpoint must never be replaced with a guessed speed.
      previous_op_speed = float(self.v_cruise_kph)
      self._carrot_cruise_saved_op_speed = (previous_op_speed if
        math.isfinite(previous_op_speed) and 0 < previous_op_speed <= self._cruise_speed_max
        and previous_op_speed != V_CRUISE_UNSET else None)
      self.carrot_cruise_min_timer = 500  # 5 seconds at 100 Hz
      self.stationary_lead_timer = 0
      self.target_speed_reach_timer = 0

    # ==============================================================
    # ▼ [통합 복귀 로직] 가속 페달, 정지차량 5초, 목표속도 5초 도달 시
    # 당근크루즈 자동 해제 및 기존 속도(오토모드 완벽 동기화) 복귀
    # ==============================================================
    # ==============================================================
    if getattr(self, 'carrot_cruise_active', False):
      # ▼▼▼ [추가] 5초 타이머 차감 ▼▼▼
      if self.carrot_cruise_min_timer > 0:
        self.carrot_cruise_min_timer -= 1

      restore_triggered = False
      restore_reason = ""

      if not hasattr(self, 'stationary_lead_timer'):
        self.stationary_lead_timer = 0
      if not hasattr(self, 'target_speed_reach_timer'):
        self.target_speed_reach_timer = 0

      # 1. 가속 페달 개입
      if CS.gasPressed:
        restore_triggered = True
        restore_reason = "Gas Override"

      # 2. 전방 정지차량 5초 연속 감지
      elif (CC.enabled and getattr(self, "_carrot_lead_fresh", False)
            and 0 < self.d_rel <= 20 and self.v_lead_kph < 3
            and CS.vEgo < 0.5):
        # Require ego standstill and a fresh, nearby radar lead. A distant
        # static object while moving must never trigger high-speed restore.
        self.stationary_lead_timer += 1
        if self.stationary_lead_timer >= 500:  # 5초
          restore_triggered = True
          restore_reason = "Stationary 5s"
      else:
        self.stationary_lead_timer = 0

      # 3. 오직 'VTRUN' (비전 곡률 감속) 목표 속도 도달 시 즉시 복귀 (1초 대기 없음)
      if not restore_triggered:
        current_source = getattr(self, 'desiredSource', '')
        is_vturn_decel = (current_source == "VTRUN")

        if is_vturn_decel and self.desiredSpeed < 70 and self.v_ego_kph_set <= self.desiredSpeed + 1 and self.v_ego_kph_set <= 60:
          restore_triggered = True
          restore_reason = f"VTRUN Speed {self.desiredSpeed} Reached"
        elif (not is_vturn_decel and 0 < abs(self.vturn_speed) < 70
              and self.v_ego_kph_set <= abs(self.vturn_speed) + 1
              and self.v_ego_kph_set <= 60 and self.frame % 500 == 0):
          # A lower MODEL/camera/turn target has priority over VTRUN.
          # Do not restore early: log which competing source holds the coast.
          self._add_log(f"Carrot VTRUN return held by {current_source}: {self.desiredSpeed} km/h")

      # 🚀 복귀 트리거 발동
      if restore_triggered:
        # ▼▼▼ [수정] 가속 페달(Gas Override) 개입 시 5초 타이머 무시하고 즉시 해제! ▼▼▼
        if self.carrot_cruise_min_timer > 0 and restore_reason != "Gas Override":
          restore_triggered = False
        else:
          self.carrot_cruise_active = False
          self.stationary_lead_timer = 0
          self.target_speed_reach_timer = 0

          # Restore the OpenPilot setpoint captured before entering Carrot
          # Cruise. Never source it from the live (possibly zero) coast speed.
          saved_speed = self._carrot_cruise_saved_op_speed
          if saved_speed is not None:
            auto_restore_speed = v_cruise_kph
            automatic_carrot_restore_target = saved_speed
            v_cruise_kph = max(v_cruise_kph, saved_speed)
          self._carrot_cruise_saved_op_speed = None
          self._v_cruise_kph_at_brake = 0

          self._add_log(f"Carrot Cruise OFF & Restore ({restore_reason})")
    else:
      self.stationary_lead_timer = 0
      self.target_speed_reach_timer = 0
    # ==============================================================

    # Record the FINAL cruise state (after automatic exit), otherwise a
    # re-entry on the next update can miss its new backup capture.
    self.prev_carrot_active = self.carrot_cruise_active

    # Apply mode 5 after the ordinary button/pedal handling so learning uses
    # the actual selected speed, and legacy auto-speed calculations cannot
    # overwrite camera/road-limit decisions afterwards.
    before_state_speed = v_cruise_kph
    v_cruise_kph = self._update_cruise_state(CS, CC, v_cruise_kph)
    if remote in ('cancel', 'cancelLong'):
      self._cruise_control(BLUETOOTH_CANCEL, -1, "Cruise off (Bluetooth cancel)", manual=True)
    if self.current_driving_mode == 5:
      pedal_speed_change = CS.gasPressed and v_cruise_kph != before_state_speed
      # A Carrot return via '+', LFA, remote GO or gas restores a backup.
      # An explicit remote SPEED command still chooses a new setpoint.
      auto_returning = automatic_carrot_restore_target is not None
      # An approved model speed is the driver's choice for this road only: it teaches no offset.
      real_speed_choice = physical_speed_button and not carrot_restore_button and not model_speed_taken
      remote_speed_choice = remote_speed_command and not (carrot_restore_button and self.carrot_cmd == "CRUISE")
      self._auto_mode_manual_speed_change = (real_speed_choice or remote_speed_choice or model_speed_taken
                                             or (pedal_speed_change and not auto_returning))
      automatic_target = self._update_auto_mode(
        CS, CC, v_cruise_kph, physical_speed_button=real_speed_choice,
        manual_speed_change=self._auto_mode_manual_speed_change,
        restore_speed=auto_restore_speed,
        automatic_carrot_restore_target=automatic_carrot_restore_target,
        defer_auto_notice=defer_auto_notice,
      )
      # Compare the policy output with the speed after driver/button and
      # ordinary cruise-state handling. Do not treat those manual changes as
      # automatic mode-5 decisions.
      self._auto_mode_automatic_target_change = (
        not self._auto_mode_manual_speed_change and math.isfinite(automatic_target)
        and math.isfinite(v_cruise_kph) and abs(automatic_target - v_cruise_kph) >= 0.5
      )
      return automatic_target
    self._auto_mode_manual_speed_change = False
    self._auto_mode_active_last = False
    self._reset_auto_mode_session()
    return self._auto_speed_up(v_cruise_kph)

  def _reset_auto_mode_session(self):
    self.auto_prev_limit = 0
    self._carrot_auto_shadow_target = None
    self._carrot_restore_deferred_target = None
    self.auto_source_high = None
    self.auto_mode_needs_sync = True
    self.auto_sync_speed = None
    self.auto_baseline_pending = False
    self.auto_can_resume = False
    self.camera_pending = False
    self.auto_camera_override = False
    self.auto_camera_seen = False
    self.auto_camera_section_seen = False
    self.auto_camera_prepass_done = False
    self.auto_camera_release_frames = 0
    self.auto_camera_hold_reason = None
    self.auto_engage_timer = 0
    self.memorized_nav_limit = 0
    self.nav_limit_timer = 0

  @staticmethod
  def _auto_road_limit(value):
    return float(value) if math.isfinite(value) and 30 <= value <= 160 else 0.0

  def _hda_camera_decel_complete(self, CS, CC, raw_limit):
    """Has the live HDA camera deceleration reached its final target for this 4A3 camera?

    Returns (complete, hold_reason, final_target_kph); hold_reason is None when complete.

    Evidence is the HDA control itself, never the camera distance: the fresh
    carrotMan HDA source (xSpdType 1) publishes desiredSpeed == int(limit * factor)
    only in its final plateau (CarrotServ.calculate_current_speed), which also
    rules out a lead car or curve target. 4BE and the distances stay inputs of
    HDA's own deceleration; on EV6 they are often missing or stale before the
    camera, so they must not decide here.
    """
    if not self.CP.openpilotLongitudinalControl or not CC.longActive:
      return False, AUTO_CAMERA_HOLD_LONG, 0.0
    if not (math.isfinite(raw_limit) and 30 <= raw_limit <= 160):
      return False, AUTO_CAMERA_HOLD_4A3, 0.0
    snapshot = self._hda_camera_snapshot
    if snapshot is None:
      return False, AUTO_CAMERA_HOLD_HDA, 0.0

    hda_limit, _hda_distance, hda_desired = snapshot
    factor = self.autoNaviSpeedSafetyFactor
    ego_kph = CS.vEgo * CV.MS_TO_KPH
    if not all(math.isfinite(v) for v in (hda_limit, hda_desired, factor, ego_kph)):
      return False, AUTO_CAMERA_HOLD_HDA, 0.0
    # HDA must decelerate at least down to this camera's own target. An HDA
    # limit above the 4A3 camera limit is not this camera's deceleration.
    if not 0.8 <= factor <= 1.2 or not 30 <= hda_limit <= raw_limit:
      return False, AUTO_CAMERA_HOLD_HDA, 0.0

    final_kph = hda_limit * factor
    if hda_desired != int(final_kph) or not 0 < ego_kph <= final_kph + 1e-3:
      return False, AUTO_CAMERA_HOLD_TARGET, final_kph
    return True, None, final_kph

  def _auto_camera_log(self, text, **fields):
    # The HUD line can be replaced later in the same cycle; cloudlog keeps it in the rlog.
    self._add_log(text)
    cloudlog.event("auto_camera_hold", text=text, **fields)

  def _update_auto_camera_hold_reason(self, reason, CS, raw_limit, final_kph, v_cruise_kph):
    """Log a hold reason only when it changes, never every frame."""
    if reason is None or reason == getattr(self, "auto_camera_hold_reason", None):
      return
    self.auto_camera_hold_reason = reason
    ego_kph = CS.vEgo * CV.MS_TO_KPH
    detail = f"4A3 {raw_limit:g}, HDA target {final_kph:.1f}, ego {ego_kph:.1f}, set {float(v_cruise_kph):g} km/h"
    self._auto_camera_log(
      f"Auto camera hold: {reason} ({detail})",
      reason=reason, map_source=int(CS.mapSource), limit_4a3=float(raw_limit),
      hda_target_kph=float(final_kph), ego_kph=float(ego_kph), v_cruise_kph=float(v_cruise_kph),
      released=False, done=bool(getattr(self, "auto_camera_prepass_done", False)))

  def _auto_pure_source(self, link_class):
    """Mode-5 road limit source: True 4A3, False the 4BE-mixed limit, None unknown.

    AutoModeOption 1 (as before): 4A3 on the mainline, the mixed limit on IC/JC and the driver's reference
    (auto_source_high) on unclassified roads. 2: 4A3 on every road. 3: as 1, but IC/JC use 4A3 too.
    4: as 2, but nothing changes on an IC/JC ramp (_auto_on_ramp).
    The on-screen LIMIT does not depend on this: it shows the carstate limit mixed from 4A3 and 4BE.
    """
    option = getattr(self, "auto_mode_option", 1)
    if option in (2, 4) or link_class == 1 or (option == 3 and link_class in (2, 3)):
      return True
    if link_class in (2, 3):
      return False
    return self.auto_source_high

  def _auto_on_ramp(self, CS):
    """AutoModeOption 4: on an IC/JC ramp Auto Mode leaves the set speed alone."""
    return getattr(self, "auto_mode_option", 1) == 4 and CS.navLinkClass in (2, 3)

  def _route_clear_target(self, CS):
    """Fresh posted limit + saved mode-5 offset, only when return is safe.

    Use the same 4A3 (mainline) / 4BE (IC/JC) source as normal Auto Mode.
    A stale/unknown limit, camera, speed section or Carrot Cruise hold
    cannot be overridden by a good-color route observation.
    """
    if (not CS.canValid or not getattr(CS, "navDataValid", False)
        or CS.gasPressed or self.carrot_cruise_active or self.camera_pending
        or self.auto_sync_speed is not None
        or self._carrot_restore_deferred_target is not None
        or CS.mapSource == 2 or self._auto_on_ramp(CS)
        or (getattr(CS, "navSectionValid", False) and getattr(CS, "navSectionActive", False))
        or (CS.navTollExist == 1 and CS.navLinkClass == 1)):
      return None

    pure = self._auto_pure_source(CS.navLinkClass)
    if pure is None:
      return None  # Unknown road class: never guess a restore limit.

    if pure:
      limit = self._auto_road_limit(CS.navSpeedLimit)
    elif getattr(CS, "speedLimitDataValid", False):
      limit = self._auto_road_limit(CS.speedLimit)
    else:
      return None

    if limit <= 0:
      return None
    return min(110.0, limit + max(0.0, self.auto_speed_offset))

  def _auto_mode_prompt(self, text):
    # CarrotServ consumes the text and emits one audio10 chime.
    # Mark this cycle before the direct-chime fallback is considered.
    try:
      with open("/dev/shm/carrot_prompt_text", "w") as f:
        f.write(text)
      self._auto_mode_notification_sent = True
    except OSError:
      pass

  def _auto_mode_chime(self):
    # Reuse the existing CarrotPlanner audio10 event, without adding
    # navigation text or another audio source.
    try:
      with open("/dev/shm/carrot_prompt", "w"):
        pass
      self._auto_mode_notification_sent = True
    except OSError:
      pass

  @staticmethod
  def _auto_mode_off_chime():
    # CarrotPlanner translates this one-shot marker to EventName.audio0,
    # whose existing soundd mapping plays tici_disengaged.wav once.
    try:
      with open("/dev/shm/carrot_auto_mode_off", "w"):
        pass
    except OSError:
      pass

  def _update_auto_mode(self, CS, CC, v_cruise_kph, *, physical_speed_button,
                        manual_speed_change, restore_speed, automatic_carrot_restore_target=None,
                        defer_auto_notice=False):
    # The real setpoint is deliberately held at/below vehicle speed in Carrot
    # Cruise. Separately advance the regular mode-5 setpoint so road-limit
    # changes during the coast are not lost when it automatically disengages.
    shadow_target = getattr(self, "_carrot_auto_shadow_target", None)
    if manual_speed_change and automatic_carrot_restore_target is None:
      # An actual driver speed choice (+/- outside the return action, or
      # remote SPEED) cancels a deferred camera restore.
      self._carrot_restore_deferred_target = None
    if self.carrot_cruise_active:
      if shadow_target is None:
        saved = self._carrot_cruise_saved_op_speed
        shadow_target = saved if saved is not None else v_cruise_kph
      if manual_speed_change:
        # Explicit driver/remote speed choices take precedence over a shadow.
        shadow_target = v_cruise_kph
      updated_target = self._update_auto_mode_target(
        CS, CC, shadow_target, physical_speed_button=physical_speed_button,
        manual_speed_change=manual_speed_change, restore_speed=None,
        automatic_carrot_restore_target=None,
        defer_auto_notice=defer_auto_notice,
      )
      if self._auto_mode_active_last:
        self._carrot_auto_shadow_target = updated_target
      return min(v_cruise_kph, updated_target)

    if automatic_carrot_restore_target is not None:
      # A zero coast setpoint at standstill is not a valid camera/safety speed
      # cap; do not retain zero as auto_sync_speed after Carrot Cruise ends.
      # Independent obstacle and navigation speed limits remain in effect.
      if restore_speed is not None and restore_speed <= 0:
        restore_speed = None
      # The last mode-5 target is authoritative on an automatic return,
      # including verified road-limit changes during the coast.
      if shadow_target is not None:
        v_cruise_kph = shadow_target
      # The lower coasting speed must not cap a normal automatic restore.
      # Keep the safety hold path for camera/section/coasting states.
      section_active = bool(getattr(CS, "navSectionValid", False)
                            and getattr(CS, "navSectionActive", False))
      toll_active = (getattr(CS, "navTollExist", 0) == 1
                     and getattr(CS, "navLinkClass", 0) == 1)
      camera_active = getattr(CS, "mapSource", 0) == 2
      nav_valid = bool(CS.canValid and getattr(CS, "navDataValid", False))
      if (self.camera_pending or (nav_valid and camera_active and not section_active
                                  and not self.auto_camera_override)):
        # The lower coasting speed remains a temporary camera hold; retain
        # the independent auto-mode target so it can recover after clearance.
        if math.isfinite(v_cruise_kph) and v_cruise_kph > 0:
          self._carrot_restore_deferred_target = v_cruise_kph
        # The hold keeps the set speed at the camera's 4A3 limit, never below it: the coast may have ended far
        # under the camera limit (a turn, a queue), and that speed is no camera target. Drive 00000da7: an LFA
        # coast from 70 slowed to 14 km/h in traffic 360 m before a 4A3 60 camera; the gas exit 13 s later held
        # the set speed at 14 km/h for 25 s until the driver canceled. Never above the auto-mode target, and an
        # unknown 4A3 limit keeps the coast speed as before.
        camera_limit = (self._auto_road_limit(getattr(CS, "navSpeedLimit", 0))
                        if nav_valid and camera_active else 0.0)
        if (restore_speed is not None and camera_limit > restore_speed
            and math.isfinite(v_cruise_kph) and v_cruise_kph > 0):
          restore_speed = max(restore_speed, min(camera_limit, v_cruise_kph))
      if ((nav_valid and not (camera_active or section_active or toll_active))
          or (not nav_valid and not self.camera_pending)):
        restore_speed = None

    # An automatic return that occurred during a camera warning must not
    # become a permanent low cruise setting when the warning clears.
    deferred = getattr(self, "_carrot_restore_deferred_target", None)
    if deferred is not None and not self.carrot_cruise_active and automatic_carrot_restore_target is None:
      # Do not release a higher target on an unknown 4BE source either.
      use_mixed = not self._auto_pure_source(getattr(CS, "navLinkClass", 0))
      selected_limit = (self._auto_road_limit(getattr(CS, "speedLimit", 0))
                        if use_mixed and getattr(CS, "speedLimitDataValid", False)
                        else self._auto_road_limit(getattr(CS, "navSpeedLimit", 0)) if not use_mixed else 0)
      fresh = bool(CS.canValid and getattr(CS, "navDataValid", False)
                   and selected_limit > 0)
      section_active = bool(getattr(CS, "navSectionValid", False)
                            and getattr(CS, "navSectionActive", False))
      toll_active = getattr(CS, "navTollExist", 0) == 1 and getattr(CS, "navLinkClass", 0) == 1
      if fresh and getattr(CS, "mapSource", 0) != 2 and not section_active and not toll_active and not CS.gasPressed:
        v_cruise_kph = deferred
        self._carrot_restore_deferred_target = None
        # Never use the old coasting speed as the source for the next road
        # limit calculation. A verified camera clear may resync on its own.
        self.auto_sync_speed = None
        self.auto_mode_needs_sync = False
        restore_speed = None
        self._add_log(f"Carrot Cruise deferred restore released: {deferred:g} km/h")

    self._carrot_auto_shadow_target = None
    return self._update_auto_mode_target(
      CS, CC, v_cruise_kph, physical_speed_button=physical_speed_button,
      manual_speed_change=manual_speed_change, restore_speed=restore_speed,
      automatic_carrot_restore_target=automatic_carrot_restore_target,
      defer_auto_notice=defer_auto_notice,
    )

  def _update_auto_mode_target(self, CS, CC, v_cruise_kph, *, physical_speed_button,
                               manual_speed_change, restore_speed, automatic_carrot_restore_target=None,
                               defer_auto_notice=False):
    cancel_held = ((self.button_prev == ButtonType.cancel and self.button_cnt > 0)
                   or any(b.type == ButtonType.cancel and b.pressed for b in CS.buttonEvents))
    if (not CC.enabled or CS.gearShifter != GearShifter.drive or not CS.cruiseState.available
        or CS.brakePressed or CS.regenBraking or cancel_held or self._cruise_cancel_state or self._activate_cruise < 0):
      self._auto_mode_active_last = False
      self._reset_auto_mode_session()
      return v_cruise_kph

    if not self._auto_mode_active_last or not self.enabled_last:
      self._reset_auto_mode_session()
      self._auto_mode_active_last = True
      self.auto_engage_timer = 150 if not self.enabled_last else 0
      # CAN recovery has already chosen the prior trusted set speed. Keep
      # that contract; a later road-limit change can resume normal tracking.
      self.auto_can_resume = self.can_cruise_recovery.status == "requested"
    elif self.auto_engage_timer > 0:
      self.auto_engage_timer -= 1

    if restore_speed is not None:
      self.auto_mode_needs_sync = True
      self.auto_sync_speed = restore_speed

    # Physical input remains authoritative even when navigation is unknown.
    if manual_speed_change and restore_speed is None and (automatic_carrot_restore_target is None or physical_speed_button):
      self.auto_mode_needs_sync = False
      self.auto_sync_speed = None
      self.auto_baseline_pending = True
    if physical_speed_button and CS.mapSource == 2:
      self.auto_camera_override = True
    self.nav_limit_timer = max(0, self.nav_limit_timer - 1)

    # canValid alone does not validate optional cached navigation messages.
    # Unknown navigation must neither change speed nor consume a road event.
    if not CS.canValid or not getattr(CS, 'navDataValid', False):
      if automatic_carrot_restore_target is not None and not self.camera_pending:
        # Unknown navigation must not keep the pre-coast speed as an
        # artificial cap when returning to a driver's existing set speed.
        # This changes the requested setpoint only; normal ACC/lead/curve
        # speed planning still applies independently.
        self.auto_sync_speed = None
        self.auto_mode_needs_sync = False
        self.auto_baseline_pending = True
      self.camera_pending = True
      if not getattr(CS, 'navDataValid', False):
        self.nav_limit_timer = 0
        self.memorized_nav_limit = 0
      # Lost or stale 4A3 never releases the hold and never clears a camera
      # already done; the release dwell restarts once fresh data returns.
      self.auto_camera_release_frames = 0
      if getattr(self, "auto_camera_seen", False):
        self._update_auto_camera_hold_reason(AUTO_CAMERA_HOLD_4A3, CS, getattr(CS, 'navSpeedLimit', 0.0),
                                             0.0, v_cruise_kph)
      return min(v_cruise_kph, self.auto_sync_speed) if self.auto_sync_speed is not None else v_cruise_kph

    map_source = CS.mapSource
    camera_was_overridden = self.auto_camera_override
    if map_source != 2:
      self.auto_camera_override = False
    elif physical_speed_button:
      self.auto_camera_override = True
    section_active = getattr(CS, 'navSectionValid', False) and getattr(CS, 'navSectionActive', False)
    self.camera_pending = map_source == 2 and not (section_active or self.auto_camera_override)
    if map_source == 2:
      # A 4A3 camera announcement is not evidence that the camera was passed.
      # Remember only fresh announcements, not a stale or lost CAN message.
      if not getattr(self, "auto_camera_seen", False):
        self._auto_camera_log("Auto 4A3 camera announcement: waiting for HDA completion or clear",
                              map_source=int(map_source), limit_4a3=float(CS.navSpeedLimit),
                              v_cruise_kph=float(v_cruise_kph), released=False, done=False)
        self.auto_camera_prepass_done = False
        self.auto_camera_release_frames = 0
        self.auto_camera_hold_reason = None
      self.auto_camera_seen = True
      if section_active:
        self.auto_camera_section_seen = True

    observed_pure_limit = self._auto_road_limit(CS.navSpeedLimit)
    speed_limit_pure = observed_pure_limit
    # Remember only received valid values. A zero stream must not keep an
    # obsolete nonzero limit alive for an entire camera announcement.
    if speed_limit_pure > 0:
      self.memorized_nav_limit = speed_limit_pure
      self.nav_limit_timer = 100
    elif self.nav_limit_timer > 0:
      speed_limit_pure = self.memorized_nav_limit

    if CS.navLinkClass == 1:
      self.auto_source_high = True
    elif CS.navLinkClass in (2, 3):
      self.auto_source_high = False
    elif self.auto_source_high is None or manual_speed_change:
      self.auto_source_high = v_cruise_kph >= 90
    # A mainline stays on 4A3 even in congestion or after an auto reduction.
    # For unknown road classes, retain the driver's reference rather than
    # reclassifying the road from this function's own output. A right lane
    # change alone is not proof that the vehicle has taken an exit.
    # AutoModeOption 2 and 4 (every road) and 3 (IC/JC too) take the limit from 4A3:
    # without a 4A3 limit the set speed is left alone rather than taken from 4BE.
    use_pure = bool(self._auto_pure_source(CS.navLinkClass))
    on_ramp = self._auto_on_ramp(CS)
    target_raw_limit = (speed_limit_pure if use_pure else
                        self._auto_road_limit(CS.speedLimit) if getattr(CS, 'speedLimitDataValid', False) else 0.0)

    # Automatic returns also run the regular mode-5 road-limit calculation
    # on the shadow target; never bypass a limit change on the exit frame.

    if self.auto_can_resume:
      self.auto_mode_needs_sync = False
      self.auto_baseline_pending = True
      self.auto_can_resume = False

    # Release the camera hold once per 4A3 camera, before the camera: the
    # live HDA camera deceleration is at its final target and the car has
    # stayed at or below it for AUTO_CAMERA_RELEASE_FRAMES. Neither passing
    # the camera nor its distance is required. HDA keeps limiting the speed
    # afterwards and this one setpoint calculation never accelerates.
    prepass = False
    final_kph = 0.0
    if map_source == 2:
      complete = False
      if self.auto_camera_prepass_done:
        hold_reason = AUTO_CAMERA_HOLD_DONE
      elif (getattr(self, "auto_camera_section_seen", False) or section_active
            or not getattr(CS, "navSectionValid", False)):
        # Without a confirmed "no section" a camera is never treated as fixed.
        hold_reason = AUTO_CAMERA_HOLD_SECTION
      elif not self.camera_pending or manual_speed_change or CS.gasPressed:
        hold_reason = AUTO_CAMERA_HOLD_DRIVER
      elif (self.carrot_cruise_active or self._carrot_restore_deferred_target is not None
            or automatic_carrot_restore_target is not None):
        hold_reason = AUTO_CAMERA_HOLD_CARROT
      elif observed_pure_limit <= 0:
        hold_reason = AUTO_CAMERA_HOLD_4A3
      else:
        complete, hold_reason, final_kph = self._hda_camera_decel_complete(CS, CC, observed_pure_limit)
      if complete:
        self.auto_camera_release_frames = getattr(self, "auto_camera_release_frames", 0) + 1
        prepass = self.auto_camera_release_frames >= AUTO_CAMERA_RELEASE_FRAMES
      else:
        self.auto_camera_release_frames = 0
      self._update_auto_camera_hold_reason(hold_reason, CS, observed_pure_limit, final_kph, v_cruise_kph)
    else:
      self.auto_camera_release_frames = 0
    if prepass:
      target_raw_limit = observed_pure_limit

    if map_source != 2 and getattr(self, "auto_camera_seen", False):
      if self.auto_camera_prepass_done:
        # The camera was already evaluated. Do not replay its cached limit
        # or force a second resync at clearance.
        self.auto_camera_prepass_done = False
        self.auto_camera_seen = False
        self.auto_camera_section_seen = False
        self.auto_camera_hold_reason = None
        if observed_pure_limit <= 0:
          self.memorized_nav_limit = 0
          self.nav_limit_timer = 0
          if use_pure:
            target_raw_limit = 0.0

    if map_source != 2 and getattr(self, "auto_camera_seen", False):
      # Fixed-camera clearance may leave the exact same 4A3 speed limit as
      # before the announcement. Re-evaluate once even if auto_prev_limit
      # is unchanged, but never use mixed 4BE, stale/zero data, or an
      # unconfirmed section exit to infer a fixed-camera pass.
      if (use_pure and observed_pure_limit > 0
          and not getattr(self, "auto_camera_section_seen", False)
          and not camera_was_overridden and not manual_speed_change and not on_ramp):
        self.auto_mode_needs_sync = True
        self._add_log(f"Auto 4A3 fixed camera cleared: resync {observed_pure_limit:g} km/h")
      # Keep the pending marker across zero/unknown 4A3 speed values;
      # no automatic setpoint is permitted from a remembered fallback.
      if observed_pure_limit > 0 or not use_pure or manual_speed_change:
        self.auto_camera_seen = False
        self.auto_camera_section_seen = False
        self.auto_camera_hold_reason = None

    if not on_ramp:
      self._auto_from_motorway = CS.navLinkClass == 1
    else:
      # AutoModeOption 4: no limit for the rules below, so the set speed stays; the ramp's limit is not
      # remembered for the road after it either.
      target_raw_limit = 0.0
      self.memorized_nav_limit = 0
      self.nav_limit_timer = 0
      if self.auto_baseline_pending or not self._auto_from_motorway:
        # Between two motorways with the same limit the set speed stays as it was. After an ordinary road, or a
        # press on the ramp, the next 4A3 limit is a new one even if it equals the last known one.
        self.auto_prev_limit = 0
        self.auto_baseline_pending = False

    if self.auto_baseline_pending and target_raw_limit > 0:
      self.auto_prev_limit = target_raw_limit
      self.auto_baseline_pending = False

    if manual_speed_change and (automatic_carrot_restore_target is None or physical_speed_button):
      if (physical_speed_button and restore_speed is None and self.auto_engage_timer == 0
          and not self.carrot_cruise_active and target_raw_limit > 0):
        self.auto_speed_offset = float(np.clip(v_cruise_kph - target_raw_limit, 0.0, 10.0))
        self._add_log(f"Auto Offset Saved: +{self.auto_speed_offset}")
      if restore_speed is None:
        return v_cruise_kph

    if (self.camera_pending and not prepass) or CS.gasPressed or target_raw_limit <= 0:
      return min(v_cruise_kph, self.auto_sync_speed) if self.auto_sync_speed is not None else v_cruise_kph

    if prepass or target_raw_limit != self.auto_prev_limit or self.auto_mode_needs_sync:
      # A coast restore synchronizes from the pre-restore speed rather than
      # treating the backup target as fresh evidence for a larger offset.
      reference = self.auto_sync_speed if self.auto_sync_speed is not None else v_cruise_kph
      raw_offset = (reference - target_raw_limit) / 2.0 if target_raw_limit < reference else self.auto_speed_offset
      rounded_offset = math.floor(raw_offset / 5.0 + 0.5) * 5.0
      target = min(110.0, target_raw_limit + max(self.auto_speed_offset, rounded_offset))
      if target_raw_limit < reference:
        target = min(reference, target)
      if prepass:
        target = min(target, v_cruise_kph)
        self.auto_camera_prepass_done = True
        # Done is logged by the release line below, not again next cycle.
        self.auto_camera_hold_reason = AUTO_CAMERA_HOLD_DONE
      self.auto_prev_limit = target_raw_limit
      self.auto_mode_needs_sync = False
      self.auto_sync_speed = None
      if target != v_cruise_kph:
        if defer_auto_notice:
          self._auto_mode_notice_limit = target_raw_limit
        else:
          self._add_log(f"Auto speed: {target_raw_limit:g} -> {target:g} km/h")
          self._auto_mode_prompt(f"오토 속도 변경: {int(target_raw_limit)}km/h 🔔")
      if prepass:
        ego_kph = CS.vEgo * CV.MS_TO_KPH
        detail = f"4A3 {target_raw_limit:g}, HDA target {final_kph:.1f}, ego {ego_kph:.1f}"
        self._auto_camera_log(
          f"Auto camera hold released: map {map_source}, {detail}, set {float(v_cruise_kph):g} -> {float(target):g} km/h, done",
          map_source=int(map_source), limit_4a3=float(target_raw_limit), hda_target_kph=float(final_kph),
          ego_kph=float(ego_kph), ego_cluster_kph=float(getattr(CS, "vEgoCluster", 0.0) * CV.MS_TO_KPH),
          v_cruise_before_kph=float(v_cruise_kph), v_cruise_after_kph=float(target),
          released=True, done=True)
      return target
    return v_cruise_kph

  ## desiredSpeed :
  #   leadCar_distance, leadCar_speed, leadCar_accel,
  #   v_ego, tbt_distance, tbt_speed,
  #   nRoadLimitSpeed, vTurnSpeed
  #   gasPressed, brakePressed, standstill
  def _v_cruise_desired(self, CS, v_cruise_kph):
    if self._cruise_button_mode == 3:
      for speed in self._cruise_speed_table:
        if v_cruise_kph < speed:
          v_cruise_kph = speed
          break
      else:
        v_cruise_kph = ((v_cruise_kph // self._cruise_speed_unit) + 1) * self._cruise_speed_unit

    elif v_cruise_kph < 30: #self.nRoadLimitSpeed:
      v_cruise_kph = 30 #self.nRoadLimitSpeed
    else:
      for speed in range (40, 160, self._cruise_speed_unit):
        if v_cruise_kph < speed:
          v_cruise_kph = speed
          break
    return v_cruise_kph

  @staticmethod
  def _carrot_road_limit_live(carrot_man):
    # Navigation app (1, 2 with SDI) or KISA (2) keeps the limit fresh. 3-6 are stock-navi events (decel, section,
    # bump, limit) during which carrot_serv stops copying the car's limit and keeps its last value.
    return carrot_man.activeCarrot in (1, 2) or bool(carrot_man.externalRouteActive)

  def _live_road_limit(self, CS):
    # carrot_serv can keep its last limit (boot 30, or an old road's). Trust it only while a source is live:
    # the navigation app / KISA, or the car reports a limit this cycle.
    if self.nRoadLimitSpeed <= 0:
      return 0
    if self._road_limit_live:
      return self.nRoadLimitSpeed
    # The stock CAN limit can change before the next carrotMan publication.
    stock = getattr(CS, 'speedLimit', 0)
    return min(stock, self.nRoadLimitSpeed) if stock > 0 else 0

  def _auto_speed_up(self, v_cruise_kph):
    if self.current_driving_mode == 5:
      # Mode 5 owns its target. Lead/model/road auto-speed paths must not
      # bypass its camera hold or automatic speed ceiling.
      self.road_limit_kph = self.nRoadLimitSpeed * self.autoSpeedUptoRoadSpeedLimit
      self.nRoadLimitSpeed_last = self.nRoadLimitSpeed
      return v_cruise_kph
    #if self._pause_auto_speed_up:
    #  return v_cruise_kph
    road_limit_kph = self.nRoadLimitSpeed * self.autoSpeedUptoRoadSpeedLimit
    if road_limit_kph < 1.0:
      return v_cruise_kph

    #if self.autoRoadSpeedLimitOffset > 0:
      #self._v_cruise_kph_at_brake = self.nRoadLimitSpeed + self.autoRoadSpeedLimitOffset

    if not self._pause_auto_speed_up and self.v_lead_kph + 5 > v_cruise_kph and v_cruise_kph < road_limit_kph and self.d_rel < 60:
      v_cruise_kph = min(v_cruise_kph + 5, road_limit_kph)
    elif self.autoRoadSpeedAdjust < 0 and self.nRoadLimitSpeed != self.nRoadLimitSpeed_last:  # 도로제한속도가 바뀌면, 바뀐속도로 속도를 바꿈.
      # ▼▼▼ [버그 픽스] 오토모드(5번)이거나 카메라 안내 중이면 여기서 멋대로 속도를 내리지 않음! ▼▼▼
      if getattr(self, 'current_driving_mode', 3) == 5 or getattr(self, 'is_cam', False):
        pass
      elif self.autoRoadSpeedLimitOffset < 0:
        v_cruise_kph = self.nRoadLimitSpeed * self.autoNaviSpeedSafetyFactor
      else:
        v_cruise_kph = self.nRoadLimitSpeed + self.autoRoadSpeedLimitOffset
    elif self.nRoadLimitSpeed < self.nRoadLimitSpeed_last and self.autoRoadSpeedAdjust > 0:
      # ▼▼▼ [버그 픽스] 오토모드(5번)이거나 카메라 안내 중이면 여기서 멋대로 속도를 내리지 않음! ▼▼▼
      if getattr(self, 'current_driving_mode', 3) == 5 or getattr(self, 'is_cam', False):
        pass
      else:
        new_road_limit_kph = self.nRoadLimitSpeed * self.autoRoadSpeedAdjust + v_cruise_kph * (1 - self.autoRoadSpeedAdjust)
        self._add_log(f"AutoSpeed change {v_cruise_kph} -> {new_road_limit_kph:.1f}")
        v_cruise_kph = min(v_cruise_kph, new_road_limit_kph)

    self.road_limit_kph = road_limit_kph
    self.nRoadLimitSpeed_last = self.nRoadLimitSpeed
    return v_cruise_kph

  def _cruise_control(self, enable, cancel_timer, reason, manual=False):
    # manual: the cancel button of a Bluetooth remote. It passes the automatic-engagement settings and the cancel state
    # like the wheel button. A remote never engages.
    if enable > 0 and self._steering_interlock_active:
      self._activate_cruise = 0
      self._add_log(reason + " > Steering angle interlock active")
      return
    if enable > 0 and self._hold_interlock_active:
      self._activate_cruise = 0
      self._add_log(reason + " > Brake hold interlock active")
      return
    if self._cruise_cancel_state and not manual: # and self._soft_hold_active != 2:
      self._add_log(reason + " > Cancel state")
    elif enable > 0 and self._cancel_timer > 0 and cancel_timer >= 0:
      enable = 0
      self._add_log(reason + " > Canceled")
    else:
      if self.autoCruiseControl == 0 and enable != 0 and not manual:
        enable = 0
        self._soft_hold_active = 0
        return
      if self.autoCruiseControl_cancel_timer > 0 and enable != 0 and not manual:
        self._add_log(reason + " > timer Canceled")
        enable = 0
        self._soft_hold_active = 0
        return
      self._activate_cruise = enable
      self._cancel_timer = int(cancel_timer / 0.01)   # DT_CTRL: 0.01
      self._add_log(reason)

  def _check_safe_stop(self, CS, safe_distance = 3):
    v_ego = CS.vEgo
    decel_rate = 1.5
    d_stop_ego = (v_ego ** 2) / (2 * decel_rate)
    d_stop_rel = (self.v_rel ** 2) / (2 * decel_rate)

    d_final = self.d_rel - d_stop_ego - d_stop_rel

    if d_final >= safe_distance:
      return True, d_final
    else:
      return False, d_final

  def _update_cruise_state(self, CS, CC, v_cruise_kph):
    if not CC.enabled:
      #self._pause_auto_speed_up = False
      if self._brake_pressed_count == -1 and self._soft_hold_active > 0:
        self._soft_hold_active = 2
        #self.autoCruiseControl_cancel_timer = 0
        self._cruise_control(1, -1, "Cruise on (soft hold)")
      # GM: autoResume
      elif self.params.get_bool("ActivateCruiseAfterBrake"):
        self.params.put_bool_nonblocking("ActivateCruiseAfterBrake", False)
        self._cruise_control(1, -1, "Cruise on (brake)")
      elif self.v_cruise_kph < self.v_ego_kph_set:
        self.v_cruise_kph = self.v_ego_kph_set

    if self._soft_hold_active > 0:
      #self.events.append(EventName.softHold)
      #self._cruise_cancel_state = False
      pass

    if self._gas_tok and self.v_ego_kph_set >= self.autoGasTokSpeed:
      if not CC.enabled:
        #self._cruise_cancel_state = False
        self._cruise_control(1, -1, "Cruise on (gas tok)")
        if self.v_ego_kph_set > v_cruise_kph:
          v_cruise_kph = self.v_ego_kph_set
      else:
        v_cruise_kph = self._v_cruise_desired(CS, v_cruise_kph)
    elif self._gas_pressed_count == -1:
      if 0 < self.d_rel < CS.vEgo * 0.8:
        if CS.vEgo < 1.0:
          self._cruise_control(1, -1 if self.aTarget > 0.0 else 0, "Cruise on (safe speed)")
        else:
          self._cruise_control(-1, 0, "Cruise off (lead car too close)")
      elif self.v_ego_kph_set < 30:
        self._cruise_control(-1, 0, "Cruise off (gas speed)")
      elif self.xState == 3:
        v_cruise_kph = min(self.v_ego_kph_set, v_cruise_kph)
        self._cruise_control(-1, 3, "Cruise off (traffic sign)")
      elif CS.leftBlinker or CS.rightBlinker:
        pass  # carrot-wip 4a49b56e1: no automatic cruise on while a blinker is on
      elif self.v_ego_kph_set >= self.autoGasTokSpeed and not CC.enabled:
        v_cruise_kph = min(self.v_ego_kph_set, v_cruise_kph)
        self._cruise_control(1, -1 if self.aTarget > 0.0 else 0, "Cruise on (gas pressed)")
    elif self._brake_pressed_count == -1 and self._soft_hold_active == 0:
      if CS.leftBlinker or CS.rightBlinker:
        pass  # carrot-wip 2f147b66f: no automatic cruise on while a blinker is on
      elif self.v_ego_kph_set > self.autoGasTokSpeed:
        v_cruise_kph = self.v_ego_kph_set
        self._cruise_control(1, -1 if self.aTarget > 0.0 else 0, "Cruise on (speed)")
      elif abs(CS.steeringAngleDeg) < 20:
        if self.xState in [3, 5]:
          if self.xState == 3:  # 감속중
            v_cruise_kph = self.v_ego_kph_set
          self._cruise_control(1, 0, "Cruise on (traffic sign)")
        elif 0 < self.d_rel < 20:
          # v_cruise_kph = self.v_ego_kph_set # 전방에 차가 가까이 있을때, 기존속도 유지
          self._cruise_control(1, -1 if self.v_ego_kph_set < 1 else 0, "Cruise on (lead car)")

    elif self._brake_pressed_count < 0 and self._gas_pressed_count < 0:
      if not CC.enabled:
        if self.d_rel > 0 and CS.vEgo > 0.02:
          safe_state, safe_dist = self._check_safe_stop(CS, 4)
          if abs(CS.steeringAngleDeg) > 70:
            pass
          elif not safe_state:
            self._cruise_control(1, -1, "Cruise on (fcw)")
          elif self.d_rel < self.cruiseOnDist:
            self._cruise_control(1, 0, "Cruise on (fcw dist)")
          else:
            self._add_log(f"leadCar d={self.d_rel:.1f},v={self.v_rel:.1f},{CS.vEgo:.1f}, {safe_dist:.1f}")
            #self.events.append(EventName.stopStop)
        if self.desiredSpeed < self.v_ego_kph_set:
          self._cruise_control(1, -1, "Cruise on (desired speed)")
        if self._cruise_ready:
          if self.xState in [3]:
            self._cruise_control(1, 0, "Cruise on (traffic sign)")
          elif self.d_rel > 0:
            self._cruise_control(1, 0, "Cruise on (lead car)")
      elif self._paddle_decel_active:
        if self.xState in [3]:
          self._paddle_decel_active = False
          v_cruise_kph = self.v_ego_kph_set

    if self._gas_pressed_count > self._gas_tok_timer:
      if CS.aEgo < -0.5:
        self._cruise_control(-1, 5.0, "Cruise off (gas pressed while braking)")
      if self.v_ego_kph_set > v_cruise_kph and self.autoGasSyncSpeed:
        v_cruise_kph = self.v_ego_kph_set

    if self._gas_pressed_count == 1 or CS.vEgo < 0.1:
      self._pause_auto_speed_up = False
      if self._gas_pressed_count == 1 and CS.vEgo < 0.1:
        self._cruise_control(-1, -1, "Cruise off (gasPressed)")
    elif self._brake_pressed_count > 0:
      self._pause_auto_speed_up = True

    # ▼▼▼ [수정 2] 당근크루즈 중 타력주행 유지 및 확실한 감속 보장 ▼▼▼
    if getattr(self, 'carrot_cruise_active', False):
      # 1. 엑셀을 밟지 않을 때 강제 가속 방지 (타력 주행)
      # 💡 목표 속도(v_cruise_kph)가 현재 속도보다 높으면 안 됨 (가속 차단)
      # 2. 확실한 제동 보장
      # 💡 앞차를 보고 모델이 요구하는 감속 속도(v_cruise_kph)가 현재 속도보다 낮으면 그 값을 그대로 허용!
      v_cruise_kph = min(v_cruise_kph, self.v_ego_kph_set)
      self._pause_auto_speed_up = True
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

    return self._auto_speed_up(v_cruise_kph)

  def _prepare_brake_gas(self, CS, CC):
    if CS.gasPressed:
      self._paddle_decel_active = False
      self._gas_pressed_count = max(1, self._gas_pressed_count + 1)
      self._gas_pressed_count_last = self._gas_pressed_count
      self._gas_pressed_value = max(CS.gas, self._gas_pressed_value) if self._gas_pressed_count > 1 else CS.gas
      self._gas_tok = False
      #if self._cruise_cancel_state and self._soft_hold_active == 2:
      #  self._cruise_control(-1, -1, "Cruise off,softhold mode (gasPressed)")
      self._soft_hold_active = 0
    else:
      self._gas_tok = True if 0 < self._gas_pressed_count < self._gas_tok_timer else False
      self._gas_pressed_count = min(-1, self._gas_pressed_count - 1)
      if self._gas_pressed_count < -1:
        self._gas_pressed_count_last = 0
        self._gas_tok = False

    if CS.brakePressed:
      self._cruise_ready = False
      self._paddle_decel_active = False
      if self.carrot_cruise_active and self._carrot_cruise_saved_op_speed is not None:
        # The regular brake-resume backup must capture the prior OpenPilot
        # setpoint, not a zero speed produced by the coasting clamp.
        self._v_cruise_kph_at_brake = self._carrot_cruise_saved_op_speed
      self.carrot_cruise_active = False
      self._brake_pressed_count = max(1, self._brake_pressed_count + 1)
      if self._brake_pressed_count == 1 and self.enabled_last:
        # ▼▼▼ [수정] 금고가 비어있을 때만 백업! (당근크루즈가 넣어둔 80 보존) ▼▼▼
        if getattr(self, '_v_cruise_kph_at_brake', 0) == 0:
          self._v_cruise_kph_at_brake = self.v_cruise_kph
        self._add_log(f"{self._v_cruise_kph_at_brake} Cruise speed at brake")
        # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲
      self._soft_hold_count = self._soft_hold_count + 1 if CS.vEgo < 0.1 and CS.gearShifter == GearShifter.drive else 0
      if self.autoCruiseControl == 0 or self.CP.pcmCruise:
        self._soft_hold_active = 0
      else:
        self._soft_hold_active = 1 if self._soft_hold_count > 60 else 0
    else:
      self._soft_hold_count = 0
      self._brake_pressed_count = min(-1, self._brake_pressed_count - 1)
