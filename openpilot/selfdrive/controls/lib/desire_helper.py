from openpilot.cereal import log
import math
import time
import traceback
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
import numpy as np
from openpilot.common.params import Params

from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  LaneChangeState, LaneChangeDirection, TurnDirection,
  LANE_CHANGE_SPEED_MIN, LANE_CHANGE_TIME_MAX,
  BLINKER_NONE, BLINKER_LEFT, BLINKER_RIGHT,
  LANE_CHANGE_WAIT_NONE, LANE_CHANGE_WAIT_BSD, LANE_CHANGE_WAIT_BSD_DATA, LANE_CHANGE_WAIT_LAMP, LANE_CHANGE_WAIT_NOT_READY,
  OVERTAKE_ACCEL_IDLE, OVERTAKE_ACCEL_INHIBIT, DESIRES, TURN_DESIRES
)
from openpilot.selfdrive.controls.lib.desire_lib.side_state import SideState, side_bsd_data_valid
from openpilot.selfdrive.controls.lib.desire_lib.maneuver_classifier import classify_maneuver_type
from openpilot.selfdrive.controls.lib.desire_lib.one_touch_lamp_guard import OneTouchLampGuard
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import AutoOvertake, MODE_APPROVAL, OvertakeState, overtake_mode
from openpilot.selfdrive.controls.lib.desire_lib.bus_lane_schedule import BusLaneSchedule, BusOperation
from openpilot.selfdrive.controls.lib.desire_lib.lane_number import AtcForkLaneRecord, AtcGateDropoutHold, LaneContext, gate_text
from openpilot.selfdrive.controls.lib.desire_lib.atc_request import (NO_ITEM, CanceledAtcRequest, atc_guidance_block,
                                                                    atc_item, same_item)
from openpilot.selfdrive.controls.lib.desire_lib.atc_earlier_exit import earlier_exit_hold
from openpilot.selfdrive.controls.lib.desire_lib.atc_lamp import AtcLampConfirm
from openpilot.selfdrive.controls.lib.desire_lib.atc_admission import (
  AtcRightAdmission, admission_applies, is_solid, line_undecided, right_admission_clear, right_front_clear,
  right_time_gap_clear)
from openpilot.selfdrive.controls.lib.desire_lib.atc_pre_lane import (ATC_PRE_LANE_CANCEL_TRAVEL_M, AtcPreLaneSignal,
                                                                     effective_atc_type, pre_lane_direction)
from openpilot.selfdrive.controls.lib.desire_lib.lane_crossing import LaneChangeCrossing
from openpilot.selfdrive.controls.lib.desire_lib.manual_lane_move import ManualLaneMove
from openpilot.selfdrive.controls.lib.desire_lib.one_touch_bsd import OneTouchBsd
from openpilot.selfdrive.controls.lib.desire_lib.remote_signal import RemoteSignal
from openpilot.selfdrive.controls.lib.desire_lib.atc_turn_tracker import TURN_TYPES, AtcTurnTracker
from openpilot.selfdrive.controls.lib.desire_lib.blinker_owner import SOURCE_ATC, SOURCE_OVERTAKE, BlinkerOwnership


# 모델 기준점과 차선 사이에 여유가 있는 초기 구간에서만 BSD 취소를 허용합니다.
# 아래 수치는 차체의 실제 차선 통과를 측정하는 값이 아닌 보수적 판정 기준입니다.
BSD_ABORT_MIN_DISTANCE = 0.9
BSD_ABORT_MAX_DISTANCE = 2.4
BSD_ABORT_MIN_LINE_PROB = 0.5
BSD_ABORT_MAX_DISTANCE_STEP = 0.35
BSD_ABORT_MAX_FRAME_GAP_NS = 150_000_000
# 한 안내 항목에서 ATC 차로 판단이 허용에서 보류로 바뀔 수 있는 횟수(이후 그 항목은 보류 유지).
ATC_LANE_GATE_MAX_DROPS = 2
# 소리 전용: 토크로만 시작되는 상태(우측 ATC, 미확정 차선)가 이만큼 이어지면 토크 안내음을 요청합니다(곧 자동 시작될 때의 깜빡임 제외).
TORQUE_ONLY_CUE_FRAMES = int(round(0.5 / DT_MDL))


class ManualBoundaryCrossing:
  MIN_LINE_PROB = 0.5
  MAX_DISTANCE_STEP = 0.35
  MAX_FRAME_GAP_NS = 150_000_000
  CROSS_MARGIN = 0.2
  CONFIRM_FRAMES = 2

  def __init__(self):
    self.reset()

  def reset(self):
    self.direction = None
    self.previous_y = None
    self.timestamp_ns = 0
    self.crossed_frames = 0
    self.active = False

  @staticmethod
  def _timestamp(modeldata):
    try:
      timestamp = int(getattr(modeldata, "timestampEof", 0))
    except (TypeError, ValueError, OverflowError):
      return 0
    return timestamp if timestamp > 0 else 0

  @classmethod
  def _line_y(cls, modeldata, index):
    lines = getattr(modeldata, "laneLines", ())
    probabilities = getattr(modeldata, "laneLineProbs", ())
    if len(lines) <= index or len(probabilities) <= index or not len(lines[index].y):
      return None
    probability, y = probabilities[index], lines[index].y[0]
    if not (math.isfinite(probability) and probability > cls.MIN_LINE_PROB and math.isfinite(y)):
      return None
    return float(y)

  def begin(self, modeldata, direction):
    """Start only for a new pending request; direction is 'left' or 'right'."""
    self.reset()
    if direction not in ("left", "right"):
      return
    self.direction = direction
    self.timestamp_ns = self._timestamp(modeldata)
    self.previous_y = self._line_y(modeldata, 1 if direction == "left" else 2)
    side_sign = -1 if direction == "left" else 1
    self.active = bool(self.timestamp_ns and self.previous_y is not None and side_sign * self.previous_y > 0.0)

  def update(self, modeldata, direction):
    """Return True once after two continuous observations beyond the boundary."""
    if not self.active:
      return False
    timestamp = self._timestamp(modeldata)
    if direction != self.direction or not 0 < timestamp - self.timestamp_ns <= self.MAX_FRAME_GAP_NS:
      self.active = False
      return False

    # The same physical boundary can move to another model lane-line index.
    candidates = [y for index in range(4) if (y := self._line_y(modeldata, index)) is not None]
    y = min(candidates, key=lambda value: abs(value - self.previous_y), default=None)
    if y is None or abs(y - self.previous_y) > self.MAX_DISTANCE_STEP:
      self.active = False
      return False
    self.previous_y, self.timestamp_ns = y, timestamp
    side_sign = -1 if self.direction == "left" else 1
    self.crossed_frames = self.crossed_frames + 1 if side_sign * y <= -self.CROSS_MARGIN else 0
    if self.crossed_frames >= self.CONFIRM_FRAMES:
      self.active = False
      return True
    return False


class DesireHelper:
  def __init__(self):
    self.params = Params()
    self.frame = 0

    # FSM core
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_ll_prob = 1.0
    self.lane_change_delay = 0.0
    self.maneuver_type = "none"  # "none" / "turn" / "lane_change"

    self.desire = log.Desire.none
    self.turn_direction = TurnDirection.none
    self.enable_turn_desires = True
    self.turn_desire_state = False
    self.desire_disable_count = 0
    self.turn_disable_count = 0

    # per-side states
    self.left = SideState("left")
    self.right = SideState("right")

    # blinker/ATC state
    self.blinker_ignore = False
    self.driver_blinker_state = BLINKER_NONE
    self.carrot_blinker_state = BLINKER_NONE
    self.carrot_lane_change_count = 0
    self.carrot_cmd_index_last = 0
    self.atc_type = ""
    self.atc_active = 0  # 0: 없음, 1: ATC 동작, 2: 충돌
    self.atc_blinker = 0  # CanfdBlinkerKick: 0 없음, 1 좌, 2 우 (ATC가 켜려는 방향지시등)
    self.roundabout_exit_lamp = False  # 회전교차로 출구에서 우측 방향지시등을 요청 중
    self.roundabout_exit_declined = False  # 이 출구에서는 운전자가 왼쪽/비상등으로 바꿈
    # 켜진 램프의 점등 주체(blinker_owner.py). ATC가 직접 켠 램프만 새 ATC 방향과의 충돌에서 제외합니다.
    self.blinker_owner = BlinkerOwnership()
    self.atc_owner_event = ""
    self.atc_owner_switching = False

    # auto lane change
    self.auto_lane_change_enable = False
    self.next_lane_change = False

    # keep pulse
    self.keep_pulse_timer = 0.0

    # params
    self.laneChangeNeedTorque = 0
    self.laneChangeBsd = 0
    self.laneLineCheck = 0
    self.laneChangeDelay = 0.0
    self.modelTurnSpeedFactor = 0.0
    self.model_turn_speed = 200.0

    # misc
    self.prev_desire_enabled = False
    self.desireLog = ""

    # externally readable flags
    self.lane_change_available_left = False
    self.lane_change_available_right = False
    self.lane_change_blocked = 0  # 0: none, 1: BSD, 2: lane line
    self.one_touch_bsd = OneTouchBsd()
    self.one_touch_obstacle_direction = BLINKER_NONE  # display only
    self.cluster_lane_intent_direction = BLINKER_NONE  # display only
    self.lane_change_wait_reason = LANE_CHANGE_WAIT_NONE  # modelV2.meta.laneChangeWaitReason
    self.lane_change_torque_required = False
    self.torque_only_frames = 0  # sound only: the change waits for torque and no torque-free start is pending
    self.torque_start_ready = False  # HUD only: torque toward the change would start it on this frame

    # ▼▼▼ [추가] 레버 원터치 판단용 변수 ▼▼▼
    self.prev_left_stalk_count = 0
    self.prev_right_stalk_count = 0
    self.stalk_press_timer = 2.0  # 초기값은 동작 시간(0.15초)을 넘겨서 세팅
    self.stalk_max_level = 0
    self.one_touch_triggered = False
    self.one_touch_lamp_guard = OneTouchLampGuard()
    # 블루투스 리모컨의 방향지시등·차선변경 버튼(remote_signal.py). 차선변경 버튼은 램프가 켜진 프레임에 레버 원터치와
    # 같은 요청이 됩니다. taps는 그 요청을 레버 카운트처럼 세어 같은 방향의 다음 차로 요청도 구분합니다.
    self.remote_signal = RemoteSignal()
    self.remote_left_taps = 0
    self.remote_right_taps = 0
    self.remote_blinker = 0  # modelV2.meta.remoteBlinker: 0 없음, 1 좌, 2 우
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

    # BSD로 취소한 입력은 새로운 레버 조작/ATC 요청 전까지 다시 사용하지 않습니다.
    self.bsd_cancelled = False
    # 취소된 ATC 차선변경은 같은 안내 지점에 대해 다시 시작하지 않습니다(atc_request.py).
    self.odometer = 0.0
    self.atc_item_now = NO_ITEM
    self.atc_canceled = CanceledAtcRequest()
    self.atc_turn_lamp_state = ""  # the turn signal of a canceled item's turn ("on", "held: ...", "": not judged)
    # 신규 ATC 요청은 현재 수신 중이고 거리가 검증된, 지점 이전의 안내로만 시작합니다(atc_request.atc_guidance_block).
    self.atc_guidance_block = ""
    # 우측 ATC가 알려진 점선을 토크 없이 넘을 때의 연속 확인(atc_admission.py).
    self.atc_right_admission = AtcRightAdmission()
    # 우측 진출 대기 중 우측 차선이 계속 "미확정"인지의 연속 확인. 토크 시작에만 씁니다(atc_admission.py).
    self.atc_undecided_line = AtcRightAdmission()
    # 고속도로 분기 전 사전 차로 이동(atc_pre_lane.py, AtcPreLaneChange, 기본 꺼짐).
    self.atcPreLaneChange = False
    self.atc_pre_lane_signal = AtcPreLaneSignal()
    self.atc_pre_lane_direction = BLINKER_NONE
    self.atc_pre_lane_move = False
    # 차로마다 대기 상태에서 새로 세는 우측 연속 확인. 사전 이동 취소는 그 안내 지점의 사전 이동만 끝냅니다.
    self.atc_pre_lane_admission = AtcRightAdmission()
    self.atc_pre_lane_canceled = CanceledAtcRequest(ATC_PRE_LANE_CANCEL_TRAVEL_M)
    self.lane_change_pre_lane = False
    # ATC 차선변경은 실제 램프 점등 확인과 LaneChangeDelay 후에만 시작합니다(atc_lamp.py).
    self.atc_lamp_confirm = AtcLampConfirm()
    self.atc_lamp_armed = False
    self.atc_lamp_gate = False
    # 내 진출로보다 먼저 나오는 같은 쪽 진출로 구간: 토크 없는 시작과 토크 안내를 보류합니다(atc_earlier_exit.py).
    self.atc_earlier_exit = False
    self.bsd_stalk_cancelled = False
    self.bsd_abort_allowed = False
    self.bsd_abort_direction = LaneChangeDirection.none
    self.bsd_abort_distance = None
    self.bsd_abort_timestamp = 0

    # 완료된 원터치는 새 레버 조작 전까지 재사용하지 않습니다.
    self.stalk_direction = BLINKER_NONE
    self.one_touch_completed = False
    self.manual_crossing = ManualBoundaryCrossing()
    self.manual_crossed = False
    # 원터치가 시작을 기다리는 동안 운전자가 직접 차선을 넘는 중인지(시작 보류), 넘었는지(1회 완료) 판단합니다.
    self.manual_lane_move = ManualLaneMove()
    self.held_crossing = ManualBoundaryCrossing()
    self.held_crossed = False
    self.held_model_seen = False
    self.held_repeat_pending = False
    # 원터치 차선변경 중 같은 방향으로 다시 원터치하면, 차선을 넘은 뒤 바로 다음 차로를 시작합니다(lane_crossing.py).
    self.lane_crossing = LaneChangeCrossing()
    self.lane_change_driver_request = False
    self.lane_change_stalk_counts = None
    # FSM이 실제로 시작한 출처는 추월 정책 중단/초기화와 무관하게 해당 변경이 끝날 때까지 유지합니다.
    self.lane_change_overtake_request = False
    self.lane_change_atc_request = False
    self.atc_bsd_wait_direction = BLINKER_NONE

    # 자동 추월 (ATC 설정값과 무관, LFA ATC 토글 ON + 고속도로에서만 동작)
    self.auto_overtake = AutoOvertake()
    self.autoOvertake = 0
    # 경부고속도로 버스전용차로 구간·운영시간(bus_lane_schedule.py). BusLaneSchedule 0: 섀도(기록만, 기본), 1: 일반 차로
    # 번호에 적용. ATC가 참조할 물리 차로·운영 상태는 도로와 무관하게 매 프레임 갱신합니다(lane_context).
    self.busLaneSchedule = 0
    self.bus_lane_schedule = BusLaneSchedule()
    self.bus_operation = BusOperation.UNKNOWN
    self.lane_context = LaneContext()
    # ATC 교차로 회전의 실제 완료(atc_turn_tracker.py). AtcTurnBlinkerOff 0: 섀도(기록만, 기본), 1: 완료된 회전의
    # 깜빡이 요청을 안내 종료 전에 끝내고, 같은 안내 항목으로 다시 켜지 않습니다. 완료된 회전의 방향은
    # modelV2.meta.atcTurnDone으로 내보내 carrot_serv가 그 안내 항목의 ATC 회전(회전 상태·회전 감속)도 끝냅니다.
    self.atcTurnBlinkerOff = 0
    self.atc_turn_tracker = AtcTurnTracker()
    self.atc_turn_done_side = BLINKER_NONE
    # ATC 차선변경("atc left/right")의 옆 차로 판단(lane_number.LaneContext.atc_lane_gate). AtcLaneCountGate 0: 섀도
    # (기록만, 기본), 1: 보류·차단이면 그 ATC 차선변경 요청과 깜빡이를 내지 않습니다. 분기("fork left/right") 안내의
    # 판단은 설정값과 무관하게 기록만 합니다(atc_fork_record).
    self.atcLaneCountGate = 0
    self.atc_lane_gate = ("", "")
    self.atc_lane_gate_event = ""
    self.atc_lane_gate_log_frame = -100
    self.atc_lane_gate_item = NO_ITEM
    self.atc_lane_gate_drops = 0
    self.atc_lane_gate_was_open = False
    self.atc_gate_dropout = AtcGateDropoutHold()
    self.atc_fork_record = AtcForkLaneRecord()
    self.autoTurnControlEnabled = False
    self.auto_overtake_state = 0  # 0: 없음, 1: 추월 대기, 2: 추월 중, 3: 복귀 대기
    self.auto_overtake_accel_state = OVERTAKE_ACCEL_IDLE

    # 설정은 시작 즉시 읽습니다. 주기 읽기(100프레임)만 있으면 modeld 시작/재시작 후 5초 동안
    # LaneChangeBsd/LaneChangeNeedTorque/LaneChangeDelay/LaneLineCheck가 기본값 0으로 동작합니다.
    self._update_params_periodic()

  def _param_bool(self, key):
    get_bool = getattr(self.params, "get_bool", None)
    return bool(get_bool(key)) if get_bool is not None else self.params.get_int(key) > 0

  def _one_touch_held(self, carstate):
    return bool(carstate.blinkerLever == 1 and self.stalk_max_level == 1
                and self.stalk_direction in (BLINKER_LEFT, BLINKER_RIGHT)
                and self.one_touch_triggered and not self.one_touch_completed
                and not self.bsd_stalk_cancelled)

  def _consume_lane_change_request(self, carrotMan, reason, bsd=False, preserve_new_stalk=False, carstate=None):
    current_counts = (self.prev_left_stalk_count, self.prev_right_stalk_count)
    preserve = (preserve_new_stalk and carstate is not None and self.lane_change_stalk_counts is not None
                and current_counts != self.lane_change_stalk_counts)
    saved_level, saved_timer = self.stalk_max_level, self.stalk_press_timer
    self._record_canceled_atc(reason)
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.turn_direction = TurnDirection.none
    self.maneuver_type = "none"
    self.lane_change_ll_prob = 1.0
    self.one_touch_triggered = False
    self.one_touch_completed = True
    self.bsd_cancelled = True
    self.bsd_stalk_cancelled = self.bsd_stalk_cancelled or bsd
    self.stalk_max_level = 0
    self.stalk_press_timer = 2.0
    self.blinker_ignore = True
    self.carrot_lane_change_count = 0
    self.carrot_blinker_state = BLINKER_NONE
    self.carrot_cmd_index_last = carrotMan.carrotCmdIndex
    self.auto_lane_change_enable = False
    self.next_lane_change = False
    self.manual_crossing.reset()
    self.manual_crossed = False
    self.held_repeat_pending = False
    self.desireLog = reason
    # 이전 1회 완료 시점에 이미 들어온 새 원터치는 그 이전 요청과 함께 지우지 않습니다.
    if preserve:
      self.one_touch_completed = self.bsd_stalk_cancelled = False
      self.stalk_max_level, self.stalk_press_timer = saved_level, saved_timer
      self.one_touch_triggered = bool(saved_level == 1 and (carstate.blinkerLever == 0 or saved_timer >= 0.3))

  def _one_touch_next_lane(self, carstate):
    """A new one-touch tap toward the executing driver lane change, made after it started and already released."""
    if not self.lane_change_driver_request or self.lane_change_stalk_counts is None:
      return False
    direction = BLINKER_LEFT if self.lane_change_direction == LaneChangeDirection.left else \
                BLINKER_RIGHT if self.lane_change_direction == LaneChangeDirection.right else BLINKER_NONE
    return bool(direction != BLINKER_NONE and self.stalk_direction == direction
                and (self.prev_left_stalk_count, self.prev_right_stalk_count) != self.lane_change_stalk_counts
                and self.one_touch_triggered and not self.one_touch_completed and not self.bsd_stalk_cancelled
                and self.stalk_max_level == 1 and carstate.blinkerLever == 0)

  def _begin_next_one_touch_lane(self, side):
    # 현재 차선변경을 끝내고, off에서 새로 원터치한 것과 같은 preLaneChange로 갑니다. 다음 차로의 BSD, 측방 물체,
    # 차선/도로 경계, 토크, LaneChangeDelay, 램프 확인은 그곳의 시작 조건이 모두 다시 확인합니다.
    # preLaneChange의 desire는 none이므로 다음 시작이 모델에 새 rising edge가 됩니다.
    self.lane_change_state = LaneChangeState.preLaneChange
    self.lane_change_ll_prob = 1.0
    self.lane_change_delay = self.laneChangeDelay
    self.auto_lane_change_enable = bool(side is not None and side.lane_exist_count.counter <= 0
                                        and not side.lane_change_available_geom)
    self.next_lane_change = False
    self.desireLog = "One-touch: next lane after crossing"

  def _record_canceled_atc(self, reason):
    # Only a change that ATC itself started. A driver or overtake request keeps its own policy.
    if self.lane_change_atc_request and self.lane_change_state in (LaneChangeState.laneChangeStarting,
                                                                  LaneChangeState.laneChangeFinishing):
      # A pre-lane move before the ATC window ends only the pre-lane moves for this item (atc_pre_lane.py).
      record = self.atc_pre_lane_canceled if self.lane_change_pre_lane else self.atc_canceled
      record.record(self.atc_item_now, self.lane_change_direction, self.odometer, reason)
    elif self.atc_pre_lane_move and self.lane_change_state == LaneChangeState.preLaneChange:
      # A pre-lane signal canceled while waiting (driver torque, BSD) is not shown again for this item either.
      self.atc_pre_lane_canceled.record(self.atc_item_now, self.lane_change_direction, self.odometer, reason)

  def _abort_overtake_lane_change(self, reason):
    # 자동 추월이 시작한 차선변경만 끝냅니다. 운전자/ATC 요청 상태(bsd_cancelled 등)는 건드리지 않아
    # 이후 ATC 출구 차선변경이 막히지 않습니다. 추월 모듈은 다음 프레임에 중단을 보고 취소/복귀대기로 갑니다.
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.turn_direction = TurnDirection.none
    self.maneuver_type = "none"
    self.lane_change_ll_prob = 1.0
    self.auto_overtake.request = self.auto_overtake.lamp = BLINKER_NONE
    self.auto_overtake.start_allowed = False
    self.desireLog = reason

  def _held_next_lane_ready(self, carstate, modeldata):
    if (self.laneChangeNeedTorque < 0 or not carstate.canValid or not math.isfinite(carstate.vEgo)
        or carstate.vEgo < LANE_CHANGE_SPEED_MIN):
      return False
    side = self.left if self.lane_change_direction == LaneChangeDirection.left else self.right
    torque_sign = 1 if self.lane_change_direction == LaneChangeDirection.left else -1
    torque_applied = carstate.steeringPressed and carstate.steeringTorque * torque_sign > 0
    if self.laneChangeNeedTorque > 0 and not torque_applied:
      return False
    if not side.lane_change_available_geom or side.side_object_detected:
      return False
    # 다음 차로도 BSD와 원래의 차선 허용 조건을 다시 만족해야 새 요청을 보냅니다.
    if self.laneChangeBsd >= 0 and side.bsd_hold_counter > 0:
      if self.laneChangeBsd == 1 or not torque_applied:
        return False
    return self._update_bsd_abort_window(modeldata, new_start=True)

  def _update_bsd_abort_window(self, modeldata, new_start=False):
    direction = self.lane_change_direction
    index = 1 if direction == LaneChangeDirection.left else 2 if direction == LaneChangeDirection.right else -1
    timestamp = int(getattr(modeldata, "timestampEof", 0))
    distance = None
    if index >= 0 and len(modeldata.laneLines) > index and len(modeldata.laneLineProbs) > index:
      line = modeldata.laneLines[index]
      probability = modeldata.laneLineProbs[index]
      if len(line.y) > 0 and math.isfinite(probability) and probability > BSD_ABORT_MIN_LINE_PROB:
        # 모델 좌표는 왼쪽 음수, 오른쪽 양수입니다.
        y = line.y[0]
        value = -y if direction == LaneChangeDirection.left else y
        if math.isfinite(value) and BSD_ABORT_MIN_DISTANCE < value <= BSD_ABORT_MAX_DISTANCE:
          distance = float(value)

    if new_start:
      self.bsd_abort_allowed = distance is not None and timestamp > 0
      self.bsd_abort_direction = direction
    else:
      # 가까워짐·인식 소실·좌표 점프·수신 공백이 있으면 이번 변경에서는 다시 열지 않습니다.
      self.bsd_abort_allowed = bool(
        self.bsd_abort_allowed and direction == self.bsd_abort_direction
        and distance is not None and self.bsd_abort_distance is not None
        and abs(distance - self.bsd_abort_distance) <= BSD_ABORT_MAX_DISTANCE_STEP
        and 0 < timestamp - self.bsd_abort_timestamp <= BSD_ABORT_MAX_FRAME_GAP_NS
      )
    self.bsd_abort_distance = distance
    self.bsd_abort_timestamp = timestamp
    return self.bsd_abort_allowed

  # ─────────────────────────────────────────────
  # params/model
  # ─────────────────────────────────────────────
  def _update_params_periodic(self):
    if self.frame % 100 == 0:
      self.laneChangeNeedTorque = self.params.get_int("LaneChangeNeedTorque")
      self.laneChangeBsd = self.params.get_int("LaneChangeBsd")
      self.laneLineCheck = self.params.get_int("LaneLineCheck")
      self.laneChangeDelay = self.params.get_float("LaneChangeDelay") * 0.1
      self.modelTurnSpeedFactor = self.params.get_float("ModelTurnSpeedFactor") * 0.1
    # LFA 롱클릭 ATC 토글이 1초 안에 추월을 멈추도록 자주 읽습니다.
    if self.frame % 20 == 0:
      self.autoOvertake = self.params.get_int("AutoOvertake")
      self.autoTurnControlEnabled = self._param_bool("AutoTurnControlEnabled")
      self.atcPreLaneChange = self._param_bool("AtcPreLaneChange")
      self.busLaneSchedule = self.params.get_int("BusLaneSchedule")
      self.atcTurnBlinkerOff = self.params.get_int("AtcTurnBlinkerOff")
      self.atcLaneCountGate = self.params.get_int("AtcLaneCountGate")

  def _make_model_turn_speed(self, modeldata):
    if self.modelTurnSpeedFactor > 0:
      model_turn_speed = np.interp(self.modelTurnSpeedFactor,
                                   modeldata.velocity.t,
                                   modeldata.velocity.x) * CV.MS_TO_KPH * 1.2
      self.model_turn_speed = self.model_turn_speed * 0.8 + model_turn_speed * 0.2
    else:
      self.model_turn_speed = 200.0

  def _check_desire_state(self, modeldata, carstate, maneuver_type):
    desire_state = modeldata.meta.desireState
    orientation_rate = abs(modeldata.orientationRate.z[5])
    orientation_rate_future = abs(modeldata.orientationRate.z[15])

    self.turn_desire_state = (desire_state[1] + desire_state[2]) > 0.1

    if maneuver_type == "turn" and abs(carstate.steeringAngleDeg) > 80 and orientation_rate_future < orientation_rate:
      self.turn_disable_count = int(10.0 / DT_MDL)
    else:
      self.turn_disable_count = max(0, self.turn_disable_count - 1)

  # ─────────────────────────────────────────────
  # blinkers/ATC (원본 로직 유지, side 계산은 별개)
  # ─────────────────────────────────────────────
  def _update_driver_blinker(self, carstate):
    st = carstate.leftBlinker * 1 + carstate.rightBlinker * 2
    changed = st != self.driver_blinker_state
    self.driver_blinker_state = st

    # ▼▼▼ 원상 복구: 턴 유도를 위해 체결(2) 신호도 일단 통과시켜 줍니다 ▼▼▼
    enabled = (st in (BLINKER_LEFT, BLINKER_RIGHT)) and (self.one_touch_triggered or carstate.blinkerLever == 2)

    if self.laneChangeNeedTorque < 0:
      enabled = False
    return st, changed, enabled

  def _update_atc_blinker(self, carrotMan, driver_blinker_state, atc_type, item_changed=False):
    atc_blinker_state = BLINKER_NONE
    # 운전자 충돌로 취소된 ATC(atc_active 2)는 그 안내 항목에 한정됩니다: 새로운 독립 안내 지점에서 다시 판단합니다.
    if item_changed and self.atc_active == 2:
      self.atc_active = 0
      self.atc_owner_event = "ATC: new guidance item, previous driver cancel released"

    # 유지 카운트는 DesireHelper에서 관리
    if self.carrot_lane_change_count > 0:
      atc_blinker_state = self.carrot_blinker_state
    elif carrotMan.carrotCmdIndex != self.carrot_cmd_index_last and carrotMan.carrotCmd == "LANECHANGE":
      self.carrot_cmd_index_last = carrotMan.carrotCmdIndex
      self.carrot_lane_change_count = int(0.2 / DT_MDL)
      self.carrot_blinker_state = BLINKER_LEFT if carrotMan.carrotArg == "LEFT" else BLINKER_RIGHT
      atc_blinker_state = self.carrot_blinker_state
    elif atc_type in ("turn left", "turn right"):
      if self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type == "turn left" else BLINKER_RIGHT
        self.atc_active = 1
        self.blinker_ignore = False
    elif atc_type in ("fork left", "fork right", "atc left", "atc right"):
      if self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type in ("fork left", "atc left") else BLINKER_RIGHT
        self.atc_active = 1
    else:
      self.atc_active = 0

    # 충돌 시 ATC 무효. 단, 반대쪽 램프가 ATC 자신의 이전 요청으로 켜진 것으로 확인되면(운전자 입력 없음, 램프 피드백
    # 유효, 비상깜빡이 아님) 충돌이 아닙니다: 새 방향 요청을 유지하고, 차량 측(blinker_kick)은 기존 램프가 완전히
    # 꺼진 뒤에만 새 방향을 켭니다.
    switching = False
    if driver_blinker_state != BLINKER_NONE and atc_blinker_state != BLINKER_NONE and driver_blinker_state != atc_blinker_state:
      if self.atc_active != 2 and self.blinker_owner.atc_owned(driver_blinker_state):
        switching = True
      else:
        if self.atc_active != 2:
          self.atc_owner_event = (f"ATC: canceled, {'left' if driver_blinker_state == BLINKER_LEFT else 'right'} lamp" +
                                  f" owner={self.blinker_owner.name(driver_blinker_state)}")
        atc_blinker_state = BLINKER_NONE
        self.atc_active = 2
    if switching and not self.atc_owner_switching:
      self.atc_owner_event = (f"ATC: {'left' if driver_blinker_state == BLINKER_LEFT else 'right'} lamp is ATC's own," +
                              f" switching to {'left' if atc_blinker_state == BLINKER_LEFT else 'right'}")
    self.atc_owner_switching = switching

    atc_desire_enabled = atc_blinker_state in (BLINKER_LEFT, BLINKER_RIGHT)

    # blinker_ignore
    if driver_blinker_state == BLINKER_NONE:
      self.blinker_ignore = False
    if self.blinker_ignore:
      atc_blinker_state = BLINKER_NONE
      atc_desire_enabled = False

    # 타입 변경 1프레임 무시. 같은 타입이라도 다른 안내 지점이면 이전 대기 요청을 끝내고 새 요청으로 시작합니다.
    if self.atc_type != atc_type or item_changed:
      atc_desire_enabled = False
    self.atc_type = atc_type

    return atc_blinker_state, atc_desire_enabled

  def _canceled_item_turn_lamp(self, carstate, atc_type, atc_st):
    """The turn signal for the turn of a guidance item whose ATC lane change BSD canceled: the side, or NONE.

    Only ATC's own request for that turn (atc_st, after the driver-conflict rules), with valid lamp feedback, no
    hazard, no lever in use and no lamp lit by anyone but ATC on that side. Transitions go to desireLog."""
    side = TURN_TYPES.get(atc_type, BLINKER_NONE)
    state = ""
    if side == BLINKER_NONE or not self.atc_canceled.bsd:
      side = BLINKER_NONE
    elif atc_st != side:
      side, state = BLINKER_NONE, "held: ATC request withdrawn"
    elif not getattr(carstate, 'blinkerLampFeedbackValid', False):
      side, state = BLINKER_NONE, "held: lamp feedback invalid"
    elif carstate.leftBlinker and carstate.rightBlinker:
      side, state = BLINKER_NONE, "held: hazard"
    elif carstate.blinkerLever != 0:
      side, state = BLINKER_NONE, "held: driver lever"
    else:
      lit = BLINKER_LEFT if carstate.leftBlinker else BLINKER_RIGHT if carstate.rightBlinker else BLINKER_NONE
      if lit != BLINKER_NONE and not (lit == side and self.blinker_owner.atc_owned(lit)):
        side, state = BLINKER_NONE, f"held: lamp owner={self.blinker_owner.name(lit)}"
      else:
        state = "on"
    if state and state != self.atc_turn_lamp_state:
      name = 'left' if TURN_TYPES.get(atc_type) == BLINKER_LEFT else 'right'
      self.atc_owner_event = (f"ATC: lane change canceled ({self.atc_canceled.reason}), turn {name} signal only"
                              if state == "on" else f"ATC: turn {name} signal after canceled lane change {state}")
    self.atc_turn_lamp_state = state
    return side

  # ─────────────────────────────────────────────
  # per-side processing (핵심: 좌/우 모두 매 프레임 계산)
  # ─────────────────────────────────────────────
  def _process_sides(self, carstate, modeldata, radarState):
    # geometry (좌/우)
    # left: outer laneLines[0], current laneLines[1], edge[0], cur_prob laneLineProbs[1]
    self.left.update_lane_geometry(
      modeldata.laneLines[0], modeldata.laneLineProbs[0],
      modeldata.laneLines[1],
      modeldata.roadEdges[0],
      cur_prob=modeldata.laneLineProbs[1],
    )
    # right: outer laneLines[3], current laneLines[2], edge[1], cur_prob laneLineProbs[2]
    self.right.update_lane_geometry(
      modeldata.laneLines[3], modeldata.laneLineProbs[3],
      modeldata.laneLines[2],
      modeldata.roadEdges[1],
      cur_prob=modeldata.laneLineProbs[2],
    )

    # lane line info (HUD용 raw는 기존대로 leftLaneLine/rightLaneLine)
    self.left.update_lane_line_info(carstate.leftLaneLine)
    self.right.update_lane_line_info(carstate.rightLaneLine)

    # BSD 설정
    ignore_bsd = (self.laneChangeBsd < 0)

    # obstacles
    v_ego = carstate.vEgo
    # ms-xy1.0: carrot-wip 759cb3f37. The side lists let a receding corner track release the BSD hold early.
    self.left.update_obstacles(v_ego, radarState.leadLeft, carstate.leftBlindspot, ignore_bsd, bsd_hold_sec=1.0,
                               radar_objects=getattr(radarState, 'leadsLeft', ()))
    self.right.update_obstacles(v_ego, radarState.leadRight, carstate.rightBlindspot, ignore_bsd, bsd_hold_sec=1.0,
                                radar_objects=getattr(radarState, 'leadsRight', ()))

    # compute available (include BSD+object)
    if self.laneLineCheck >= 1:
      left_line_ok = self.left.lane_line_info_mod in (0, 5)
      right_line_ok = self.right.lane_line_info_mod in (0, 5)
    else:
      left_line_ok = self.left.lane_line_info_raw < 20
      right_line_ok = self.right.lane_line_info_raw < 20
    self.left.compute_lane_change_available(lane_line_info_lt_20=left_line_ok, ignore_bsd=ignore_bsd)
    self.right.compute_lane_change_available(lane_line_info_lt_20=right_line_ok, ignore_bsd=ignore_bsd)

    self.left.update_triggers()
    self.right.update_triggers()

    # externally readable
    self.lane_change_available_left = self.left.lane_change_available
    self.lane_change_available_right = self.right.lane_change_available

  def _get_selected_side(self, blinker_state: int) -> SideState:
    return self.left if blinker_state == BLINKER_LEFT else self.right

  def _update_one_touch_bsd(self, carstate, *, lateral_active, bsd_car_state_fresh):
    """Side of the driver's one-touch with a car in its blind spot, for the cluster's amber lane. Display only."""
    request = (self.prev_left_stalk_count, self.prev_right_stalk_count)
    if (self.lane_change_state == LaneChangeState.laneChangeFinishing
        or (self.lane_change_state == LaneChangeState.laneChangeStarting and self.lane_crossing.crossed)):
      if not self._one_touch_held(carstate):
        self.one_touch_bsd.end(self.lane_change_stalk_counts)
    # The first 0.3 s with the lever down may still become a latch.
    one_touch = (self.one_touch_triggered and self.stalk_max_level == 1
                 and (carstate.blinkerLever == 0 or self.stalk_press_timer >= 0.3))
    side = self.one_touch_bsd.update(request, one_touch=one_touch, side=self.stalk_direction,
                                     latched=carstate.blinkerLever == 2,
                                     left_lamp=bool(carstate.leftBlinker), right_lamp=bool(carstate.rightBlinker))
    self.one_touch_obstacle_direction = BLINKER_NONE
    if (side == BLINKER_NONE or not lateral_active or not bsd_car_state_fresh or self.maneuver_type == "turn"
        or carstate.vEgo < LANE_CHANGE_SPEED_MIN):
      return
    state = self._get_selected_side(side)
    if state.bsd_detected_now or state.bsd_hold_counter > 0:
      self.one_touch_obstacle_direction = side

  def _update_lane_change_blocked(self, carstate, side, driver_enabled, blinker_state):
    # Export a wait reason only for a released physical one-touch request.
    # This observes the final FSM state and does not change its start gates.
    if (self.lane_change_state != LaneChangeState.preLaneChange or side is None
        or not driver_enabled or not self.one_touch_triggered or self.one_touch_completed
        or self.bsd_stalk_cancelled or carstate.blinkerLever != 0 or self.stalk_max_level != 1
        or self.stalk_direction != blinker_state
        or blinker_state not in (BLINKER_LEFT, BLINKER_RIGHT)
        or carstate.vEgo < LANE_CHANGE_SPEED_MIN
        or not (side.lane_available or side.edge_available)
        or self.lane_change_delay > 0):
      return

    torque_cond = carstate.steeringTorque > 0 if blinker_state == BLINKER_LEFT else carstate.steeringTorque < 0
    torque_applied = carstate.steeringPressed and torque_cond
    if (self.laneChangeNeedTorque > 0 or self.next_lane_change) and not torque_applied:
      return
    bsd_blocked = (self.laneChangeBsd >= 0 and side.bsd_hold_counter > 0
                   and (self.laneChangeBsd == 1 or not torque_applied))
    if bsd_blocked:
      self.lane_change_blocked = 1
    elif not side.side_object_detected:
      line_blocked = (side.lane_line_info_mod not in (0, 5) if self.laneLineCheck >= 1
                      else side.lane_line_info_raw >= 20)
      if line_blocked and not (self.laneLineCheck >= 2 and torque_applied):
        self.lane_change_blocked = 2

  def _update_lane_change_wait_reason(self, carstate, ovt_enabled, bsd_car_state_fresh):
    # Observes the final FSM state for the HUD only; the start gates above are unchanged.
    self.lane_change_wait_reason = LANE_CHANGE_WAIT_NONE
    if self.lane_change_state != LaneChangeState.preLaneChange:
      return
    if self.lane_change_direction not in (LaneChangeDirection.left, LaneChangeDirection.right):
      # The frame that entered preLaneChange: the start gate has not run and no direction is set yet,
      # so torque cannot start anything (selfdrived used to show "Steer Right" for this frame).
      self.lane_change_wait_reason = LANE_CHANGE_WAIT_NOT_READY
      return
    left = self.lane_change_direction == LaneChangeDirection.left
    side = self.left if left else self.right
    # Same rule as the start gate: with LaneChangeBsd=1 torque never starts during BSD or its hold,
    # and an overtake always waits for its own BSD hold.
    bsd_holds = ((self.laneChangeBsd == 1 and side.bsd_hold_counter > 0)
                 or (ovt_enabled and self.auto_overtake.bsd_active(BLINKER_LEFT if left else BLINKER_RIGHT)))
    if bsd_holds:
      self.lane_change_wait_reason = LANE_CHANGE_WAIT_BSD
    elif not side_bsd_data_valid(carstate, side.name, car_state_fresh=bsd_car_state_fresh):
      self.lane_change_wait_reason = LANE_CHANGE_WAIT_BSD_DATA
    elif self.atc_lamp_gate and not (self.lane_change_delay == 0
                                     and self.atc_lamp_confirm.ready(carstate, self.laneChangeDelay)):
      self.lane_change_wait_reason = LANE_CHANGE_WAIT_LAMP
    elif not self.torque_start_ready:
      # Any other start condition still refuses torque (LaneChangeDelay, no target lane, side object,
      # one-touch lamp guard, overtake not ready): no "Steer ... to Start" invitation.
      self.lane_change_wait_reason = LANE_CHANGE_WAIT_NOT_READY

  # ─────────────────────────────────────────────
  # main update
  # ─────────────────────────────────────────────
  def update(self, carstate, modeldata, lateral_active, lane_change_prob, carrotMan, radarState, *,
             overtake_inputs_valid=False, bsd_car_state_fresh=True, radar_state_fresh=True, carrot_man_fresh=True,
             gps_location=None, gps_fresh=False, now_unix_s=None, engaged=False):
    # engaged: 크루즈 주행 중(carControl.enabled). 블루투스 리모컨 버튼은 이때만 받습니다.
    self.lane_change_blocked = 0
    self.torque_start_ready = False
    self.lane_change_torque_required = False
    needs_input = False
    torque_only = False
    overtake_aborted = False
    previous_lane_change_state = self.lane_change_state
    desire_log_at_start = self.desireLog
    self.frame += 1
    self._update_params_periodic()
    if math.isfinite(carstate.vEgo) and carstate.vEgo > 0.:
      self.odometer += carstate.vEgo * DT_MDL
    # Guidance that stopped arriving or whose distance is not verified identifies no item: it neither ends nor
    # matches a canceled request (atc_request.py).
    self.atc_guidance_block = atc_guidance_block(carrotMan, carrot_man_fresh)
    atc_item_prev = self.atc_item_now
    atc_guidance_known = carrot_man_fresh and self.atc_guidance_block in ("", "guidance point passed")
    self.atc_item_now = atc_item(carrotMan, self.odometer) if atc_guidance_known else NO_ITEM
    atc_item_changed = (atc_item_prev.turn_info > 0 and self.atc_item_now.turn_info > 0
                        and not same_item(atc_item_prev, self.atc_item_now))
    # An ATC lane change in progress finishes under the guidance it started with (no forced return, no lamp change);
    # a new ATC request needs current guidance before its point.
    atc_executing = self.lane_change_state == LaneChangeState.laneChangeStarting and self.lane_change_atc_request
    if atc_executing:
      atc_type_now = self.atc_type
    elif self.atc_guidance_block:
      atc_type_now = "none"
      self.desireLog = f"ATC: {self.atc_guidance_block}"
    else:
      atc_type_now = carrotMan.atcType
    self._make_model_turn_speed(modeldata)

    # ▼▼▼ [수정] 깜빡이 레버 물리 상태(Debounce) 추적 로직 ▼▼▼
    lever_changed = (carstate.leftBlinkerStalkCount + self.remote_left_taps != self.prev_left_stalk_count
                     or carstate.rightBlinkerStalkCount + self.remote_right_taps != self.prev_right_stalk_count)
    self.remote_signal.update(carstate, engaged=engaged, lateral_active=lateral_active,
                              lane_change_allowed=lateral_active and carstate.vEgo >= LANE_CHANGE_SPEED_MIN,
                              lever_used=lever_changed or carstate.blinkerLever != 0)
    if self.remote_signal.one_touch:
      self.remote_left_taps += self.remote_signal.side == BLINKER_LEFT
      self.remote_right_taps += self.remote_signal.side == BLINKER_RIGHT
    left_stalk_count = carstate.leftBlinkerStalkCount + self.remote_left_taps
    right_stalk_count = carstate.rightBlinkerStalkCount + self.remote_right_taps
    left_stalk_changed = left_stalk_count != self.prev_left_stalk_count
    right_stalk_changed = right_stalk_count != self.prev_right_stalk_count

    # 새로운 레버 조작(Count 변화)이 감지되면 타이머 및 상태 갱신
    if left_stalk_changed or right_stalk_changed:
      self.bsd_cancelled = False
      self.bsd_stalk_cancelled = False
      self.atc_bsd_wait_direction = BLINKER_NONE
      self.one_touch_completed = False
      self.stalk_direction = BLINKER_LEFT if left_stalk_changed and not right_stalk_changed else \
                             BLINKER_RIGHT if right_stalk_changed and not left_stalk_changed else BLINKER_NONE
      self.one_touch_lamp_guard.begin(
        self.stalk_direction,
        monitor_available=getattr(carstate, 'blinkerLampMonitorAvailable', False),
      )
      self.manual_crossing.reset()
      self.manual_crossed = False
      self.prev_left_stalk_count = left_stalk_count
      self.prev_right_stalk_count = right_stalk_count
      self.atc_canceled.driver_asked(LaneChangeDirection.left if self.stalk_direction == BLINKER_LEFT else
                                      LaneChangeDirection.right if self.stalk_direction == BLINKER_RIGHT else None)
      self.stalk_press_timer = 0.0
      self.stalk_max_level = 1 if self.remote_signal.one_touch else 0

      # 💡 핵심: 톡 칠 때마다 즉시 다시 트리거를 살림 (연속 차선 변경 허용)
      if self.lane_change_state != LaneChangeState.off:
          self.one_touch_triggered = True
      else:
          self.one_touch_triggered = False

    # 레버가 도달한 최대 깊이(1: 원터치, 2: 완전 체결) 갱신
    if carstate.blinkerLever > self.stalk_max_level:
      self.stalk_max_level = carstate.blinkerLever

    if self.stalk_press_timer < 2.0:
      self.stalk_press_timer += DT_MDL

    # 원터치 확정 로직 (0.3초 안에 완전 체결이 되지 않고 1까지만 갔다면 원터치)
    if self.stalk_max_level == 1 and self.stalk_press_timer >= 0.3:
      self.one_touch_triggered = True
    elif carstate.blinkerLever == 0 and self.stalk_max_level == 1 and self.stalk_press_timer > 0:
      # 0.3초 전에 레버가 다시 0으로 튕겨 올라왔어도 원터치로 확정
      self.one_touch_triggered = True

    # 완전 체결(2)이 감지되었다면 원터치 동작은 무조건 취소 (메뉴얼 턴/수동 조향용)
    if self.stalk_max_level == 2:
      self.one_touch_triggered = False
      self.one_touch_lamp_guard.reset()
    else:
      # The debounced carState blinkers may remain true after the factory's
      # third/final flash. Track fresh physical CAN lamp edges independently.
      self.one_touch_lamp_guard.update(
        DT_MDL, feedback_valid=getattr(carstate, 'blinkerLampFeedbackValid', False),
        left_on=getattr(carstate, 'leftBlinkerLampRaw', False),
        right_on=getattr(carstate, 'rightBlinkerLampRaw', False),
      )
      if (self.one_touch_triggered and carstate.blinkerLever == 0
          and self.one_touch_lamp_guard.expired
          and self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange)):
        self._consume_lane_change_request(carrotMan, "One-touch lamp ended before lane change")

    # 💡 [핵심 수정] 깜빡이 램프가 모두 꺼졌을 때의 처리
    # 차선 변경 로직이 완전히 종료(off)된 상태에서 깜빡이가 꺼져 있어야만 트리거 해제
    # (차선 변경 도중에 깜빡이가 먼저 꺼져도, FSM이 돌아가고 있다면 트리거 유지)
    if carstate.leftBlinker == 0 and carstate.rightBlinker == 0:
      if self.lane_change_state == LaneChangeState.off:
        self.one_touch_triggered = False
    # ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

    new_atc_command = (carrotMan.carrotCmd == "LANECHANGE"
                       and carrotMan.carrotCmdIndex != self.carrot_cmd_index_last)
    new_atc_maneuver = (atc_type_now != self.atc_type and atc_type_now in
                        ("turn left", "turn right", "fork left", "fork right", "atc left", "atc right"))
    if new_atc_command or new_atc_maneuver:
      self.bsd_cancelled = False
      self.atc_bsd_wait_direction = BLINKER_NONE
    if new_atc_command:
      self.atc_canceled.reset()  # an explicit new ATC command is a new request
    # 새로운 ATC 요청이 와도 취소된 물리 레버 입력은 새 레버 조작 전까지 소비 상태입니다.
    if self.bsd_stalk_cancelled or self.one_touch_completed:
      self.one_touch_triggered = False

    # counts
    self.carrot_lane_change_count = max(0, self.carrot_lane_change_count - 1)
    self.lane_change_delay = max(0.0, self.lane_change_delay - DT_MDL)

    v_ego = carstate.vEgo
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # per-side compute (좌/우 모두)
    self._process_sides(carstate, modeldata, radarState)
    # Evaluated every frame so that the confirmation needs an unbroken run of clear frames.
    right_clear_now = right_admission_clear(carstate, self.right, radarState, car_state_fresh=bsd_car_state_fresh,
                                            radar_state_fresh=radar_state_fresh)
    atc_right_admission_ready = self.atc_right_admission.update(
      right_clear_now, int(getattr(modeldata, "timestampEof", 0)), line_raw=carstate.rightLaneLine,
      waiting=self.lane_change_state == LaneChangeState.preLaneChange)
    right_line_undecided = self.atc_undecided_line.update(
      line_undecided(carstate, self.right, car_state_fresh=bsd_car_state_fresh), int(getattr(modeldata, "timestampEof", 0)))

    # 고속도로 분기 1km 이내 사전 차로 이동(기본 꺼짐): 대상 방향을 ATC 차선변경 요청으로 보냅니다.
    # 취소된 ATC 지점(atc_canceled)이나 사전 이동이 취소된 지점에서는 다시 요청하지 않습니다.
    pre_lane_canceled = self.atc_pre_lane_canceled.update(self.atc_item_now, self.odometer)
    atc_item_canceled = (self.atc_canceled.item is not None and self.atc_item_now.turn_info > 0
                         and same_item(self.atc_canceled.item, self.atc_item_now))
    pre_lane_candidate = BLINKER_NONE
    if not (atc_executing or self.atc_guidance_block or pre_lane_canceled or atc_item_canceled):
      pre_lane_candidate = pre_lane_direction(
        enabled=self.atcPreLaneChange, lateral_active=lateral_active, carrot_man=carrotMan,
        carrot_man_fresh=carrot_man_fresh, carstate=carstate, left_side=self.left, right_side=self.right,
        now_ns=time.monotonic_ns())
    self.atc_pre_lane_direction = self.atc_pre_lane_signal.update(pre_lane_candidate, DT_MDL)
    if self.atc_pre_lane_direction != BLINKER_NONE:
      atc_type_now = effective_atc_type(atc_type_now)
      if atc_type_now != self.atc_type:
        # The same rule as a newly announced maneuver (new_atc_maneuver).
        self.bsd_cancelled = False
        self.atc_bsd_wait_direction = BLINKER_NONE

    # desire state from model
    self._check_desire_state(modeldata, carstate, self.maneuver_type)

    # 버스전용차로 운영 상태와 ATC 참조용 차로 정보. 예외가 FSM을 멈추지 않도록 미확인으로 되돌립니다.
    apply_schedule = self.busLaneSchedule == 1
    try:
      self.bus_operation = self.bus_lane_schedule.update(
        carstate=carstate, carrot_man=carrotMan, carrot_man_fresh=carrot_man_fresh, gps=gps_location,
        gps_fresh=gps_fresh, now_unix_s=time.time() if now_unix_s is None else now_unix_s)
      self.lane_context.update(modeldata, carstate, previous_lane_change_state, self.lane_change_direction,
                               bus_operation=self.bus_operation, apply_schedule=apply_schedule)
    except Exception:
      traceback.print_exc()
      self.bus_lane_schedule = BusLaneSchedule()
      self.bus_operation = BusOperation.UNKNOWN
      self.lane_context = LaneContext()

    # 자동 추월: 이전 프레임의 FSM 상태를 보고 이번 프레임의 차선변경 요청/깜빡이를 정합니다.
    # 추월 로직의 예외가 modeld(차선변경 FSM 전체)를 멈추지 않도록, 예외 시 추월만 초기화합니다.
    try:
      self.auto_overtake.update(
        carstate=carstate, modeldata=modeldata, radarState=radarState, carrotMan=carrotMan,
        lateral_active=lateral_active,
        enabled=bool(overtake_inputs_valid and overtake_mode(self.autoOvertake) > 0
                     and self.autoTurnControlEnabled),
        mode=overtake_mode(self.autoOvertake),
        need_torque=self.laneChangeNeedTorque, lane_change_delay=self.laneChangeDelay,
        driver_lever=(left_stalk_changed or right_stalk_changed or carstate.blinkerLever != 0
                      or self.remote_signal.tapped),
        fsm_state=previous_lane_change_state, fsm_direction=self.lane_change_direction,
        crossing_window_open=bool(self.bsd_abort_allowed
                                  and previous_lane_change_state == LaneChangeState.laneChangeStarting),
        bus_operation=self.bus_operation, apply_schedule=apply_schedule, sides=self.lane_context.sides,
      )
    except Exception:
      traceback.print_exc()
      self.auto_overtake = AutoOvertake()
      self.auto_overtake.cooldown = 10.0

    # blinkers
    self.atc_owner_event = ""
    self.blinker_owner.update(left_on=bool(carstate.leftBlinker), right_on=bool(carstate.rightBlinker),
                              feedback_valid=bool(getattr(carstate, 'blinkerLampFeedbackValid', False)),
                              lever=carstate.blinkerLever,
                              stalk_pressed=left_stalk_changed or right_stalk_changed or self.remote_signal.tapped,
                              dt=DT_MDL)
    driver_st, driver_changed, driver_enabled = self._update_driver_blinker(carstate)
    # 1단을 실제로 누르는 중에는 램프의 순간 소등과 무관하게 그 방향 입력을 유지합니다.
    if self._one_touch_held(carstate) and driver_st == BLINKER_NONE:
      driver_st = self.stalk_direction
      driver_enabled = self.laneChangeNeedTorque >= 0
    atc_st, atc_enabled = self._update_atc_blinker(carrotMan, driver_st, atc_type_now,
                                                   item_changed=atc_item_changed and not atc_executing)
    # 리모컨으로 반대 방향을 켜면 레버처럼 운전자가 우선입니다. 새 램프가 켜질 때까지 기다리지 않고 ATC 요청을 끝냅니다.
    if self.remote_signal.side != BLINKER_NONE and atc_st not in (BLINKER_NONE, self.remote_signal.side):
      if self.atc_active != 2:
        self.atc_owner_event = "ATC: canceled, Bluetooth remote signals the other side"
      atc_st, atc_enabled = BLINKER_NONE, False
      self.atc_active = 2
    # A type change ("fork right" <-> "... prepare", "atc right" -> "turn right") is not a new maneuver:
    # the guidance item whose ATC change was canceled stays canceled (no request). Only its turn signal is judged on
    # its own once the item becomes a turn after a BSD cancel: lamp only, never a lane change or a turn desire.
    if self.atc_canceled.update(self.atc_item_now, self.odometer) and self.carrot_lane_change_count == 0:
      atc_st = self._canceled_item_turn_lamp(carstate, atc_type_now, atc_st)
      atc_enabled = False
    else:
      self.atc_turn_lamp_state = ""

    # ATC 회전의 실제 완료 추적. 예외가 FSM을 멈추지 않도록 추적만 초기화합니다(완료 기록이 없으면 기존 동작).
    # modelV2.orientationRate.z는 우회전이 양수입니다(장치 좌표 z 아래 방향, 실차 로그에서 조향각과 부호 반대 확인).
    # 추적기는 좌회전 양수(조향각과 같은 부호)를 받습니다.
    try:
      yaw_z = modeldata.orientationRate.z
      self.atc_turn_tracker.update(
        atc_type=atc_type_now, item=self.atc_item_now, vehicle_navi=bool(getattr(carrotMan, "vehicleNaviAtcActive", False)),
        odometer=self.odometer, v_ego=carstate.vEgo, steering_deg=carstate.steeringAngleDeg,
        yaw_rate=-float(yaw_z[0]) if len(yaw_z) else math.nan, dt=DT_MDL)
    except Exception:
      traceback.print_exc()
      self.atc_turn_tracker = AtcTurnTracker()
    # 적용 모드에서만 carrot_serv에 완료된 회전을 알립니다(같은 방향의 현재 회전 안내 항목만 종료, atc_guidance.py).
    self.atc_turn_done_side = self.atc_turn_tracker.completed_side if self.atcTurnBlinkerOff == 1 else BLINKER_NONE
    # 완료된 회전의 안내(같은 항목)는 회전/차선변경 요청과 깜빡이를 다시 만들지 않습니다(적용 모드만).
    atc_turn_done = (self.atcTurnBlinkerOff == 1 and self.atc_turn_tracker.suppress
                     and self.carrot_lane_change_count == 0 and not atc_executing)
    if atc_turn_done:
      atc_st, atc_enabled = BLINKER_NONE, False

    # ATC 차선변경의 차로수·도로 구조 판단. 진행 중인 차선변경과 LANECHANGE 명령은 그대로 둡니다. 안내는 유지하고
    # 매 프레임 다시 판단하며, 적용 모드에서만 보류합니다. "atc left/right"는 요청과 깜빡이를, 회전("turn left/right")은
    # 그 방향 차선변경 시작만 보류합니다(회전 깜빡이와 회전 desire는 유지).
    gate = ("", "")
    atc_turn_type = atc_type_now in TURN_TYPES
    judged = ((atc_type_now in ("atc left", "atc right") or (atc_turn_type and atc_enabled))
              and atc_st in (BLINKER_LEFT, BLINKER_RIGHT) and not atc_executing and self.carrot_lane_change_count == 0)
    if judged:
      gate = self.lane_context.atc_lane_gate(atc_st)
      # 같은 안내 항목에서 판단이 허용 -> 보류로 바뀐 횟수. 한도에 이르면 그 항목은 보류로 남겨 무한 재시도하지 않습니다.
      if not same_item(self.atc_lane_gate_item, self.atc_item_now):
        self.atc_lane_gate_item, self.atc_lane_gate_drops = self.atc_item_now, 0
        self.atc_gate_dropout.reset()
      # 옆 차로 추정이 잠깐 불확실해지면 직전 판단을 최대 1초 유지해 재시도 횟수를 쓰지 않습니다.
      gate = self.atc_gate_dropout.update(atc_st, gate)
      if gate[0] and not self.atc_lane_gate[0] and self.atc_lane_gate_was_open:
        self.atc_lane_gate_drops += 1
      self.atc_lane_gate_was_open = not gate[0]
      if self.atc_lane_gate_drops >= ATC_LANE_GATE_MAX_DROPS:
        gate = ("hold", "retry limit for this guidance item")
    else:
      self.atc_lane_gate_was_open = False
      self.atc_gate_dropout.reset()
    self.atc_lane_gate_event = ""
    # 상태 변화만 기록합니다. 보류 사유끼리 바뀌는 깜빡임(차로 추정 소실 등)은 1초에 한 번까지만 남깁니다.
    reason_flicker = bool(gate[0] and self.atc_lane_gate[0]) and self.frame - self.atc_lane_gate_log_frame < 20
    # The request ending (cancel, guidance end) is logged by its own reason, not here.
    if judged and gate != self.atc_lane_gate and (gate[0] or self.atc_lane_gate[0]) and not reason_flicker:
      self.atc_lane_gate_log_frame = self.frame
      mode = "apply" if self.atcLaneCountGate == 1 else "shadow"
      self.atc_lane_gate_event = f"ATC lane gate [{mode}] {atc_type_now}: {gate_text(gate)} | {self.lane_context.summary}"
    elif (judged and self.atc_gate_dropout.holding and self.atc_gate_dropout.dropout_timer < DT_MDL * 1.5
          and self.frame - self.atc_lane_gate_log_frame >= 20):
      # 소실을 이어 준 시작 프레임만 기록합니다(1초에 한 번까지).
      self.atc_lane_gate_log_frame = self.frame
      mode = "apply" if self.atcLaneCountGate == 1 else "shadow"
      summary = self.lane_context.summary
      self.atc_lane_gate_event = f"ATC lane gate [{mode}] {atc_type_now}: estimate dropout, kept {gate_text(gate)} | {summary}"
    self.atc_lane_gate = gate
    # 분기 안내("fork left/right")는 진출 차로가 새로 열리는 곳이라 설정값과 무관하게 판단을 기록만 합니다.
    self.atc_fork_record.update(
      atc_type_now in ("fork left", "fork right") and atc_st in (BLINKER_LEFT, BLINKER_RIGHT)
      and not atc_executing and self.carrot_lane_change_count == 0,
      atc_type_now, self.atc_item_now, atc_st, self.lane_context)
    atc_turn_lane_change_held = bool(gate[0] and self.atcLaneCountGate == 1 and atc_turn_type)
    if gate[0] and self.atcLaneCountGate == 1 and not atc_turn_type:
      atc_st, atc_enabled = BLINKER_NONE, False

    # blinker_ignore만으로는 운전자 원터치 입력을 차단할 수 없습니다.
    if (self.bsd_stalk_cancelled or self.one_touch_completed) and carstate.blinkerLever != 2:
      driver_enabled = False
    if self.bsd_cancelled:
      atc_enabled = False

    # 자동 추월 요청은 운전자 입력과 ATC 요청이 없을 때만 ATC 요청처럼 FSM에 들어갑니다.
    # 모드 2는 운전자 토크 승인 전에는 요청이 없습니다(FSM off, 실제 깜빡이 없음, 계기판 차선 점멸만).
    ovt_enabled = (self.auto_overtake.request in (BLINKER_LEFT, BLINKER_RIGHT)
                   and not self.auto_overtake.approval_pending
                   and not driver_enabled and not atc_enabled)
    if ovt_enabled:
      atc_st = self.auto_overtake.request
      atc_enabled = True

    desire_enabled = driver_enabled or atc_enabled
    blinker_state = driver_st if driver_enabled else atc_st

    # 사전 차로 이동이 요청을 소유하는 경우. 우측은 대기 상태에서 새로 센 연속 확인으로만 토크 없이 시작합니다.
    self.atc_pre_lane_move = bool(self.atc_pre_lane_direction != BLINKER_NONE and atc_enabled and not driver_enabled
                                  and not ovt_enabled and self.carrot_lane_change_count == 0
                                  and atc_st == self.atc_pre_lane_direction)
    pre_lane_right = self.atc_pre_lane_move and atc_st == BLINKER_RIGHT
    pre_lane_right_ready = self.atc_pre_lane_admission.update(
      right_clear_now and pre_lane_right and self.lane_change_state == LaneChangeState.preLaneChange,
      int(getattr(modeldata, "timestampEof", 0)))

    # 선택된 side (FSM은 이 side만 참고)
    side = self._get_selected_side(blinker_state) if blinker_state in (BLINKER_LEFT, BLINKER_RIGHT) else None

    # 자동 시작 전 수동 횡단도 같은 원터치의 1회 완료로 처리합니다.
    pending_driver = (self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange)
                      and self.one_touch_triggered and not self.one_touch_completed
                      and carstate.blinkerLever != 2
                      and self.stalk_direction in (BLINKER_LEFT, BLINKER_RIGHT))
    self.manual_lane_move.observe(modeldata, carstate)
    if pending_driver:
      direction = "left" if self.stalk_direction == BLINKER_LEFT else "right"
      self.manual_crossed = self.manual_lane_move.update(direction) or self.manual_crossed
      if self.manual_crossing.direction is None:
        self.manual_crossing.begin(modeldata, direction)
      else:
        self.manual_crossed = self.manual_crossing.update(modeldata, direction) or self.manual_crossed
      # 계속 누르고 있는 입력은 다음 차로까지 진행하려는 의도이므로 놓을 때만 소비합니다.
      if self.manual_crossed and not self._one_touch_held(carstate):
        self.one_touch_bsd.end((self.prev_left_stalk_count, self.prev_right_stalk_count))
        self._consume_lane_change_request(carrotMan, "Manual lane change completed")
        driver_enabled = atc_enabled = desire_enabled = False
        blinker_state, side = BLINKER_NONE, None
    elif self.lane_change_state not in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.manual_crossing.reset()
      self.manual_crossed = False
    if not pending_driver:
      self.manual_lane_move.reset()
    manual_move_hold = driver_enabled and self.manual_lane_move.crossing
    atc_lane_change_requested = (
      atc_enabled and
      self.atc_type in ("fork left", "fork right", "atc left", "atc right")
    )
    # ATC 좌측 차선변경은 기존처럼 항상 토크가 필요합니다. 자동 추월/복귀는 별도 분기에서
    # LaneChangeNeedTorque 설정을 따르므로 여기에 포함하지 않습니다.
    atc_lane_change_manual_only = (
      atc_enabled and
      not driver_enabled and
      not ovt_enabled and
      self.atc_type in ("fork left", "atc left")
    )
    atc_lane_change_only = atc_lane_change_requested and not driver_enabled
    atc_owns_request = atc_enabled and not driver_enabled and not ovt_enabled
    # The LANECHANGE command is a 0.2 s pulse: it keeps its existing immediate start (not lamp-gated).
    atc_lamp_gate = self.atc_lamp_gate = atc_owns_request and self.carrot_lane_change_count == 0
    self.atc_lamp_confirm.update(carstate, blinker_state if atc_lamp_gate else BLINKER_NONE)
    earlier_exit = atc_lamp_gate and earlier_exit_hold(self.atc_type, carrotMan, carstate, self.lane_context.lanes)
    if earlier_exit != self.atc_earlier_exit and atc_lamp_gate and not self.atc_owner_event:
      self.atc_owner_event = "ATC: earlier exit on this side, " + ("start held" if earlier_exit else "passed")
    self.atc_earlier_exit = earlier_exit
    if not atc_owns_request or blinker_state != self.atc_bsd_wait_direction:
      self.atc_bsd_wait_direction = BLINKER_NONE
    # Do not treat a blocked->available retry as permission to cross solid/unknown lines.
    # Geometry-based ATC at the last lane still works when the lane/road edge opens up.
    atc_lane_change_retry_line_blocked = (
      atc_lane_change_only and
      side is not None and
      side.lane_line_info_mod not in (0, 5)
    )

    # auto lane change trigger (기존 로직 유지하되 side 기반)
    auto_lane_change_trigger = False
    if desire_enabled and side is not None:
      # carrot_lane_change_count>0이면 강제 허용
      if self.carrot_lane_change_count > 0:
        auto_lane_change_trigger = side.lane_change_available
      else:
        # 기존 조건: edge_available + (trigger or appeared) + not side_object_detected
        auto_lane_change_trigger = (
          self.auto_lane_change_enable and
          (not atc_lane_change_manual_only) and
          side.edge_available and
          (side.lane_available_trigger or side.lane_appeared) and
          (not side.side_object_detected) and
          (side.bsd_hold_counter == 0)
        )
      self.desireLog = (
        f"{side.name}:ALC={self.auto_lane_change_enable}, "
        #f"L={side.lane_available},E={side.edge_available}, "
        #f"T={side.lane_available_trigger},A={side.lane_appeared}, "
        #f"OBJ={side.side_object_detected},BSD={side.bsd_hold_counter>0}"
      )
    else:
      self.auto_lane_change_enable = False
      self.next_lane_change = False

    # ───────────────────────── FSM ─────────────────────────
    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.turn_direction = TurnDirection.none
      self.maneuver_type = "none"
      if self.lane_change_timer > LANE_CHANGE_TIME_MAX and (self.one_touch_triggered or self.lane_change_driver_request):
        # 누른 채 연속 변경의 차로 사이 대기도 같은 한도로 끝내되, 실행 시간 초과와 구분해 기록합니다.
        self._consume_lane_change_request(
          carrotMan, "Held lane change wait timeout" if self.held_repeat_pending else "Lane change timeout")
        desire_enabled = False

    elif self.desire_disable_count > 0:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.turn_direction = TurnDirection.none
      self.maneuver_type = "none"

    else:
      # classify maneuver type using selected side
      if desire_enabled and side is not None:
        new_type = classify_maneuver_type(
          blinker_state=blinker_state,
          carstate=carstate,
          side=side,
          turn_desire_state=self.turn_desire_state,
          atc_type=self.atc_type,
          old_type=self.maneuver_type,
        )
      else:
        new_type = "none"

      # switching rules
      if self.maneuver_type == "lane_change" and new_type == "turn" and self.lane_change_state not in (
        LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting
      ):
        self.maneuver_type = "turn"
        self.lane_change_state = LaneChangeState.off
      elif self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
        self.maneuver_type = new_type

      # ─ TURN mode ─
      if desire_enabled and self.maneuver_type == "turn" and self.enable_turn_desires:
        self.lane_change_state = LaneChangeState.off
        if self.turn_disable_count > 0:
          self.turn_direction = TurnDirection.none
          self.lane_change_direction = LaneChangeDirection.none
        else:
          self.turn_direction = TurnDirection.turnLeft if blinker_state == BLINKER_LEFT else TurnDirection.turnRight
          self.lane_change_direction = self.turn_direction

      # ─ Lane change FSM ─
      else:
        self.turn_direction = TurnDirection.none

        if self.lane_change_state == LaneChangeState.off:
          if desire_enabled and not self.prev_desire_enabled and not below_lane_change_speed and side is not None:
            # ▼▼▼ [수정] 원터치 조작이거나, 자동차선변경(ATC)일 때만 차선변경 로직 진입 허용 ▼▼▼
            if self.one_touch_triggered or atc_enabled or self.carrot_lane_change_count > 0:
              self.lane_change_state = LaneChangeState.preLaneChange
              self.lane_change_ll_prob = 1.0
              self.lane_change_delay = self.laneChangeDelay

              # 맨 끝 차선이 아니면, ATC 자동 차선변경 비활성
              # (원본 유지: 차선 존재하거나 geom 가능하면 auto off, 아니면 on)
              lane_exist_counter_side = side.lane_exist_count.counter
              lane_change_available_geom = side.lane_change_available_geom
              self.auto_lane_change_enable = False if (lane_exist_counter_side > 0 or lane_change_available_geom) else True
              self.next_lane_change = False

        elif self.lane_change_state == LaneChangeState.preLaneChange:
          if side is None:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none
          else:
            self.lane_change_direction = LaneChangeDirection.left if blinker_state == BLINKER_LEFT else LaneChangeDirection.right

            # torque direction cond
            torque_cond = (carstate.steeringTorque > 0) if blinker_state == BLINKER_LEFT else (carstate.steeringTorque < 0)
            torque_applied = carstate.steeringPressed and torque_cond

            # BSD config
            ignore_bsd = (self.laneChangeBsd < 0)
            block_lanechange_bsd = (self.laneChangeBsd == 1)
            bsd_active = (side.bsd_hold_counter > 0) and (not ignore_bsd)
            side_clear_without_line = (side.lane_available or side.edge_available) and \
                                      (not side.side_object_detected) and (not bsd_active)
            atc_driver_confirm = atc_lane_change_requested and driver_enabled
            atc_geometry_release = atc_lane_change_only and auto_lane_change_trigger
            atc_line_release = (atc_driver_confirm or atc_geometry_release) and side_clear_without_line
            # 우측 진출만: 차선이 "미확정"이면 운전자 토크로 시작할 수 있습니다. 토크 없이는 아무것도 시작하지 않습니다.
            atc_undecided_torque = (atc_lane_change_only and atc_lamp_gate and not pre_lane_right
                                    and blinker_state == BLINKER_RIGHT and self.atc_type == "fork right"
                                    and right_line_undecided and side_clear_without_line)

            if not desire_enabled or below_lane_change_speed:
              self.lane_change_state = LaneChangeState.off
              self.lane_change_direction = LaneChangeDirection.none
            elif ovt_enabled:
              # 자동 추월/복귀: 깜빡이 점등이 확인되고(LaneChangeDelay 설정 시 그 시간 후) 대상 차로가 비어야 시작합니다.
              # BSD는 LaneChangeBsd 설정과 무관하게 항상 확인하고, 차선 종류(점선)는 추월 모듈이 확인합니다.
              ovt_ready = (self.auto_overtake.start_allowed
                           and (side.lane_available or side.edge_available)
                           and not side.side_object_detected
                           and not self.auto_overtake.bsd_active(blinker_state))
              if self.auto_overtake.requires_torque:
                # 모드 2: 대기 중 순간 토크 1회로 받은 승인(유지 불필요) 이후, 실제 램프 점등 확인과
                # 안전 조건 재검사를 통과한 프레임에서 시작합니다. 승인은 안전 조건을 대신하지 않습니다.
                ovt_start = ovt_ready and self.auto_overtake.torque_approved
              else:
                ovt_start = ovt_ready and (self.laneChangeNeedTorque <= 0 or torque_applied)
              if ovt_start:
                self.lane_change_state = LaneChangeState.laneChangeStarting
              self.torque_start_ready = ovt_ready
              # Mode 2 already requested approval before entering this state.
              needs_input = not self.auto_overtake.requires_torque and self.laneChangeNeedTorque > 0
            else:
              # 차선변경 시작 조건:
              solid_line_blocked = (self.laneLineCheck >= 2) and (not side.lane_change_available_geom) and \
                                   (side.lane_available or side.edge_available)
              block_released = side.lane_change_available_released
              # Retry the active ATC request if missing BSD data alone blocked its start.
              bsd_retry = self.atc_bsd_wait_direction == blinker_state and side.lane_change_available
              block_released_auto = (block_released or bsd_retry) and not atc_lane_change_retry_line_blocked
              start_gate = (side.lane_change_available_geom and self.lane_change_delay == 0) or \
                           side.lane_line_info_edge_detect or solid_line_blocked or block_released_auto or \
                           atc_line_release or atc_undecided_torque

              # After the third physical OFF edge, do not launch a delayed
              # one-touch lane change until a *fourth actual ON* is observed.
              # A mere transmitted hold bit is not proof the OEM lamp obeyed.
              physical_lamp_ready = (
                carstate.blinkerLever == 2
                or not self.one_touch_triggered
                or self.one_touch_lamp_guard.start_allowed
              )
              # 시작 판단을 조향 입력에 대한 함수로 둡니다. 실제 판단은 현재 토크로, HUD(torque_start_ready)는
              # "지금 토크를 주면 시작되는가"를 같은 함수로 확인합니다.
              pre_lane_right_start = (pre_lane_right and blinker_state == BLINKER_RIGHT and pre_lane_right_ready
                                      and admission_applies(side))

              def gate_starts(torque):
                if not (start_gate and physical_lamp_ready):
                  return False
                if solid_line_blocked:
                  return atc_line_release or (torque and not (bsd_active and block_lanechange_bsd))
                if bsd_active:
                  return torque and not block_lanechange_bsd
                if self.laneChangeNeedTorque > 0 or self.next_lane_change:
                  return torque
                if driver_enabled:
                  # driver blinker면 바로 시작(원본 유지)
                  # 단, object/bzd 막힘은 side.lane_change_available에서 걸림
                  return side.lane_change_available or atc_line_release
                if torque or ((not atc_lane_change_manual_only) and (
                  auto_lane_change_trigger or side.lane_line_info_edge_detect or block_released_auto
                  or pre_lane_right_start
                )):
                  # 여기서는 시작 직전 안전성 체크
                  return side.lane_change_available or atc_line_release or bool(torque and atc_undecided_torque)
                return False

              if gate_starts(torque_applied):
                self.lane_change_state = LaneChangeState.laneChangeStarting
              self.torque_start_ready = gate_starts(True)
              # Do not prompt for optional torque during automatic dashed-line confirmation.
              needs_input = (not torque_applied and not bsd_active and not (atc_turn_lane_change_held and atc_owns_request)
                             and not is_solid(side.lane_line_info_raw)
                             and (self.laneChangeNeedTorque > 0 or self.next_lane_change or atc_lane_change_manual_only
                                  or atc_undecided_torque))

              if (self.lane_change_state == LaneChangeState.laneChangeStarting and atc_owns_request
                  and not side_bsd_data_valid(carstate, side.name, car_state_fresh=bsd_car_state_fresh)):
                self.lane_change_state = LaneChangeState.preLaneChange
                self.atc_bsd_wait_direction = blinker_state
                self.desireLog = f"ATC: {side.name} BSD data unavailable"

              # 우측 ATC가 알려진 점선을 토크 없이 넘는 경우: 기존 1프레임 트리거는 요청을 무장만 하고,
              # 전체 조건이 ADMISSION_CONFIRM_S 동안 끊김 없이 유지되어야 시작합니다(atc_admission.py).
              # 준비 조건에 BSD 데이터 유효성이 포함되므로 무장 후 시작도 위의 데이터 확인을 우회하지 않습니다.
              # 미확인·황색 판정이 먼저 들어와도 이후 유효한 점선이 확인될 때까지 시작 요청만 기억합니다.
              after_right_solid = atc_lamp_gate and blinker_state == BLINKER_RIGHT and self.atc_right_admission.after_solid
              atc_right_auto = (atc_owns_request and blinker_state == BLINKER_RIGHT and not torque_applied
                                and self.atc_type in ("fork right", "atc right")
                                and (admission_applies(side) or (after_right_solid and side.lane_line_info_mod == 0)))
              if not atc_right_auto:
                self.atc_right_admission.armed = False
              elif self.lane_change_state == LaneChangeState.laneChangeStarting and not atc_right_admission_ready:
                self.lane_change_state = LaneChangeState.preLaneChange
                self.atc_right_admission.armed = True
                self.desireLog = "ATC right: confirming the dashed-line admission"
              elif (self.atc_right_admission.armed and atc_right_admission_ready
                    and self.laneChangeNeedTorque <= 0 and not self.next_lane_change):
                self.lane_change_state = LaneChangeState.laneChangeStarting

              # 모든 ATC 시작 경로: LaneChangeDelay가 지나고, 램프 피드백이 있는 차량은 요청한 램프가 실제로 켜진 뒤에만
              # 시작합니다. 1프레임 트리거는 무장만 하고, 준비되면 시작 조건을 다시 모두 확인합니다.
              atc_lamp_ready = self.lane_change_delay == 0 and self.atc_lamp_confirm.ready(carstate, self.laneChangeDelay)
              if not atc_lamp_gate:
                self.atc_lamp_armed = False
              elif self.lane_change_state == LaneChangeState.laneChangeStarting and not atc_lamp_ready:
                self.lane_change_state = LaneChangeState.preLaneChange
                self.atc_lamp_armed = True
                self.desireLog = f"ATC: waiting for the {side.name} turn signal"
              elif (self.atc_lamp_armed and atc_lamp_ready
                    and self.lane_change_state == LaneChangeState.preLaneChange
                    and side.lane_change_available and not bsd_active
                    and (torque_applied or not (atc_lane_change_manual_only or self.laneChangeNeedTorque > 0
                                                or self.next_lane_change))
                    and (not atc_right_auto or atc_right_admission_ready)
                    and side_bsd_data_valid(carstate, side.name, car_state_fresh=bsd_car_state_fresh)):
                self.lane_change_state = LaneChangeState.laneChangeStarting
              # HUD: the armed request restarts with torque under the same conditions (torque also ends the
              # dashed-line admission wait, which applies only without torque).
              if (self.atc_lamp_armed and atc_lamp_ready and side.lane_change_available and not bsd_active
                  and side_bsd_data_valid(carstate, side.name, car_state_fresh=bsd_car_state_fresh)):
                self.torque_start_ready = True
              # Sound only. A right ATC toward a lane that was there all along has no torque-free trigger (a new lane,
              # solid to dashed, a cleared obstacle), so it waits for torque. A start armed by one of them comes by itself
              # before the sound is due, or once the car ahead in the target lane gives way. If it does not, its line
              # cannot be confirmed (yellow dashed, no reading) and only torque starts it.
              waits_for_car_ahead = ((self.atc_right_admission.armed or self.atc_lamp_armed)
                                     and not (radar_state_fresh and right_front_clear(radarState)
                                              and right_time_gap_clear(radarState, v_ego)))
              atc_right_waits = (atc_lamp_gate and blinker_state == BLINKER_RIGHT and self.atc_type in ("fork right", "atc right")
                                 and not pre_lane_right and not atc_turn_lane_change_held and not waits_for_car_ahead)
              # LaneLineCheck 2: the driver's own request waits for torque until an undecided line is reported dashed.
              driver_line_waits = driver_enabled and solid_line_blocked and not atc_line_release
              torque_only = ((atc_right_waits or driver_line_waits) and not torque_applied and not bsd_active
                             and not side.side_object_detected and not is_solid(side.lane_line_info_raw))

              # 사전 차로 이동의 우측 토크 없는 시작은 어느 경로든 알려진 점선과 새 연속 확인이 있어야 합니다.
              if (self.lane_change_state == LaneChangeState.laneChangeStarting and pre_lane_right
                  and not torque_applied and not pre_lane_right_start):
                self.lane_change_state = LaneChangeState.preLaneChange
                self.desireLog = "ATC pre-lane: confirming the right dashed-line admission"

              # 앞쪽 다른 진출로 구간에서는 토크 없이 시작하지 않고, 핸들을 돌리라고 안내하지도 않습니다. 운전자가 직접 준
              # 토크는 그대로 시작합니다. 그 진출로를 지난 뒤에는 확인된 점선이 계속 이어진 경우에만 이 요청으로 시작하고,
              # 그 밖에는 내 진출 차로가 열릴 때의 새 신호를 기다립니다.
              if earlier_exit and not torque_applied:
                if self.lane_change_state == LaneChangeState.laneChangeStarting or self.atc_lamp_armed:
                  self.atc_right_admission.armed = self.atc_right_admission.armed or atc_right_auto
                  self.lane_change_state = LaneChangeState.preLaneChange
                  self.desireLog = f"ATC: {side.name} change held for an earlier exit"
                self.atc_lamp_armed = False
                self.torque_start_ready = False

              # 회전 안내 중 ATC가 소유한 차선변경은 차로수 판단이 보류·차단이면 시작하지 않습니다(대기만 유지).
              if (self.lane_change_state == LaneChangeState.laneChangeStarting and atc_turn_lane_change_held
                  and atc_owns_request):
                self.lane_change_state = LaneChangeState.preLaneChange
                self.desireLog = f"ATC turn: {side.name} lane change held ({self.atc_lane_gate[1]})"

              # 실선은 즉시 차단합니다. 실선 이후에는 별도 타이머 없이 우측 점선 연속 확인으로 재개합니다.
              # 갓길이 열리거나 램프가 뒤늦게 켜져도 미확인 선으로 이 검사를 우회할 수 없습니다.
              if (self.lane_change_state == LaneChangeState.laneChangeStarting and atc_lane_change_requested
                  and atc_lamp_gate and not torque_applied
                  and (is_solid(side.lane_line_info_raw) or (after_right_solid and not atc_right_admission_ready))):
                self.lane_change_state = LaneChangeState.preLaneChange
                self.desireLog = f"ATC: {side.name} solid or unconfirmed line"

              # 우측 ATC는 옆 차로 앞차와 0.6초 간격이 없으면(4초 안에 벌어질 차는 제외) 토크 없이 시작하지 않습니다.
              # 점선 연속 확인에 이미 포함되며, 차선 종류를 모르는 시작 경로에도 적용합니다. 요청은 기억해 간격이 생기면 시작합니다.
              if (self.lane_change_state == LaneChangeState.laneChangeStarting and atc_lamp_gate
                  and blinker_state == BLINKER_RIGHT and not torque_applied
                  and not (radar_state_fresh and right_time_gap_clear(radarState, v_ego))):
                self.lane_change_state = LaneChangeState.preLaneChange
                self.atc_lamp_armed = True
                self.desireLog = "ATC right: car ahead in the target lane too close"

              # 운전자가 이미 직접 차선을 넘는 중이면 원터치를 시작하지 않습니다. 이때 시작하면 모델이 새 차로에서
              # 한 차로를 더 변경합니다. 넘은 것이 확인되면 위에서 1회 완료로 끝냅니다(manual_lane_move.py).
              if manual_move_hold:
                if self.lane_change_state == LaneChangeState.laneChangeStarting:
                  self.lane_change_state = LaneChangeState.preLaneChange
                  self.desireLog = "One-touch: the driver is crossing the line"
                self.torque_start_ready = False

        elif self.lane_change_state == LaneChangeState.laneChangeStarting:
          self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)
          direction = "left" if self.lane_change_direction == LaneChangeDirection.left else "right"
          held_same_direction = (self._one_touch_held(carstate)
                                 and self.stalk_direction == (BLINKER_LEFT if direction == "left" else BLINKER_RIGHT))
          self.held_crossed = self.held_crossing.update(modeldata, direction) or self.held_crossed
          self.held_model_seen = self.held_model_seen or lane_change_prob > 0.5
          lane_crossed = self.lane_crossing.update(modeldata, direction) or self.held_crossed
          # 램프가 실제로 켜진(driver_enabled) 뒤에만 넘깁니다. 준비 단계는 램프가 꺼져 있으면 요청을 지웁니다.
          next_one_touch = driver_enabled and self._one_touch_next_lane(carstate)

          # 차선을 넘기 전 BSD 감지 시 차선변경 자동 취소 및 원래 차선 복귀
          # 여기서는 차선변경 요청만 해제하며, 반대 방향의 강제 복귀 조향은 만들지 않습니다.
          before_lane_cross = self._update_bsd_abort_window(modeldata)
          # 자동 추월/복귀는 LaneChangeBsd 설정과 무관하게 BSD를 항상 확인하고 토크로 무시하지 않습니다.
          ovt_change = self.lane_change_overtake_request
          atc_change = self.lane_change_atc_request
          bsd_data_lost = (before_lane_cross and (ovt_change or atc_change)
                           and not side_bsd_data_valid(carstate, direction, car_state_fresh=bsd_car_state_fresh))
          ignore_bsd = (self.laneChangeBsd < 0) and not ovt_change
          bsd_detected = torque_override = False
          if ovt_change:
            if self.lane_change_direction in (LaneChangeDirection.left, LaneChangeDirection.right):
              raw_bsd = carstate.leftBlindspot if self.lane_change_direction == LaneChangeDirection.left else carstate.rightBlindspot
              bsd_detected = bool(raw_bsd or self.auto_overtake.bsd_active(
                BLINKER_LEFT if self.lane_change_direction == LaneChangeDirection.left else BLINKER_RIGHT))
            else:
              before_lane_cross = False
            # 기존 거리 관측이 계속 유효한 초기 구간에서만 자동 요청 중단도 FSM에 반영합니다.
            # 이 창이 닫힌 뒤에는 기존 마무리 경로를 유지하여 갑작스러운 복귀 조향을 만들지 않습니다.
            policy_canceled = not self.auto_overtake.owns_lane_change
            rear_blocked = self.lane_change_direction == LaneChangeDirection.right and not self.auto_overtake.passed
            if before_lane_cross and (bsd_detected or bsd_data_lost or policy_canceled or rear_blocked):
              if bsd_detected:
                reason = "OVT BSD: lane change canceled before crossing"
              elif bsd_data_lost:
                reason = "OVT BSD data lost before crossing"
              elif policy_canceled:
                reason = "OVT canceled before crossing"
              else:
                reason = "OVT rear clearance lost before crossing"
              self._abort_overtake_lane_change(reason)
              overtake_aborted = True
              desire_enabled = False
          elif bsd_data_lost:
            self._consume_lane_change_request(carrotMan, "ATC BSD data lost before crossing",
                                              preserve_new_stalk=True, carstate=carstate)
            desire_enabled = False
          elif not ignore_bsd:
            if self.lane_change_direction == LaneChangeDirection.left:
              bsd_detected = self.left.bsd_hold_counter > 0
              torque_override = carstate.steeringPressed and (carstate.steeringTorque > 0) and (self.laneChangeBsd != 1)
            elif self.lane_change_direction == LaneChangeDirection.right:
              bsd_detected = self.right.bsd_hold_counter > 0
              torque_override = carstate.steeringPressed and (carstate.steeringTorque < 0) and (self.laneChangeBsd != 1)
            else:
              bsd_detected = False
              before_lane_cross = False
              torque_override = False

            if bsd_detected and before_lane_cross and not torque_override:
              self._consume_lane_change_request(carrotMan, "BSD: lane change cancelled before crossing", bsd=True)
              desire_enabled = False

          if self.lane_change_state == LaneChangeState.laneChangeStarting:
            if self.held_repeat_pending:
              if not held_same_direction:
                # None 출력을 낸 뒤 놓았을 때 3/4를 되살리면 새 모델 요청이 되므로 바로 끝냅니다.
                self.one_touch_bsd.end(self.lane_change_stalk_counts)
                self._consume_lane_change_request(carrotMan, "Held lane change completed",
                                                  preserve_new_stalk=True, carstate=carstate)
                desire_enabled = False
              elif bsd_detected and not ignore_bsd and not torque_override:
                self._consume_lane_change_request(carrotMan, "BSD: next lane blocked", bsd=True)
                desire_enabled = False
              elif self._held_next_lane_ready(carstate, modeldata):
                self.held_repeat_pending = False
                # 다음 차로는 새 차선변경이므로 실행 시간 한도를 차로마다 새로 적용합니다.
                self.lane_change_timer = 0.0
                self.lane_change_ll_prob = 1.0
                self.held_crossed = self.held_model_seen = False
                self.held_crossing.begin(modeldata, direction)
                self.lane_crossing.begin(direction)
                self.lane_change_stalk_counts = (self.prev_left_stalk_count, self.prev_right_stalk_count)
            elif next_one_touch and lane_crossed:
              # 차선을 넘은 뒤의 같은 방향 원터치: 모델의 완료(확률 < 0.02)와 Finishing을 기다리지 않고 다음 차로로 갑니다.
              # 넘기 전에 누른 원터치는 램프가 유지되는 동안 기다렸다가 넘은 프레임에 같은 방식으로 처리합니다.
              self._begin_next_one_touch_lane(side)
            elif lane_change_prob < 0.02 and self.lane_change_ll_prob < 0.01:
              if held_same_direction:
                # 모델은 rising edge만 받으므로 실제 1회 완료 후 None 한 프레임으로 다음 요청을 준비합니다.
                if self.held_crossed and self.held_model_seen:
                  self.held_repeat_pending = True
                  # 1회 실행은 끝났습니다. 다음 차로를 기다리는 시간은 실행 시간에 더하지 않고 따로 셉니다.
                  self.lane_change_timer = 0.0
              else:
                self.lane_change_state = LaneChangeState.laneChangeFinishing

        elif (self.lane_change_state == LaneChangeState.laneChangeFinishing and driver_enabled
              and self._one_touch_next_lane(carstate)):
          # 모델이 이미 완료를 알린 뒤이므로 차선 재인식(약 1초)을 기다리지 않습니다.
          self._begin_next_one_touch_lane(side)

        elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
          self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)
          if self.lane_change_ll_prob > 0.99:
            self.lane_change_direction = LaneChangeDirection.none
            if self.lane_change_driver_request:
              self._consume_lane_change_request(carrotMan, "Lane change completed",
                                                preserve_new_stalk=True, carstate=carstate)
              desire_enabled = False
            elif desire_enabled:
              self.lane_change_state = LaneChangeState.preLaneChange
              self.next_lane_change = False
            else:
              self.lane_change_state = LaneChangeState.off

    if self.lane_change_state != LaneChangeState.preLaneChange:
      self.atc_bsd_wait_direction = BLINKER_NONE
      self.atc_right_admission.armed = False
      self.atc_lamp_armed = False

    # timer
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.lane_change_timer = 0.0
    else:
      self.lane_change_timer += DT_MDL

    # commit last per-side
    self.left.commit_last()
    self.right.commit_last()

    self.prev_desire_enabled = desire_enabled

    # 반대 방향 토크로 cancel (기존 유지)
    # 실행 중(Starting/Finishing)에는 깜빡이 입력이 먼저 끝나도(ATC 명령 0.2초 펄스 종료, 원터치 램프 소등)
    # 진행 중인 차선변경 방향을 기준으로 반대 토크 취소를 계속 받습니다.
    executing_direction = self.lane_change_direction if self.lane_change_state in (
      LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing) else LaneChangeDirection.none
    steering_pressed_cancel = carstate.steeringPressed and (
      (carstate.steeringTorque < 0 and (blinker_state == BLINKER_LEFT or executing_direction == LaneChangeDirection.left)) or
      (carstate.steeringTorque > 0 and (blinker_state == BLINKER_RIGHT or executing_direction == LaneChangeDirection.right))
    )
    # ms-xy1.0: carrot-wip fc3d9d146. carrot_serv may already report the fork as canceled from the driver's
    # countersteer when this frame no longer sees the torque. Only an ATC change in progress, in its own direction,
    # follows that cue; the guidance frozen for the maneuver above is not used here.
    live_atc_type = str(carrotMan.atcType) if carrot_man_fresh else ""
    fork_cue_cancel = self.lane_change_atc_request and (
      (executing_direction == LaneChangeDirection.left and live_atc_type == "fork left canceled") or
      (executing_direction == LaneChangeDirection.right and live_atc_type == "fork right canceled")
    )
    if fork_cue_cancel and not steering_pressed_cancel:
      self._record_canceled_atc("Driver steering canceled the ATC fork")
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_state = LaneChangeState.off
      self.blinker_ignore = True
    if steering_pressed_cancel and self.lane_change_state != LaneChangeState.off:
      self._record_canceled_atc("Driver steering canceled the ATC lane change")
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_state = LaneChangeState.off
      self.blinker_ignore = True

    # 대기 입력이 끝난 뒤 남은 램프만으로 같은 원터치를 다시 시작하지 않습니다.
    if (previous_lane_change_state == LaneChangeState.preLaneChange
        and self.lane_change_state == LaneChangeState.off and self.one_touch_triggered
        and not driver_enabled and not atc_enabled):
      self._consume_lane_change_request(carrotMan, "Lane change request ended")
      self.prev_desire_enabled = False

    # 리모컨 차선변경 버튼의 요청이 끝나면(완료, BSD·반대 토크 취소, 시작하지 못함, 시작 전 크루즈 해제) 램프도 놓습니다. 남은 램프나
    # 이후의 ATC 램프가 같은 원터치로 다시 쓰이지 않도록 요청을 소비한 것으로 둡니다.
    remote_requested = (self.lane_change_state != LaneChangeState.off or
                        (self.one_touch_triggered and driver_enabled and self.turn_direction != TurnDirection.none))
    if self.remote_signal.finish(requested=remote_requested and not self.one_touch_completed,
                                 canceled=(self.one_touch_completed or steering_pressed_cancel or
                                           (not engaged and self.lane_change_state in (LaneChangeState.off,
                                                                                       LaneChangeState.preLaneChange)))):
      self.one_touch_triggered = False
      self.one_touch_completed = True
      self.stalk_max_level = 0

    # 시작으로 전환된 그 프레임부터 관측합니다. 뒤늦게 정상 차선이 보여도 재무장하지 않습니다.
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      if previous_lane_change_state != LaneChangeState.laneChangeStarting:
        self._update_bsd_abort_window(modeldata, new_start=True)
        direction = "left" if self.lane_change_direction == LaneChangeDirection.left else "right"
        self.held_crossing.begin(modeldata, direction)
        self.lane_crossing.begin(direction)
        self.held_crossed = self.held_model_seen = self.held_repeat_pending = False
        self.lane_change_driver_request = driver_enabled and self.one_touch_triggered
        self.lane_change_overtake_request = ovt_enabled
        self.lane_change_atc_request = atc_owns_request
        self.lane_change_pre_lane = self.atc_pre_lane_move
        self.lane_change_stalk_counts = (self.prev_left_stalk_count, self.prev_right_stalk_count)
    else:
      self.bsd_abort_allowed = False
      self.bsd_abort_direction = LaneChangeDirection.none
      self.bsd_abort_distance = None
      self.bsd_abort_timestamp = 0
      self.held_crossing.reset()
      self.lane_crossing.reset()
      self.held_crossed = self.held_model_seen = self.held_repeat_pending = False
      if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
        self.lane_change_driver_request = False
        self.lane_change_overtake_request = False
        self.lane_change_atc_request = False
        self.lane_change_pre_lane = False
        self.lane_change_stalk_counts = None

    # final desire
    if self.turn_direction != TurnDirection.none:
      self.desire = TURN_DESIRES[self.turn_direction]
      self.lane_change_direction = self.turn_direction
    else:
      self.desire = DESIRES[self.lane_change_direction][self.lane_change_state]

    if self.lane_change_state == LaneChangeState.laneChangeStarting and self.held_repeat_pending:
      self.desire = log.Desire.none

    # keep pulse
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.laneChangeStarting):
      self.keep_pulse_timer = 0.0
    elif self.lane_change_state == LaneChangeState.preLaneChange:
      self.keep_pulse_timer += DT_MDL
      if self.keep_pulse_timer > 1.0:
        self.keep_pulse_timer = 0.0
      elif self.desire in (log.Desire.keepLeft, log.Desire.keepRight):
        self.desire = log.Desire.none

    self._update_lane_change_blocked(carstate, side, driver_enabled, blinker_state)
    self._update_one_touch_bsd(carstate, lateral_active=lateral_active, bsd_car_state_fresh=bsd_car_state_fresh)
    self._update_lane_change_wait_reason(carstate, ovt_enabled, bsd_car_state_fresh)
    torque_would_start = bool(lateral_active and not steering_pressed_cancel
                              and self.lane_change_state == LaneChangeState.preLaneChange
                              and self.lane_change_wait_reason == LANE_CHANGE_WAIT_NONE)
    self.torque_only_frames = self.torque_only_frames + 1 if torque_only and torque_would_start else 0
    self.lane_change_torque_required = torque_would_start and (needs_input or self.torque_only_frames >= TORQUE_ONLY_CUE_FRAMES)

    # Display only. Observe the final FSM/request; never influence its gates.
    self.cluster_lane_intent_direction = BLINKER_NONE
    if lateral_active and not steering_pressed_cancel:
      if self.lane_change_state != LaneChangeState.off:
        direction = self.lane_change_direction
        if direction in (LaneChangeDirection.left, LaneChangeDirection.right):
          self.cluster_lane_intent_direction = BLINKER_LEFT if direction == LaneChangeDirection.left else BLINKER_RIGHT
        elif desire_enabled and blinker_state in (BLINKER_LEFT, BLINKER_RIGHT):
          self.cluster_lane_intent_direction = blinker_state
      elif (driver_enabled and desire_enabled and self.one_touch_triggered
            and not self.one_touch_completed and not self.bsd_stalk_cancelled
            and self.maneuver_type == "lane_change"):
        self.cluster_lane_intent_direction = driver_st
      elif (atc_enabled and desire_enabled and not driver_enabled and not self.bsd_cancelled
            and not atc_turn_done and (atc_lane_change_requested or self.atc_pre_lane_move
                                      or self.carrot_lane_change_count > 0)):
        self.cluster_lane_intent_direction = atc_st
      elif not driver_enabled and (not atc_enabled or ovt_enabled) and not overtake_aborted:
        self.cluster_lane_intent_direction = self.auto_overtake.cluster_intent_direction

    # CanfdBlinkerKick: the turn signal ATC wants lit (modelV2.meta.atcBlinker). Only ATC's own request: never while
    # the driver's lever request leads, after a BSD/stalk cancel, or once a manual crossing consumed it. The car side
    # also yields to any lever input, hazard or opposite lamp. A lamp lit this way does not start a lane change:
    # driver_enabled needs a stalk input (one_touch_triggered / blinkerLever), not just the lamp.
    atc_lamp = (atc_st in (BLINKER_LEFT, BLINKER_RIGHT) and not driver_enabled and not self.bsd_cancelled
                and blinker_state == atc_st and not (ovt_enabled and overtake_aborted))
    self.atc_blinker = int(atc_st) if atc_lamp else 0
    atc_turn_request = self.atc_blinker if (atc_lamp and self.atc_type in TURN_TYPES and not ovt_enabled) else 0

    # 자동 추월/복귀 깜빡이도 같은 CanfdBlinkerKick 경로로 켭니다. 운전자 입력이나 실제 ATC 요청이 있으면 양보합니다.
    # 모드 2 승인 대기 중에는 추월 깜빡이를 요청하지 않습니다(승인 후에만 점등).
    ovt_lamp = BLINKER_NONE if self.auto_overtake.approval_pending else self.auto_overtake.lamp
    if (not overtake_aborted and ovt_lamp in (BLINKER_LEFT, BLINKER_RIGHT)
        and not driver_enabled and (ovt_enabled or not atc_lamp)):
      self.atc_blinker = int(ovt_lamp)
    self.auto_overtake_state = self.auto_overtake.display_state
    self.auto_overtake_accel_state = self.auto_overtake.accel_state
    if overtake_mode(self.autoOvertake) == MODE_APPROVAL:
      # The final FSM/lamp arbitration can refuse a request after AutoOvertake.update ran.
      # Never grant mode-2 acceleration on that frame, or on a reset of the policy.
      if (self.auto_overtake.mode != MODE_APPROVAL or not lateral_active or driver_enabled
          or overtake_aborted or steering_pressed_cancel
          or (self.auto_overtake.state == OvertakeState.CHANGING_LEFT
              and self.lane_change_state == LaneChangeState.off)
          or (self.auto_overtake.state == OvertakeState.SIGNAL_LEFT
              and (not ovt_enabled or self.atc_blinker != BLINKER_LEFT or not getattr(carstate, "blinkerLampFeedbackValid", False)))):
        self.auto_overtake_accel_state = OVERTAKE_ACCEL_INHIBIT
    # 리모컨이 켜는 램프는 ATC·추월과 따로 보내고(modelV2.meta.remoteBlinker) 차량 측에서 먼저 적용합니다.
    self.remote_blinker = int(self.remote_signal.side)
    if self.remote_blinker and self.atc_blinker != self.remote_blinker:
      self.atc_blinker = 0
    # 순정내비 경로의 회전교차로 출구: 우측 방향지시등만 켭니다. 차선변경·회전 요청(desire)은 만들지 않으며, 레버, 리모컨,
    # 추월, 진행 중인 차선변경, 왼쪽 ATC 요청이 먼저입니다. 켜진 동안 운전자가 왼쪽이나 비상등을 켜면 그 출구에서는 다시 켜지 않습니다.
    ring_exit = bool(carrot_man_fresh and getattr(carrotMan, "atcRoundaboutExit", False))
    self.roundabout_exit_declined = ring_exit and (self.roundabout_exit_declined
                                                   or (self.roundabout_exit_lamp and bool(carstate.leftBlinker)))
    exit_lamp = (ring_exit and not self.roundabout_exit_declined and self.atc_blinker == 0
                 and self.remote_blinker == 0 and atc_st in (BLINKER_NONE, BLINKER_RIGHT) and not ovt_enabled
                 and not driver_enabled and carstate.blinkerLever == 0 and not carstate.leftBlinker
                 and self.lane_change_state == LaneChangeState.off)
    if exit_lamp:
      self.atc_blinker = BLINKER_RIGHT
      if not self.roundabout_exit_lamp and not self.atc_owner_event:
        self.atc_owner_event = "ATC: roundabout exit, right signal only"
    self.roundabout_exit_lamp = ring_exit and self.atc_blinker == BLINKER_RIGHT
    if atc_turn_request != self.atc_blinker:
      atc_turn_request = 0  # the overtake or remote lamp took the output
    # 이번 프레임에 차량에 요청한 램프와 그 주체(다음 점등의 주체 판정용).
    if self.atc_blinker in (BLINKER_LEFT, BLINKER_RIGHT):
      overtake_owned = not exit_lamp and (ovt_enabled or self.atc_blinker != (int(atc_st) if atc_lamp else 0))
      self.blinker_owner.note_request(self.atc_blinker, SOURCE_OVERTAKE if overtake_owned else SOURCE_ATC)
    self.atc_turn_tracker.observe_output(
      request=atc_turn_request, lamp_left=bool(getattr(carstate, 'leftBlinkerLampRaw', False)),
      lamp_right=bool(getattr(carstate, 'rightBlinkerLampRaw', False)),
      feedback_valid=bool(getattr(carstate, 'blinkerLampFeedbackValid', False)), lever=carstate.blinkerLever,
      v_ego=carstate.vEgo, steering_deg=carstate.steeringAngleDeg,
      reason=("turn completed" if atc_turn_done else "guidance end" if atc_type_now not in TURN_TYPES
              else "driver/BSD/conflict"), dt=DT_MDL)
    if self.auto_overtake.log_event:
      self.desireLog = self.auto_overtake.log_event
    elif self.auto_overtake.show_debug and not overtake_aborted:
      self.desireLog = self.auto_overtake.debug
    elif (self.lane_change_state == LaneChangeState.laneChangeStarting
          and previous_lane_change_state != LaneChangeState.laneChangeStarting
          and self.lane_change_atc_request and not ovt_enabled):
      # ATC는 일반 2차로 제한 없이 기존대로 동작합니다. 시작 시점의 물리 차로·버스전용차로 운영 상태만 기록합니다.
      direction = "left" if self.lane_change_direction == LaneChangeDirection.left else "right"
      judgment = self.atc_lane_gate if self.atc_fork_record.gate is None else self.atc_fork_record.gate
      gate = gate_text(judgment) if judgment[0] else "ok"
      self.desireLog = (f"ATC lane change {direction} | {self.lane_context.summary} | gate {gate} | " +
                        self.bus_lane_schedule.summary)
    elif self.remote_signal.log_event:
      self.desireLog = self.remote_signal.log_event
    elif self.atc_owner_event:
      self.desireLog = self.atc_owner_event
    elif self.atc_turn_tracker.log_event:
      mode = "apply" if self.atcTurnBlinkerOff == 1 else "shadow"
      self.desireLog = f"{self.atc_turn_tracker.log_event} [{mode}]"
    elif self.atc_lane_gate_event:
      self.desireLog = self.atc_lane_gate_event
    elif self.auto_overtake.cancel_event and self.desireLog == desire_log_at_start:
      # 추월 취소 사유(IDLE에는 디버그 줄이 없음). 이번 프레임에 다른 기록(BSD 중단 등)이 있으면 그것을 남깁니다.
      self.desireLog = self.auto_overtake.cancel_event
    elif self.atc_fork_record.event:
      # 위의 기록과 겹치면 다음 프레임에 남깁니다.
      self.desireLog = self.atc_fork_record.take()
    return self.desire
