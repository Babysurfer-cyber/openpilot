"""ModelDecelSpeed: the model's final target speed as a decel-only carrot speed source (model_decel.py)."""
import math
from types import SimpleNamespace

import pytest

from cereal import car, log
from openpilot.selfdrive.carrot import carrot_serv
from openpilot.selfdrive.carrot.model_decel import (FLOOR_KPH, MODEL_DECEL_ACTIVE, MODEL_DECEL_NO_FLOOR, MODEL_DECEL_OFF,
                                                    MODEL_DECEL_SHADOW, PLAN_HORIZON_S, STOP_PLAN_KPH, ModelDecel,
                                                    factor_ratio, lead_range_m, plan_final_speed, plan_stops)
from openpilot.selfdrive.carrot.tests.test_carrot_navi_atc import MemoryParams, NavigationSubMaster, native_message
from openpilot.selfdrive.modeld.constants import ModelConstants

DT = 0.05
V = 20.0  # m/s, 72 km/h
T = ModelConstants.T_IDXS


def plan(v0=V, decel=1.0):
  """A plan slowing down at decel (m/s^2) from v0, never below 0."""
  return [max(0.0, v0 - decel * t) for t in T]


def final_kph(v0=V, decel=1.0, factor_pct=100, ratio=1.0):
  return max(0.0, v0 - decel * PLAN_HORIZON_S) * 3.6 / ratio * factor_pct / 100


class Run:
  def __init__(self, mode=MODEL_DECEL_ACTIVE, factor=100, **kwargs):
    self.events = []
    self.md = ModelDecel(log=self.events.append, **kwargs)
    self.mode, self.factor, self.now = mode, factor, 0.0

  def step(self, a=-1.0, *, n=1, **kwargs):
    args = dict(long_active=True, model_ok=True, radar_ok=True, a_model=a, plan_t=T, plan_v=plan(), v_ego=V,
                v_clu_ratio=1.0)
    args.update(kwargs)
    out = None
    for _ in range(n):
      self.now += DT
      out = self.md.update(self.now, self.mode, self.factor, **args)
    return out


def test_off_never_sets_a_target_or_logs():
  run = Run(MODEL_DECEL_OFF)
  assert run.step(-3.0, n=40) is None
  assert run.md.gate == "off"
  assert run.events == []


def test_starts_after_the_model_asks_for_decel_for_0_3_s():
  run = Run()
  assert run.step(-1.0, n=5) is None  # 0.25 s
  assert run.step(-1.0) == pytest.approx(final_kph())  # 0.30 s: 17 m/s at 3 s = 61.2 km/h
  assert run.events[0] == {**run.events[0], "phase": "start", "final_kph": 61.2, "target_kph": 61.2}


def test_a_mild_or_interrupted_request_does_not_start():
  run = Run()
  assert run.step(-0.4, n=40) is None
  for _ in range(10):
    assert run.step(-1.0, n=5) is None
    assert run.step(-0.3) is None  # above ON_ACCEL: the 0.3 s restarts
  assert run.events == []


def test_final_target_is_the_plans_lowest_speed_within_the_horizon():
  assert plan_final_speed(T, plan()) == pytest.approx(V - PLAN_HORIZON_S)
  later_dip = [V if t <= PLAN_HORIZON_S + 1.0 else 5.0 for t in T]
  assert plan_final_speed(T, later_dip) == pytest.approx(V)  # beyond 3 s is not looked at
  rebound = [V - 2.0 if 1.0 <= t <= 2.0 else V for t in T]
  assert plan_final_speed(T, rebound) == pytest.approx(V - 2.0)  # lowest, not last
  assert plan_final_speed(T, plan(v0=2.0)) == 0.0
  assert plan_final_speed(T, [math.nan] * len(T)) is None
  assert plan_final_speed(T, plan()[:-1]) is None  # a plan that does not match its times
  assert plan_final_speed(T, ()) is None


@pytest.mark.parametrize(("factor", "expected_factor"), ((100, 100), (90, 90), (120, 120), (300, 200), (0, 50)))
def test_ratio_scales_the_final_target_speed(factor, expected_factor):
  run = Run(factor=factor)
  assert run.step(-1.0, n=6) == pytest.approx(final_kph(factor_pct=expected_factor))
  assert factor_ratio(factor) == expected_factor / 100


def test_target_is_in_cluster_units_and_never_below_the_floor():
  run = Run()
  ratio = 0.97  # true speed / cluster speed
  assert run.step(-1.0, n=6, v_clu_ratio=ratio) == pytest.approx(final_kph(ratio=ratio))
  assert run.step(-3.0, plan_v=plan(decel=4.0)) == FLOOR_KPH  # 8 m/s at 3 s -> floor
  assert Run(factor=50).step(-1.0, n=6, plan_v=plan(decel=2.0)) == FLOOR_KPH  # 50.4 * 0.5 -> floor


def test_target_follows_the_plan_and_a_plan_above_the_speed_only_caps():
  run = Run()
  targets = [run.step(-1.0, n=6, plan_v=plan(v0=v), v_ego=v) for v in (20.0, 18.0, 16.0, 14.0)]
  assert targets == sorted(targets, reverse=True)
  assert targets[-1] == pytest.approx(final_kph(v0=14.0))
  assert len([e for e in run.events if e["phase"] == "start"]) == 1
  # The action asks to slow down but the plan does not: the target holds the plan's speed.
  assert run.step(-1.0, plan_v=plan(v0=15.0, decel=0.0), v_ego=14.0) == pytest.approx(54.0)


def test_hysteresis_keeps_it_on_until_the_request_recovers_for_0_5_s():
  run = Run()
  run.step(-1.0, n=6)
  assert run.step(-0.3, n=40) == pytest.approx(final_kph())  # between OFF and ON
  assert run.step(0.2, n=9) is not None  # recovering for 0.45 s
  assert run.step(-0.3) is not None  # a dip below OFF_ACCEL restarts the 0.5 s
  assert run.step(0.0, n=9) is not None
  assert run.step(0.0) is None  # 0.5 s above OFF_ACCEL
  end = run.events[-1]
  assert end["phase"] == "end" and end["reason"] == "recovered"
  assert end["a_min"] == -1.0 and end["final_min_kph"] == pytest.approx(61.2)
  assert end["drop_max_kph"] == pytest.approx(V * 3.6 - 61.2)
  assert end["duration_s"] == pytest.approx(DT * (40 + 9 + 1 + 9 + 1), abs=1e-6)  # from the start frame


@pytest.mark.parametrize(("kwargs", "gate"), (
  ({"long_active": False}, "disengaged"),
  ({"model_ok": False}, "model"),
  ({"a_model": math.nan}, "model"),
  ({"plan_v": [math.nan] * len(T)}, "model"),
  ({"radar_ok": False}, "radar"),
  ({"gas": True}, "gas"),
  ({"brake": True}, "brake"),
  ({"standstill": True}, "low_speed"),
  ({"v_ego": (FLOOR_KPH - 0.5) / 3.6}, "low_speed"),
  ({"lead_dist": lead_range_m(V) - 1.0}, "lead"),
))
def test_gates_end_an_episode_and_block_a_new_one(kwargs, gate):
  run = Run()
  assert run.step(-1.0, n=6) is not None
  args = {"a_model": -1.0, **kwargs}
  assert run.step(n=20, **args) is None
  assert run.md.gate == gate
  assert run.events[-1] == {**run.events[-1], "phase": "end", "reason": gate}
  assert len(run.events) == 2


def test_a_lead_beyond_the_following_range_does_not_block():
  run = Run()
  assert lead_range_m(V) == pytest.approx(60.0)
  assert lead_range_m(5.0) == pytest.approx(30.0)
  assert run.step(-1.0, n=6, lead_dist=lead_range_m(V) + 1.0) is not None


def test_limit_time_counts_only_frames_below_every_other_limit():
  run = Run()
  run.step(-1.0, n=6, other_limit_kph=100.0)  # start frame is not counted
  run.step(-1.0, n=10, other_limit_kph=100.0)  # 61.2 < 100
  run.step(-1.0, n=10, other_limit_kph=50.0)  # another source is lower
  run.step(-1.0, n=1, long_active=False)
  assert run.events[-1]["limit_s"] == pytest.approx(10 * DT)


def test_shadow_computes_and_logs_the_same_target():
  shadow, active = Run(MODEL_DECEL_SHADOW), Run(MODEL_DECEL_ACTIVE)
  assert shadow.step(-1.0, n=6) == active.step(-1.0, n=6)
  assert shadow.events[0]["mode"] == MODEL_DECEL_SHADOW


# Mode 3: no fixed floor, stops held until the gas pedal.

LOW = 15.0 / 3.6  # m/s
STOPPED = [0.0] * len(T)


def going(v0=0.0):
  return [min(15.0, v0 + 1.0 * t) for t in T]


def stop_run(**kwargs):
  """A mode 3 episode below the floor that brings the car to a standstill (the request fades, the plan still stops)."""
  run = Run(MODEL_DECEL_NO_FLOOR, **kwargs)
  assert run.step(-1.0, n=6, plan_v=plan(v0=LOW, decel=2.0), v_ego=LOW) == 0.0  # the plan stops within 3 s
  assert run.step(-0.05, n=30, plan_v=plan(v0=0.5, decel=1.0), v_ego=0.5) == 0.0  # faded for 1.5 s: still on
  assert run.step(-0.03, plan_v=STOPPED, v_ego=0.0, standstill=True) == 0.0
  assert run.md.holding and run.events[-1]["phase"] == "hold"
  return run


def test_plan_stops_looks_at_the_lowest_speed_of_the_whole_plan():
  edge = STOP_PLAN_KPH / 3.6
  assert plan_stops([5.0] * (len(T) - 1) + [edge])  # at 10 s
  assert not plan_stops([5.0] * (len(T) - 1) + [edge + 0.05])
  assert plan_stops([edge * 0.95] * len(T)) and not plan_stops([edge * 0.95] * len(T), ratio=0.9)  # cluster km/h
  assert not plan_stops([math.nan] * len(T)) and not plan_stops([]) and not plan_stops(None)


def test_mode3_acts_below_the_floor_where_mode2_is_idle():
  two, three = Run(MODEL_DECEL_ACTIVE), Run(MODEL_DECEL_NO_FLOOR)
  args = dict(plan_v=plan(v0=LOW), v_ego=LOW)
  assert two.step(-1.0, n=6, **args) is None and two.md.gate == "low_speed"
  assert three.step(-1.0, n=6, **args) == pytest.approx((LOW - PLAN_HORIZON_S) * 3.6)
  assert three.events[0]["mode"] == MODEL_DECEL_NO_FLOOR


def test_mode3_target_goes_down_to_0_and_the_ratio_has_no_floor():
  assert Run(MODEL_DECEL_NO_FLOOR).step(-1.0, n=6, plan_v=plan(v0=LOW, decel=2.0), v_ego=LOW) == 0.0
  # 50 % of 50.4 km/h: mode 2 stops at its floor
  assert Run(MODEL_DECEL_NO_FLOOR, factor=50).step(-1.0, n=6, plan_v=plan(decel=2.0)) == pytest.approx(25.2)
  assert Run(MODEL_DECEL_ACTIVE, factor=50).step(-1.0, n=6, plan_v=plan(decel=2.0)) == FLOOR_KPH


def test_mode3_never_starts_at_a_standstill():
  run = Run(MODEL_DECEL_NO_FLOOR)
  assert run.step(-1.0, n=40, plan_v=STOPPED, v_ego=0.0, standstill=True) is None
  assert run.md.gate == "low_speed" and run.events == []


def test_mode3_a_stop_plan_keeps_the_episode_through_a_faded_request():
  run = Run(MODEL_DECEL_NO_FLOOR)
  run.step(-1.0, n=6, plan_v=plan(v0=LOW, decel=2.0), v_ego=LOW)
  assert run.step(-0.05, n=100, plan_v=plan(v0=1.0, decel=1.0), v_ego=1.0) == 0.0  # 5 s faded, plan stops
  assert plan_stops(plan(v0=1.0, decel=1.0)) and not plan_stops(going(1.0))
  # once the plan no longer stops, the request has long been back above OFF_ACCEL: it ends at once
  assert run.step(0.3, plan_v=going(1.0), v_ego=1.0) is None
  assert run.events[-1] == {**run.events[-1], "phase": "end", "reason": "recovered"}


def test_mode3_a_slowdown_that_does_not_stop_ends_as_in_mode2():
  run = Run(MODEL_DECEL_NO_FLOOR)
  slow = [max(10.0 / 3.6, LOW - 1.0 * t) for t in T]  # slows to 10 km/h, no stop
  assert run.step(-1.0, n=6, plan_v=slow, v_ego=LOW) == pytest.approx(10.0)
  assert run.step(-0.05, n=9, plan_v=slow, v_ego=3.0) is not None
  assert run.step(-0.05, plan_v=slow, v_ego=3.0) is None  # 0.5 s above OFF_ACCEL
  assert run.events[-1]["reason"] == "recovered"


def test_mode3_above_the_floor_a_recovered_request_ends_even_with_a_stop_plan():
  run = Run(MODEL_DECEL_NO_FLOOR)
  v = 40.0 / 3.6
  run.step(-2.0, n=6, plan_v=plan(v0=v, decel=4.0), v_ego=v)
  assert run.step(-0.05, n=10, plan_v=plan(v0=v, decel=4.0), v_ego=v) is None
  assert run.events[-1]["reason"] == "recovered"


@pytest.mark.parametrize("kwargs", (
  {"a_model": 0.8, "plan_v": going()},  # the model wants to go
  {"model_ok": False},
  {"a_model": math.nan},
  {"radar_ok": False},
  {"brake": True},
  {"lead_dist": 3.0},
  {"v_ego": 0.3, "standstill": False},  # creeping: still held at 0
))
def test_mode3_stop_hold_is_not_released_by_the_model_radar_brake_or_a_lead(kwargs):
  run = stop_run()
  args = {"a_model": -0.03, "plan_v": STOPPED, "v_ego": 0.0, "standstill": True, **kwargs}
  assert run.step(n=200, **args) == 0.0  # 10 s
  assert run.md.holding and run.md.gate == "hold"
  assert run.events[-1]["phase"] == "hold"


@pytest.mark.parametrize(("kwargs", "mode", "reason"), (
  ({"gas": True}, MODEL_DECEL_NO_FLOOR, "gas"),
  ({"long_active": False}, MODEL_DECEL_NO_FLOOR, "disengaged"),
  ({"signal_stop": True}, MODEL_DECEL_NO_FLOOR, "signal"),
  ({}, MODEL_DECEL_ACTIVE, "off"),
  ({}, MODEL_DECEL_OFF, "off"),
))
def test_mode3_stop_hold_ends_on_gas_disengage_signal_logic_or_a_mode_change(kwargs, mode, reason):
  run = stop_run()
  run.step(n=40, a_model=0.8, plan_v=going(), v_ego=0.0, standstill=True)
  run.mode = mode
  assert run.step(a_model=0.8, plan_v=going(), v_ego=0.0, standstill=True, **kwargs) is None
  end = run.events[-1]
  assert end["phase"] == "end" and end["reason"] == reason
  assert end["hold_s"] == pytest.approx(41 * DT) and end["target_min_kph"] == 0.0
  assert not run.md.holding


def test_mode3_a_stop_the_signal_logic_holds_is_left_to_it():
  run = Run(MODEL_DECEL_NO_FLOOR)
  run.step(-1.0, n=6, plan_v=plan(v0=LOW, decel=2.0), v_ego=LOW)
  assert run.step(-0.03, plan_v=STOPPED, v_ego=0.0, standstill=True, signal_stop=True) is None
  assert run.events[-1]["reason"] == "signal" and not run.md.holding
  assert run.step(-1.0, n=40, plan_v=STOPPED, v_ego=0.0, standstill=True) is None  # no new episode while stopped


def test_mode3_shadow_hold_ends_once_the_real_car_moves_off():
  run = stop_run(shadow=True, fields={"shadow_no_floor": True})
  assert run.step(-0.03, n=20, plan_v=STOPPED, v_ego=0.0, standstill=True) == 0.0
  assert run.step(0.5, plan_v=going(1.0), v_ego=1.0, standstill=False) is None
  assert run.events[-1]["reason"] == "moved"
  assert all(e["shadow_no_floor"] for e in run.events)


def test_mode3_closed_loop_stops_and_never_drives_off_by_itself():
  """Kinematic car following min(cruise, target) with the request fading near the stop like the recorded stops."""
  run = Run(MODEL_DECEL_NO_FLOOR)
  cruise, x, v, stop_x = 50.0 / 3.6, 0.0, 30.0 / 3.6, 40.0
  speeds = []
  for k in range(1200):  # 60 s
    t = k * DT
    go = t >= 25.0
    gas = 45.0 <= t < 45.5
    dist = max(stop_x - x, 0.0)
    if go:
      a_model, plan_v = 0.8, going(v)
    elif dist < 0.5 or v < 0.05:
      a_model, plan_v = -0.03, STOPPED
    else:
      b = min(3.0, v * v / (2 * dist))
      a_model, plan_v = (-b if v > 1.5 else -0.05), plan(v0=v, decel=b)
    target = run.step(a_model, plan_v=plan_v, v_ego=v, standstill=v < 0.05, gas=gas)
    v_set = cruise if target is None else min(cruise, int(target) / 3.6)
    a = 1.5 if gas else min(1.5, max(-2.0, (v_set - v) / 2.0))
    v = max(0.0, v + a * DT)
    x += v * DT
    speeds.append((t, v))
    if t < 25.0:
      x_stop = x
  stopped = [t for t, sp in speeds if sp < 0.05]
  assert stopped and stopped[0] < 25.0
  assert stop_x - 1.5 < x_stop <= stop_x  # stops short of the point, not past it
  assert all(sp < 0.05 for t, sp in speeds if stopped[0] <= t < 45.0)  # the model asks to go from 25 s: held
  assert any(sp > 1.0 for t, sp in speeds if t > 45.0)  # the gas pedal drives off
  assert [e["phase"] for e in run.events] == ["start", "hold", "end"] and run.events[-1]["reason"] == "gas"


# carrot_serv: the "MDECEL" source is added only in apply modes (2, 3).

class DecelParams(MemoryParams):
  mode = 0
  factor = 100

  def get_int(self, key):
    if key == 'ModelDecelSpeed':
      return self.mode
    if key == 'ModelDecelSpeedFactor':
      return self.factor
    return super().get_int(key)


@pytest.fixture
def serv_drive(monkeypatch):
  monkeypatch.setattr(carrot_serv, 'Params', DecelParams)
  monkeypatch.setattr(carrot_serv.messaging, 'new_message', native_message, raising=False)
  clock = SimpleNamespace(now=100.)
  monkeypatch.setattr(carrot_serv.time, 'monotonic', lambda: clock.now)
  serv = carrot_serv.CarrotServ()
  events = []
  serv.model_decel.log = events.append
  sm = NavigationSubMaster()
  sm.data['carrotNavi'].navigationStatus.guidanceActive = False
  sm.data['carrotNavi'].guidanceCurrent.turnType = 0
  sm.data['carState'] = car.CarState.new_message(vEgo=V, vEgoCluster=V, vCruiseCluster=100.)
  sm.data['carControl'] = car.CarControl.new_message(enabled=True, latActive=True, longActive=True)
  sm.data['modelV2'] = log.ModelDataV2.new_message(meta={'modelTurnSpeed': 250.}, action={'desiredAcceleration': -1.0},
                                                   velocity={'x': plan(), 't': T})
  sm.data['radarState'] = log.RadarState.new_message()
  for table in (sm.seen, sm.alive, sm.valid, sm.updated):
    table['radarState'] = True
  sm.recv_time['radarState'] = 100.
  publications = {}
  publisher = SimpleNamespace(send=lambda name, message: publications.__setitem__(name, message))

  def drive(mode, n=10, factor=100):
    DecelParams.mode, DecelParams.factor = mode, factor
    result = None
    for _ in range(n):
      clock.now += DT
      sm.data['selfdriveState'].distanceTraveled += V * DT
      serv.update_navi('127.0.0.1', sm, publisher, 250., (), (), 300., 'gpsLocationExternal')
      result = publications['carrotMan'].carrotMan
    return result

  yield SimpleNamespace(drive=drive, sm=sm, serv=serv, events=events)
  DecelParams.mode, DecelParams.factor = 0, 100


def test_carrot_serv_off_by_default(serv_drive):
  result = serv_drive.drive(MODEL_DECEL_OFF)
  assert result.desiredSource != "MDECEL"
  assert result.desiredSpeed > 70
  assert serv_drive.events == []


def test_carrot_serv_apply_adds_the_mdecel_source(serv_drive):
  result = serv_drive.drive(MODEL_DECEL_ACTIVE)
  assert result.desiredSource == "MDECEL"
  assert result.desiredSpeed == int(final_kph())
  result = serv_drive.drive(MODEL_DECEL_ACTIVE, n=1, factor=90)
  assert result.desiredSpeed == int(final_kph(factor_pct=90))


def test_carrot_serv_shadow_only_logs(serv_drive):
  result = serv_drive.drive(MODEL_DECEL_SHADOW)
  assert result.desiredSource != "MDECEL"
  assert result.desiredSpeed > 70
  assert [e["phase"] for e in serv_drive.events] == ["start"]
  serv_drive.sm.data['modelV2'].action.desiredAcceleration = 0.0
  serv_drive.drive(MODEL_DECEL_SHADOW, n=12)
  assert serv_drive.events[-1]["phase"] == "end" and serv_drive.events[-1]["limit_s"] > 0


def test_carrot_serv_close_lead_missing_radar_or_plan_keeps_it_idle(serv_drive):
  serv_drive.sm.data['radarState'] = log.RadarState.new_message(leadOne={'status': True, 'dRel': 40.})
  assert serv_drive.drive(MODEL_DECEL_ACTIVE).desiredSource != "MDECEL"
  assert serv_drive.serv.model_decel.gate == "lead"
  serv_drive.sm.data['radarState'] = log.RadarState.new_message()
  serv_drive.sm.alive['radarState'] = False
  assert serv_drive.drive(MODEL_DECEL_ACTIVE).desiredSource != "MDECEL"
  assert serv_drive.serv.model_decel.gate == "radar"
  serv_drive.sm.alive['radarState'] = True
  serv_drive.sm.data['modelV2'].velocity.x = []
  assert serv_drive.drive(MODEL_DECEL_ACTIVE).desiredSource != "MDECEL"
  assert serv_drive.serv.model_decel.gate == "model"


def test_carrot_serv_mode3_adds_targets_below_the_floor(serv_drive):
  serv_drive.sm.data['carState'] = car.CarState.new_message(vEgo=LOW, vEgoCluster=LOW, vCruiseCluster=100.)
  serv_drive.sm.data['modelV2'].velocity.x = plan(v0=LOW)
  assert serv_drive.drive(MODEL_DECEL_ACTIVE).desiredSource != "MDECEL"  # mode 2: idle below the floor
  result = serv_drive.drive(MODEL_DECEL_NO_FLOOR)
  assert result.desiredSource == "MDECEL"
  assert result.desiredSpeed == int((LOW - PLAN_HORIZON_S) * 3.6)
  serv_drive.sm.data['modelV2'].velocity.x = plan(v0=LOW, decel=2.0)
  assert serv_drive.drive(MODEL_DECEL_NO_FLOOR, n=1).desiredSpeed == 0


def test_carrot_serv_shadow_also_logs_mode3(serv_drive):
  shadow_events = []
  serv_drive.serv.model_decel_no_floor.log = shadow_events.append
  serv_drive.sm.data['carState'] = car.CarState.new_message(vEgo=LOW, vEgoCluster=LOW, vCruiseCluster=100.)
  serv_drive.sm.data['modelV2'].velocity.x = plan(v0=LOW)
  result = serv_drive.drive(MODEL_DECEL_SHADOW)
  assert result.desiredSource != "MDECEL" and result.desiredSpeed > 70
  assert serv_drive.events == []  # mode 1 itself is idle below the floor
  assert shadow_events[0] == {**shadow_events[0], "phase": "start", "mode": MODEL_DECEL_NO_FLOOR, "shadow_no_floor": True}
  serv_drive.drive(MODEL_DECEL_OFF, n=1)
  assert shadow_events[-1]["reason"] == "off"


def test_carrot_serv_mode3_hands_a_signal_logic_stop_over(serv_drive):
  serv_drive.sm.data['carState'] = car.CarState.new_message(vEgo=LOW, vEgoCluster=LOW, vCruiseCluster=100.)
  serv_drive.sm.data['modelV2'].velocity.x = plan(v0=LOW, decel=2.0)
  assert serv_drive.drive(MODEL_DECEL_NO_FLOOR).desiredSpeed == 0
  serv_drive.sm.data['carState'] = car.CarState.new_message(vEgo=0., vEgoCluster=0., vCruiseCluster=100.,
                                                            standstill=True)
  serv_drive.sm.data['modelV2'].velocity.x = [0.0] * len(T)
  serv_drive.sm.data['longitudinalPlan'] = log.LongitudinalPlan.new_message(xState=5)
  for table in (serv_drive.sm.seen, serv_drive.sm.alive, serv_drive.sm.valid, serv_drive.sm.updated):
    table['longitudinalPlan'] = True
  serv_drive.sm.recv_time['longitudinalPlan'] = 100.
  result = serv_drive.drive(MODEL_DECEL_NO_FLOOR, n=1)
  assert result.desiredSource != "MDECEL"
  assert serv_drive.events[-1]["reason"] == "signal"


def test_carrot_serv_mode3_holds_a_model_stop(serv_drive):
  serv_drive.sm.data['carState'] = car.CarState.new_message(vEgo=LOW, vEgoCluster=LOW, vCruiseCluster=100.)
  serv_drive.sm.data['modelV2'].velocity.x = plan(v0=LOW, decel=2.0)
  serv_drive.drive(MODEL_DECEL_NO_FLOOR)
  serv_drive.sm.data['carState'] = car.CarState.new_message(vEgo=0., vEgoCluster=0., vCruiseCluster=100.,
                                                            standstill=True)
  serv_drive.sm.data['modelV2'].velocity.x = going()
  serv_drive.sm.data['modelV2'].action.desiredAcceleration = 0.8
  result = serv_drive.drive(MODEL_DECEL_NO_FLOOR, n=40)
  assert (result.desiredSource, result.desiredSpeed) == ("MDECEL", 0)
  serv_drive.sm.data['carState'].gasPressed = True
  assert serv_drive.drive(MODEL_DECEL_NO_FLOOR, n=1).desiredSource != "MDECEL"
  assert serv_drive.events[-1]["reason"] == "gas"
