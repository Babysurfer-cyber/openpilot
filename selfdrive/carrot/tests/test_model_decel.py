"""ModelDecelSpeed: the model's final target speed as a decel-only carrot speed source (model_decel.py)."""
import math
from types import SimpleNamespace

import pytest

from cereal import car, log
from openpilot.selfdrive.carrot import carrot_serv
from openpilot.selfdrive.carrot.model_decel import (FLOOR_KPH, MODEL_DECEL_ACTIVE, MODEL_DECEL_OFF, MODEL_DECEL_SHADOW,
                                                    PLAN_HORIZON_S, ModelDecel, factor_ratio, lead_range_m,
                                                    plan_final_speed)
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
  def __init__(self, mode=MODEL_DECEL_ACTIVE, factor=100):
    self.events = []
    self.md = ModelDecel(log=self.events.append)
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


# carrot_serv: the "MDECEL" source is added only in apply mode (2).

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
