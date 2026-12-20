"""Far slower-lead acceleration suppression: only the MPC acceleration ceiling, never braking."""
import math
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib import far_lead_accel as fla
from openpilot.selfdrive.controls.lib.desire_lib.constants import OVERTAKE_ACCEL_INHIBIT
from openpilot.selfdrive.controls.lib.far_lead_accel import (
  CAP_ENTRY_STEP, CAP_RELEASE_STEP, MODE_OFF, MODE_SOFTEN, MODE_SUPPRESS, TUNING,
  FarLeadAccelSuppressor, FarLeadInputs,
)
from openpilot.selfdrive.controls.tests import test_motion_longitudinal_integration as harness

planner_module = harness.planner_module
mpc_module = harness.mpc_module

V_EGO = 20.0
T_FOLLOW = 1.0


def lead(d=80.0, v_rel=-3.0, v_ego=V_EGO, *, status=True, radar=True, prob=0.99, d_path=0.0, a_lead=0.0, track=7, cut_out=0.0):
  return NS(status=status, dRel=d, vRel=v_rel, vLead=v_ego + v_rel, aLeadK=a_lead, dPath=d_path, radar=radar,
            modelProb=prob, radarTrackId=track, cutOutConfidence=cut_out)


def inputs(lead_msg, **kw):
  base = dict(v_ego=V_EGO, a_ego=0.3, a_desired=0.4, v_cruise=27.0, steering_deg=0.0, t_follow=T_FOLLOW,
              lane_change=False, blinker=False, overtaking=False, engaged=True)
  base.update(kw)
  return FarLeadInputs(lead=lead_msg, **base)


def follow(v_rel, v_ego=V_EGO):
  """The MPC following distance the module uses for a lead at v_rel (defaults: comfort brake 2.5, stop 6 m)."""
  return T_FOLLOW * v_ego + 6.0 + (v_ego ** 2 - (v_ego + v_rel) ** 2) / (2 * 2.5)


class Closing:
  """A lead closing at v_rel; its distance follows the closing speed."""
  def __init__(self, d=80.0, v_rel=-3.0, **kw):
    self.d, self.v_rel, self.kw = d, v_rel, kw

  def step(self, s, n=1, **kw):
    for _ in range(n):
      self.d += self.v_rel * DT_MDL
      lead_kw = {**self.kw, **{k: v for k, v in kw.items() if k in ("radar", "prob", "d_path", "a_lead", "track", "cut_out", "status")}}
      in_kw = {k: v for k, v in kw.items() if k not in lead_kw}
      dec = s.update(inputs(lead(self.d, self.v_rel, **lead_kw), **in_kw))
    return dec


def suppressor(mode):
  s = FarLeadAccelSuppressor()
  s.mode = mode
  return s


def held(s, gap, v_rel=-1.5, n=1, **kw):
  """A lead held at `gap` beyond the following distance (t_app = gap / closing)."""
  for _ in range(n):
    s.update(inputs(lead(follow(v_rel) + gap, v_rel, **kw)))
  return s.decision


def test_constants_and_tuning():
  assert fla.PARAM == "FarLeadAccelSuppress"
  assert (MODE_OFF, MODE_SOFTEN, MODE_SUPPRESS) == (0, 1, 2)
  assert TUNING[MODE_SOFTEN] == fla.ModeTuning(20.0, 25.0, 0.20, 100.0, 110.0)
  assert TUNING[MODE_SUPPRESS] == fla.ModeTuning(40.0, 48.0, 0.0, 120.0, 130.0)
  assert all(t.t_off > t.t_on and t.d_off > t.d_on for t in TUNING.values())
  assert CAP_ENTRY_STEP == pytest.approx(0.5 * DT_MDL) and CAP_RELEASE_STEP == pytest.approx(1.0 * DT_MDL)
  assert fla.MIN_GAP_ON == 10.0 and fla.REARM_DELAY_S == 3.0


def test_following_distance_matches_the_mpc_formula():
  def mpc_desired(v_ego, v_lead, cb, stop, tf):   # long_mpc.desired_follow_distance
    return (v_ego ** 2) / (2 * cb) + tf * v_ego + stop - (v_lead ** 2) / (2 * cb)
  for v_ego, v_lead, tf in ((20.0, 15.0, 1.45), (30.0, 22.0, 1.2), (10.0, 0.0, 1.0)):
    x = inputs(lead(), v_ego=v_ego, t_follow=tf, comfort_brake=2.4, stop_distance=5.5)
    assert fla.desired_follow_distance(x, v_lead) == pytest.approx(mpc_desired(v_ego, v_lead, 2.4, 5.5, tf))
  x = inputs(lead(), v_ego=10.0)
  assert fla.desired_follow_distance(x, 30.0) == fla.MIN_DESIRED_DISTANCE    # never below the stop distance


def test_mode_off_never_touches_the_ceiling():
  s = suppressor(MODE_OFF)
  lead_c = Closing(d=40.0, v_rel=-8.0)
  for _ in range(200):
    dec = lead_c.step(s)
    assert not dec.active and dec.reason == "off" and not s.events
    for value in (-1.0, 0.0, 0.37, 1.6):
      assert s.apply(value) == value


@pytest.mark.parametrize("mode", [MODE_SOFTEN, MODE_SUPPRESS])
def test_closing_lead_lowers_the_ceiling_with_a_bounded_ramp(mode):
  s = suppressor(mode)
  lead_c = Closing(d=80.0, v_rel=-3.0)    # gap 80 - 48.2 = 31.8 m / 3 m/s = 10.6 s
  lead_c.step(s, 10)                      # radar lead seen for 0.45 s: not yet
  assert not s.active and s.decision.reason == "low_confidence"
  dec = lead_c.step(s)                    # 0.5 s
  assert dec.active and s.events[0][0] == "start"
  assert s.apply(1.2) == pytest.approx(0.4 - CAP_ENTRY_STEP)    # ramps down from a_desired 0.4
  previous = s.apply(1.2)
  for _ in range(40):
    lead_c.step(s)
    cap = s.apply(1.2)
    assert previous - CAP_ENTRY_STEP - 1e-9 <= cap <= previous
    previous = cap
  assert previous == pytest.approx(TUNING[mode].accel_cap)
  assert s.apply(-0.5) == -0.5            # a lower requested ceiling is never raised


def test_ceiling_starts_at_the_output_target_when_it_is_higher():
  s = suppressor(MODE_SUPPRESS)
  Closing().step(s, 11, a_desired=0.1, a_target=0.6)
  assert s.active and s.apply(2.0) == pytest.approx(0.6 - CAP_ENTRY_STEP)   # no step down in the output


def test_ceiling_starts_at_the_cap_when_already_below_it():
  s = suppressor(MODE_SUPPRESS)
  Closing().step(s, 11, a_desired=-0.3, a_target=-0.2)
  assert s.active and s.apply(1.0) == pytest.approx(0.0)


@pytest.mark.parametrize("mode", [MODE_SOFTEN, MODE_SUPPRESS])
def test_approach_time_threshold_per_mode(mode):
  t_on = TUNING[mode].t_on
  for t_app, expected in ((t_on - 1.0, True), (t_on + 1.0, False)):
    s = suppressor(mode)
    dec = held(s, t_app * 1.5, n=15)       # closing 1.5 m/s
    assert dec.active == expected, (mode, t_app, dec.reason)
    if not expected:
      assert dec.reason == "approach_time"


@pytest.mark.parametrize("mode", [MODE_SOFTEN, MODE_SUPPRESS])
def test_release_hysteresis_on_approach_time(mode):
  t = TUNING[mode]
  s = suppressor(mode)
  assert held(s, (t.t_on - 1.0) * 1.5, n=15).active
  assert held(s, (t.t_off - 0.5) * 1.5, n=5).active        # between on and off: held (same car, within 15 %)
  dec = held(s, (t.t_off + 1.0) * 1.5)
  assert not dec.active and dec.reason == "approach_time"


def test_far_lead_distance_per_mode():
  for mode in (MODE_SOFTEN, MODE_SUPPRESS):
    s = suppressor(mode)
    dec = held(s, TUNING[mode].d_on + 5.0 - follow(-1.5), n=15)
    assert not dec.active and dec.reason == "far"
  s = suppressor(MODE_SUPPRESS)
  assert held(s, 105.0 - follow(-2.0), v_rel=-2.0, n=15).active        # 105 m: mode 2 only
  s = suppressor(MODE_SOFTEN)
  assert held(s, 105.0 - follow(-2.0), v_rel=-2.0, n=15).reason == "far"


def test_needs_a_gap_beyond_the_following_distance_and_releases_inside_it():
  s = suppressor(MODE_SUPPRESS)
  dec = held(s, fla.MIN_GAP_ON - 1.0, n=15)
  assert not dec.active and dec.reason == "following"
  s = suppressor(MODE_SUPPRESS)
  assert held(s, fla.MIN_GAP_ON + 1.0, n=15).active
  for gap in range(10, 0, -1):                               # within 10 m but still beyond: held
    assert held(s, float(gap)).active
  dec = held(s, -0.5)
  assert not dec.active and dec.reason == "following"


def armed(mode=MODE_SUPPRESS):
  s = suppressor(mode)
  lead_c = Closing()
  lead_c.step(s, 40)
  assert s.active and s.apply(1.0) == pytest.approx(TUNING[mode].accel_cap)
  return s, lead_c


@pytest.mark.parametrize("change,reason", [
  (dict(lane_change=True), "lane_change"),
  (dict(blinker=True), "blinker"),
  (dict(overtaking=True), "overtake"),
  (dict(steering_deg=60.0), "steer"),
  (dict(v_ego=2.0), "slow"),
  (dict(d_path=1.5), "out_of_path"),
  (dict(cut_out=0.5), "cut_out"),
  (dict(a_lead=2.0), "lead_accelerating"),
])
def test_exclusions_release_and_ramp_back(change, reason):
  s, lead_c = armed()
  dec = lead_c.step(s, **change)
  assert not dec.active and dec.reason == reason
  assert s.events[0][0] == "end" and s.events[0][1]["reason"] == reason
  caps = [s.apply(1.0)]
  assert caps[0] == pytest.approx(CAP_RELEASE_STEP)
  for _ in range(30):
    lead_c.step(s, **change)
    caps.append(s.apply(1.0))
  steps = [b - a for a, b in zip(caps, caps[1:], strict=False)]
  assert all(step <= CAP_RELEASE_STEP + 1e-9 for step in steps)
  assert caps[-1] == 1.0 and not math.isfinite(s.cap_now)   # ramp done, back to the untouched ceiling


def test_path_and_lead_acceleration_hysteresis():
  s = suppressor(MODE_SUPPRESS)
  Closing(d_path=0.9).step(s, 20)
  assert not s.active and s.decision.reason == "out_of_path"      # 0.9 m does not start ...
  s, lead_c = armed()
  assert lead_c.step(s, 5, d_path=0.9).active                     # ... but keeps
  s = suppressor(MODE_SUPPRESS)
  Closing(a_lead=1.4).step(s, 20)                                 # closing 3 - 2 s * 1.4 = 0.2 < 0.5
  assert not s.active and s.decision.reason == "lead_accelerating"
  s, lead_c = armed()
  assert lead_c.step(s, 5, a_lead=1.4).active                     # 0.2 >= 0: keeps


def test_not_engaged_drops_the_ceiling_at_once():
  s, lead_c = armed()
  lead_c.step(s, engaged=False)
  assert s.decision.reason == "not_engaged" and s.apply(1.0) == 1.0


def test_lead_faster_releases():
  s, lead_c = armed()
  for _ in range(60):                       # the closing speed is low-passed (1 s)
    lead_c.v_rel = 0.5
    dec = lead_c.step(s)
    if not dec.active:
      break
  assert not dec.active and dec.reason in ("lead_not_slower", "approach_time")


def test_closing_speed_noise_is_filtered():
  s, lead_c = armed()
  for i in range(40):
    lead_c.v_rel = -3.0 if i % 2 else -0.1          # raw closing flickers below the release threshold
    assert lead_c.step(s).active


def test_rearm_delay_after_a_release():
  s, lead_c = armed()
  lead_c.step(s, blinker=True)
  assert not s.active
  n = 0
  while not lead_c.step(s).active:
    n += 1
    assert n < 200
  assert n * DT_MDL == pytest.approx(fla.REARM_DELAY_S, abs=2 * DT_MDL)
  assert s.decision.active


def test_oncoming_and_far_and_unconfident_leads_never_arm():
  for kw, reason in ((dict(v_rel=-25.0), "oncoming"), (dict(d=140.0), "far")):
    s = suppressor(MODE_SUPPRESS)
    Closing(**kw).step(s, 40)
    assert not s.active and s.decision.reason == reason
  s = suppressor(MODE_SUPPRESS)
  Closing(radar=False, prob=0.8).step(s, 60)
  assert not s.active and s.decision.reason == "low_confidence"
  s = suppressor(MODE_SUPPRESS)
  lead_c = Closing(radar=False, prob=0.95)
  lead_c.step(s, 20)
  assert not s.active          # vision-only needs 1 s
  lead_c.step(s)
  assert s.active


def test_stopped_lead_needs_longer_confirmation():
  s = suppressor(MODE_SUPPRESS)
  d = 110.0
  for i in range(41):                    # 0.5 m/s lead at 10 m/s: possibly parked at the roadside
    d -= 9.5 * DT_MDL
    s.update(inputs(lead(d, -9.5, v_ego=10.0), v_ego=10.0))
    if i == 38:
      assert not s.active and s.decision.reason == "low_confidence"
  assert s.active


def test_short_dropout_holds_long_dropout_releases():
  s, lead_c = armed()
  for _ in range(19):
    s.update(inputs(lead(status=False)))
  assert s.active
  for _ in range(3):
    s.update(inputs(lead(status=False)))
  assert not s.active and s.decision.reason == "no_lead"


def test_a_different_lead_releases_and_restarts_confidence():
  s, lead_c = armed()
  lead_c.d -= 30.0                 # a different car: distance jump beyond 15 %
  dec = lead_c.step(s)
  assert not dec.active and dec.reason == "lead_changed"
  s, lead_c = armed()
  lead_c.d += 8.0                  # radar -> vision switch on the same car (within 15 % of ~70 m)
  assert lead_c.step(s, radar=False).active
  s2 = suppressor(MODE_SUPPRESS)
  lead_c2 = Closing()
  lead_c2.step(s2, 5)
  lead_c2.d -= 20.0
  lead_c2.step(s2, 9)
  assert not s2.active and s2.decision.lead_age < fla.RADAR_MIN_AGE_S


def test_switching_to_off_mid_activation_ramps_out():
  s, lead_c = armed()
  s.mode = MODE_OFF
  lead_c.step(s)
  assert not s.active and s.events[0][0] == "end" and s.events[0][1]["reason"] == "off"
  assert s.apply(1.0) == pytest.approx(CAP_RELEASE_STEP)


def test_read_mode_once_a_second_and_clamped():
  values = {"FarLeadAccelSuppress": 2}
  params = NS(get_int=lambda key: values[key])
  s = FarLeadAccelSuppressor()
  s.read_mode(params)
  assert s.mode == 2
  values["FarLeadAccelSuppress"] = 7
  for _ in range(fla.PARAM_READ_FRAMES - 1):
    s.read_mode(params)
  assert s.mode == 2
  s.read_mode(params)
  assert s.mode == MODE_SUPPRESS            # clamped
  values["FarLeadAccelSuppress"] = -3
  for _ in range(fla.PARAM_READ_FRAMES):
    s.read_mode(params)
  assert s.mode == MODE_OFF

  def broken(_key):
    raise RuntimeError
  s.mode = 2
  for _ in range(fla.PARAM_READ_FRAMES):
    s.read_mode(NS(get_int=broken))
  assert s.mode == MODE_OFF


def test_event_fields_and_active_summary_rate():
  s = suppressor(MODE_SUPPRESS)
  lead_c = Closing(d=100.0)
  events = []
  for _ in range(100):
    lead_c.step(s)
    events += s.events
  phases = [e for e, _ in events]
  assert phases[0] == "start" and phases.count("start") == 1
  assert 3 <= phases.count("active") <= 5           # about once a second
  fields = events[0][1]
  for key in ("mode", "reason", "dRel", "vLead", "vRel", "aLead", "dPath", "radar", "prob", "leadAge",
              "tApproach", "gap", "closing", "vEgo", "vCruise", "aEgo", "cap"):
    assert key in fields
  assert fields["mode"] == 2 and fields["radar"] is True


# ───────────────────────── production planner ─────────────────────────
class ModeParams(harness.TestParams):
  def __init__(self, mode):
    self.mode = mode

  def get_int(self, key):
    return self.mode if key == "FarLeadAccelSuppress" else 0


class Recorder:
  def __init__(self):
    self.events = []

  def event(self, name, **fields):
    self.events.append((name, fields))

  def info(self, *_a, **_k):
    pass


def planner_with_mode(module, mode):
  module["Params"] = lambda: ModeParams(mode)
  module["cloudlog"] = Recorder()
  planner = module["LongitudinalPlanner"](NS(openpilotLongitudinalControl=True), init_v=15.0)
  planner.mpc.t_follow = 1.0     # the stub MPC has none; the module computes the following distance itself
  carrot = NS(mode="acc", soft_hold_active=False, jerk_factor_apply=1.0, aChangeCostStarting=10.0,
              lane_change_active=False, update=lambda *_: 72.0, get_carrot_accel=lambda *_: 1.0)
  return planner, carrot


def planner_inputs(d=70.0, v_rel=-3.0, **kw):   # following distance 37.2 m at 15 m/s
  sm = harness.PlannerInputs(risk=False)
  sm["carControl"].longActive = True
  sm["carState"].leftBlinker = sm["carState"].rightBlinker = False
  sm["radarState"].leadOne = log.RadarState.LeadData.new_message(
    status=True, radar=True, radarTrackId=5, dRel=d, vRel=v_rel, vLead=15.0 + v_rel, aLeadK=0.0, modelProb=0.99)
  for k, v in kw.items():
    setattr(sm["carState"], k, v)
  return sm


@pytest.fixture
def restore_params(planner_module):
  yield
  planner_module["Params"] = harness.TestParams
  planner_module.pop("cloudlog", None)


@pytest.mark.parametrize("mode,cap", [(MODE_SOFTEN, 0.2), (MODE_SUPPRESS, 0.0)])
def test_planner_lowers_only_the_upper_limit(planner_module, restore_params, mode, cap):
  baseline, carrot0 = planner_with_mode(planner_module, MODE_OFF)
  planner, carrot = planner_with_mode(planner_module, mode)
  for _ in range(60):
    baseline.update(planner_inputs(), carrot0)
    planner.update(planner_inputs(), carrot)
  assert baseline.mpc.accel_limits[1] == pytest.approx(1.0)
  assert planner.mpc.accel_limits[1] == pytest.approx(max(cap, planner.a_desired - 0.05))
  assert planner.mpc.accel_limits[0] == baseline.mpc.accel_limits[0]
  assert planner.far_lead.active


def test_planner_mode_off_is_identical(planner_module, restore_params):
  planner, carrot = planner_with_mode(planner_module, MODE_OFF)
  reference, carrot_ref = planner_with_mode(planner_module, MODE_OFF)
  reference.far_lead = None    # would raise if the off path touched it beyond read_mode
  calls = []
  planner.far_lead.update = lambda *a: calls.append(a)
  for _ in range(40):
    planner.update(planner_inputs(), carrot)
  assert not calls and planner.mpc.accel_limits[1] == pytest.approx(1.0)


def test_planner_gas_pedal_and_blinker_release(planner_module, restore_params):
  planner, carrot = planner_with_mode(planner_module, MODE_SUPPRESS)
  for _ in range(40):
    planner.update(planner_inputs(), carrot)
  assert planner.far_lead.active
  planner.update(planner_inputs(leftBlinker=True), carrot)
  assert not planner.far_lead.active and planner.far_lead.decision.reason == "blinker"
  for _ in range(80):                    # 3 s re-arm delay
    planner.update(planner_inputs(), carrot)
  assert planner.far_lead.active
  planner.update(planner_inputs(gasPressed=True), carrot)
  assert planner.far_lead.decision.reason == "not_engaged"
  assert planner.mpc.accel_limits[1] == pytest.approx(1.0)


def test_planner_logs_transitions_with_the_ceiling_before_and_after(planner_module, restore_params):
  planner, carrot = planner_with_mode(planner_module, MODE_SUPPRESS)
  for _ in range(40):
    planner.update(planner_inputs(), carrot)
  planner.update(planner_inputs(rightBlinker=True), carrot)
  events = planner_module["cloudlog"].events
  phases = [f["phase"] for name, f in events if name == "far_lead_accel"]
  assert phases[0] == "start" and phases[-1] == "end" and "active" in phases
  start = events[0][1]
  assert start["maxAccelBefore"] == 1.0 and start["maxAccelAfter"] < 1.0
  assert {"aTargetPrev", "tApproach", "dRel", "vLead", "vRel", "mode", "reason"} <= set(start)
  assert events[-1][1]["reason"] == "blinker"

@pytest.mark.parametrize("hud_state", [2, 4])
def test_planner_mode2_waiting_keeps_far_lead_suppression(planner_module, restore_params, hud_state):
  planner, carrot = planner_with_mode(planner_module, MODE_SUPPRESS)
  for _ in range(60):
    sm = planner_inputs()
    sm["modelV2"].meta.autoOvertakeState = hud_state
    sm["modelV2"].meta.autoOvertakeAccelState = OVERTAKE_ACCEL_INHIBIT
    planner.update(sm, carrot)
  assert planner.far_lead.active
  assert not planner.overtake_accel.overtaking
  assert planner.overtake_accel.gain == 1.0
  assert planner.mpc.accel_limits[1] == pytest.approx(max(0.0, planner.a_desired - 0.05))
