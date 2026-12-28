"""Production messages exercise the imported motion controller and its gate."""

from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from opendbc.car.hyundai.values import HyundaiExtFlags, HyundaiFlags
from openpilot.selfdrive.carrot.radar import radard_dpath as runtime
from openpilot.selfdrive.carrot.radar_motion.controller import DPathRadarOutput
from openpilot.selfdrive.carrot.radar_motion.front_seen import FrontRadarSeen
from openpilot.selfdrive.carrot.tests.test_radar_motion_predictor import model_with_lead


class FakeSm(dict):
  def __init__(self, model, *, time_s=10.0, v_ego=10.0, v_ego_cluster=0.0, device_yaw=0.0):
    model.timestampEof = int(time_s * 1e9)
    model.velocity = NS(x=(v_ego,))
    pose = log.LivePose.new_message(inputsOK=True, sensorsOK=True)
    pose.angularVelocityDevice.valid = True
    pose.angularVelocityDevice.z = device_yaw
    super().__init__(modelV2=model, carState=car.CarState.new_message(vEgo=v_ego, vEgoCluster=v_ego_cluster), livePose=pose)
    self.logMonoTime = {name: int(time_s * 1e9) for name in ("modelV2", "carState", "liveTracks", "livePose")}
    self.checks = True

  def all_checks(self):
    return self.checks


def car_params(source="corner235"):
  cp = car.CarParams.new_message(brand="hyundai", flags=int(HyundaiFlags.CANFD), radarDelay=0.0)
  cp.extFlags = int(HyundaiExtFlags.CORNER_RADAR_OBJECTS_235 if source == "corner235"
                    else HyundaiExtFlags.CORNER_RADAR_OBJECTS_180)
  return cp


def radar_point(track_id, distance, lateral, *, source="frontRadar", speed=-2.0, lateral_speed=0.0, state=2, v_ego=10.0):
  return dict(trackId=track_id, radarSource=source, dRel=distance, yRel=lateral,
              vRel=speed, vLead=v_ego + speed, yvRel=lateral_speed, measured=True, trackState=state)


@pytest.fixture
def params(monkeypatch):
  settings = {"EnableCornerRadar": 1, "EnableRadarTracks": 1}

  class Params:
    def get_int(self, key):
      return settings.get(key, 0)

  monkeypatch.setattr(runtime, "Params", Params)
  return settings


@pytest.mark.parametrize("source", ("corner180", "corner235"))
@pytest.mark.parametrize("mode", (0, 1, 2))
def test_corner_pipeline_requires_complete_vehicle_feature_gate(source, mode):
  cp = car_params(source)
  assert runtime.corner_radar_enabled(cp, mode) == (mode > 0)
  cp.extFlags = 0
  assert not runtime.corner_radar_enabled(cp, mode)
  cp = car_params(source)
  cp.flags = 0
  assert not runtime.corner_radar_enabled(cp, mode)
  cp = car_params(source)
  cp.brand = "toyota"
  assert not runtime.corner_radar_enabled(cp, mode)


def test_main_selects_one_pipeline_and_keeps_legacy_subscriptions_when_disabled(monkeypatch):
  from openpilot.selfdrive.controls import radard

  class EndLoop(Exception):
    pass

  def check_pipeline(enabled):
    cp = car_params()
    selected, subscriptions = [], []

    class Params:
      def get(self, *args, **kwargs):
        return b"car-params"

      def get_int(self, key):
        return enabled

    class NewRadar:
      def __init__(self, actual_cp):
        assert actual_cp is cp
        selected.append("trajectory")

    class LegacyRadar:
      def __init__(self, delay):
        selected.append("legacy")

    class Sm:
      def __init__(self, services, **kwargs):
        subscriptions.extend(services)
        assert "ignore_alive" not in kwargs and "ignore_valid" not in kwargs

      def update(self):
        raise EndLoop

    monkeypatch.setattr(radard, "Params", Params)
    monkeypatch.setattr(radard, "RadarD", LegacyRadar)
    monkeypatch.setattr(runtime, "DPathRadarD", NewRadar)
    monkeypatch.setattr(radard, "config_realtime_process", lambda *args: None)
    monkeypatch.setattr(radard, "messaging", NS(
      log_from_bytes=lambda *args: cp, SubMaster=Sm, PubMaster=lambda *args: None,
    ))
    with pytest.raises(EndLoop):
      radard.main()
    assert selected == (["trajectory"] if enabled else ["legacy"])
    assert ("livePose" in subscriptions) == bool(enabled)

  for enabled in (0, 1, 2):
    check_pipeline(enabled)


@pytest.mark.parametrize("source", ("corner180", "corner235"))
def test_original_cut_in_reaches_low_speed_auxiliary_lead_and_source_message(params, source):
  radar = runtime.DPathRadarD(car_params(source))
  saw_risk = False
  for index in range(32):
    distance, lateral = 12.0 - 0.10 * index, -3.0 + 0.05 * index
    sm = FakeSm(model_with_lead(30.0, 0.1, 12.0), time_s=10.0 + index * 0.05)
    rr = car.RadarData.new_message(points=[
      radar_point(10, 30.0, 0.1, speed=2.0),
      radar_point(49, distance, lateral),
      radar_point(1005, distance - 0.1, lateral - 0.1, source=source, lateral_speed=1.0),
    ])
    radar.update(sm, rr)
    saw_risk |= radar.radar_state.leadCutInRisk.status
  result = radar.radar_state
  assert radar.radar_state_valid
  assert result.leadOne.radarTrackId == 10
  assert result.leadTwo.status and result.leadTwo.radarTrackId == 1005
  assert result.leadTwo.dRel < result.leadOne.dRel
  assert str(result.leadTwo.radarSource) == source
  assert saw_risk
  with log.RadarState.from_bytes(result.to_bytes()) as decoded:
    assert str(decoded.leadTwo.radarSource) == source


@pytest.mark.parametrize("source", ("corner180", "corner235"))
def test_a_corner_car_the_front_radar_sees_too_is_marked_for_the_screen(params, source):
  radar = runtime.DPathRadarD(car_params(source))

  def seen(index, front, corner=True):
    sm = FakeSm(model_with_lead(60.0, 0.0, 12.0), time_s=10.0 + index * 0.05)
    points = [radar_point(1005, 25.0, 3.5, source=source)] if corner else []
    points += [radar_point(49, 25.2, 3.4)] if front else []
    radar.update(sm, car.RadarData.new_message(points=points))
    with log.RadarState.from_bytes(radar.radar_state.to_bytes()) as state:
      return [(str(c.radarSource), c.frontRadarSeen) for cars in (state.leadsLeft, state.leadsCenter, state.leadsRight) for c in cars]

  assert seen(0, front=False) == [(source, False)]
  assert seen(1, front=True) == [(source, True)]
  # A short miss does not change the colour on the screen; a lasting one does.
  assert seen(2, front=False) == [(source, True)]
  assert [seen(i, front=False) for i in range(3, 13)][-1] == [(source, False)]


def test_a_front_radar_car_is_never_marked(params):
  params["EnableCornerRadar"] = 0
  radar = runtime.DPathRadarD(car_params())
  sm = FakeSm(model_with_lead(60.0, 0.0, 12.0))
  radar.update(sm, car.RadarData.new_message(points=[radar_point(49, 25.0, 3.5)]))
  cars = [*radar.radar_state.leadsLeft, *radar.radar_state.leadsCenter, *radar.radar_state.leadsRight]
  assert [(str(c.radarSource), c.frontRadarSeen) for c in cars] == [("frontRadar", False)]


def test_front_radar_seen_forgets_old_and_out_of_order_times():
  memory = FrontRadarSeen()
  track = ("corner235", 1005)
  memory.update(10.0, [track])
  memory.update(10.4, [])
  assert track in memory
  memory.update(10.6, [])
  assert track not in memory
  memory.update(20.0, [track])
  memory.update(5.0, [])  # the clock went back (log replay)
  assert track not in memory


def drive_up_to_a_stopped_car(radar, *, state=0, corner=True, leaves=True, v_ego=18.0, cluster_kph=0, frames=20):
  """The lead (30 m ahead, 1 m/s slower than us) pulls out to the left; a stopped car stands in the lane 62 m ahead."""
  published = []
  for index in range(frames):
    lateral, ahead = (0.06 * index if leaves else 0.0), 62.0 - v_ego * 0.05 * index
    sm = FakeSm(model_with_lead(30.0, lateral, v_ego - 1.0), time_s=10.0 + index * 0.05, v_ego=v_ego, v_ego_cluster=cluster_kph / 3.6)
    points = [radar_point(10, 30.0, lateral, speed=-1.0, lateral_speed=1.2 if leaves else 0.0, state=0, v_ego=v_ego),
              radar_point(40, ahead, 0.1, speed=-v_ego, state=state, v_ego=v_ego)]
    if corner:
      points.append(radar_point(1005, ahead + 1.0, 0.3, source="corner180", speed=-v_ego, state=0, v_ego=v_ego))
    radar.update(sm, car.RadarData.new_message(points=points))
    assert radar.radar_state_valid and radar.radar_state.leadOne.radarTrackId == 10
    published.append(radar.radar_state.leadTwo.radarTrackId if radar.radar_state.leadTwo.status else None)
  return published


def test_a_stopped_car_behind_a_leaving_lead_is_lead_two_on_the_ev6_radar(params):
  # The EV6 front radar sends no object state (0). carrot-wip asks for state 2, so this never started here.
  radar = runtime.DPathRadarD(car_params("corner180"))
  published = drive_up_to_a_stopped_car(radar)
  first = published.index(40)
  assert set(published[:first]) == {None} and set(published[first:]) == {40}
  lead_one, lead_two = radar.radar_state.leadOne, radar.radar_state.leadTwo
  assert lead_two.dRel > lead_one.dRel + 3.0 and abs(lead_two.vLead) < 0.1
  assert not radar.radar_state.leadsCutIn


@pytest.mark.parametrize("change", ({"state": 1}, {"corner": False}, {"leaves": False}, {"v_ego": 59.0 / 3.6}))
def test_a_stopped_return_needs_both_radars_a_leaving_lead_and_our_speed(params, change):
  # Tentative in the front radar, seen by the front radar alone, the lead keeps its lane, or we drive below 60 km/h.
  assert set(drive_up_to_a_stopped_car(runtime.DPathRadarD(car_params("corner180")), **change)) == {None}


def drive_behind_a_lead_with_a_slower_car_ahead(radar, *, speed=10.0, gap=24.0, lateral=0.1, state=0, frames=20, slow_down=0.0,
                                                    ego=lambda index: 20.0, cluster_kph=0):
  """The lead (30 m, 20 m/s) keeps its lane; the car ahead of it drives at `speed`. No corner radar return."""
  ahead, lead_speed, published = 30.0 + gap, 20.0, []
  for index in range(frames):
    v_ego = ego(index)
    lead_speed = max(20.0 - slow_down * 0.05 * index, 0.0)
    ahead += (speed - v_ego) * 0.05
    offset = lateral(index) if callable(lateral) else lateral
    sm = FakeSm(model_with_lead(30.0, 0.0, lead_speed), time_s=10.0 + index * 0.05, v_ego=v_ego, v_ego_cluster=cluster_kph / 3.6)
    radar.update(sm, car.RadarData.new_message(points=[
      radar_point(10, 30.0, 0.0, speed=lead_speed - v_ego, state=0, v_ego=v_ego),
      radar_point(40, ahead, offset, speed=speed - v_ego, state=state, v_ego=v_ego)]))
    assert radar.radar_state_valid and radar.radar_state.leadOne.radarTrackId == 10
    published.append(radar.radar_state.leadTwo.radarTrackId if radar.radar_state.leadTwo.status else None)
  return published


@pytest.mark.parametrize("slower_kph", (21.0, 36.0))
def test_a_much_slower_car_ahead_of_the_lead_is_lead_two(params, slower_kph):
  radar, speed = runtime.DPathRadarD(car_params("corner180")), 20.0 - slower_kph / 3.6
  published = drive_behind_a_lead_with_a_slower_car_ahead(radar, speed=speed)
  first = published.index(40)
  assert first in range(5, 9)  # 0.25 s of the same track
  assert set(published[:first]) == {None} and set(published[first:]) == {40}
  lead_two = radar.radar_state.leadTwo
  assert lead_two.vLead == pytest.approx(speed, abs=0.1) and not radar.radar_state.leadsCutIn


@pytest.mark.parametrize("change", (
  {"speed": 20.0 - 19.0 / 3.6},  # less than 20 km/h slower
  {"speed": 14.0, "gap": 49.0},  # slower, but the lead itself still asks for more slowing
  {"lateral": 1.0},              # beside the lane centre
  {"state": 1},                  # tentative
  {"speed": 2.5},                # 3 m/s or less: only the stopped-car rule with its corner radar check
  {"speed": -10.0},              # oncoming
  {"ego": lambda index: 59.0 / 3.6},  # we drive below 60 km/h
))
def test_other_cars_ahead_of_the_lead_stay_out_of_lead_two(params, change):
  assert set(drive_behind_a_lead_with_a_slower_car_ahead(runtime.DPathRadarD(car_params("corner180")), **change)) == {None}


def test_a_car_beyond_the_lead_is_new_only_from_60_kph_and_stays_when_we_slow_for_it(params):
  taken = drive_behind_a_lead_with_a_slower_car_ahead(
    runtime.DPathRadarD(car_params("corner180")), ego=lambda index: (62.0 - max(0, index - 6) * 0.5) / 3.6, frames=30)
  assert taken[7:] == [40] * 23  # 50.5 km/h at the end
  faster = drive_behind_a_lead_with_a_slower_car_ahead(
    runtime.DPathRadarD(car_params("corner180")), ego=lambda index: (55.2 + index * 0.5) / 3.6, frames=20)
  assert faster == [None] * 10 + [40] * 10


@pytest.mark.parametrize("cluster_kph,expected", ((59, set()), (60, {40})))
def test_the_instrument_cluster_decides_the_60_kph(params, cluster_kph, expected):
  # vEgo is about 4 km/h lower than the cluster on the EV6.
  slower = drive_behind_a_lead_with_a_slower_car_ahead(
    runtime.DPathRadarD(car_params("corner180")), ego=lambda index: 56.0 / 3.6, cluster_kph=cluster_kph)
  stopped = drive_up_to_a_stopped_car(runtime.DPathRadarD(car_params("corner180")), v_ego=56.0 / 3.6, cluster_kph=cluster_kph)
  assert set(slower) - {None} == set(stopped) - {None} == expected


def test_a_held_stopped_car_stays_when_we_slow_below_60_kph(params):
  radar, ahead, published = runtime.DPathRadarD(car_params("corner180")), 62.0, []
  for index in range(24):
    v_ego = (64.0 - max(0, index - 10) * 0.7) / 3.6
    ahead -= v_ego * 0.05
    lateral = min(1.2, 0.06 * index)
    radar.update(FakeSm(model_with_lead(30.0, lateral, 16.0), time_s=10.0 + index * 0.05, v_ego=v_ego), car.RadarData.new_message(points=[
      radar_point(10, 30.0, lateral, speed=16.0 - v_ego, lateral_speed=1.2 if index < 20 else 0.0, state=0, v_ego=v_ego),
      radar_point(40, ahead, 0.1, speed=-v_ego, state=0, v_ego=v_ego),
      radar_point(1005, ahead + 1.0, 0.3, source="corner180", speed=-v_ego, state=0, v_ego=v_ego)]))
    published.append(radar.radar_state.leadTwo.radarTrackId if radar.radar_state.leadTwo.status else None)
  assert v_ego < 60.0 / 3.6
  assert 40 in published and set(published[published.index(40):]) == {40}


def test_the_slower_car_is_let_go_when_it_leaves_the_lane_or_the_lead_is_as_slow(params):
  leaves = drive_behind_a_lead_with_a_slower_car_ahead(
    runtime.DPathRadarD(car_params("corner180")), lateral=lambda index: 0.1 + max(0, index - 10) * 0.15, frames=30)
  assert 40 in leaves and leaves[-5:] == [None] * 5
  brakes = drive_behind_a_lead_with_a_slower_car_ahead(runtime.DPathRadarD(car_params("corner180")), slow_down=9.0, frames=30)
  assert 40 in brakes and brakes[-3:] == [None] * 3


def test_native_front_state_supports_stationary_position_evidence_in_production(params):
  params["EnableRadarTracks"] = 2
  radar = runtime.DPathRadarD(car_params())
  for index in range(18):
    t = index * 0.05
    distance = 120.0 - 23.0 * t
    model = model_with_lead(distance - 1.0, 0.0, 19.0, probability=0.65)
    model.leadsV3[0].xStd = (12.0,)
    model.leadsV3[0].vStd = (5.0,)
    sm = FakeSm(model, time_s=10.0 + t, v_ego=24.0, device_yaw=-0.04)
    rr = car.RadarData.new_message(points=[radar_point(53, distance, 0.2, speed=-23.0, v_ego=24.0)])
    radar.update(sm, rr)
  assert radar.radar_state_valid
  assert radar.radar_state.leadOne.radarTrackId == 53
  assert radar.radar_state.leadOne.radar
  assert radar.radar_state.leadOne.dRel > 100.0
  assert radar.radar_state.leadOne.vLead == pytest.approx(1.0)


def test_model_exposure_timestamp_yaw_sign_and_cutout_fields_survive_wrapper(params):
  radar = runtime.DPathRadarD(car_params())
  sm = FakeSm(model_with_lead(25.0, 0.0, 8.0), device_yaw=0.12)
  sm.logMonoTime["modelV2"] += 80_000_000
  sm.logMonoTime["livePose"] += 80_000_000
  sm.logMonoTime["liveTracks"] -= 20_000_000
  rr = car.RadarData.new_message(points=[radar_point(50, 25.0, 0.0)])
  captured = {}

  class Controller:
    def update(self, **kwargs):
      captured.update(kwargs)
      lead = dict(status=True, radar=True, radarTrackId=50, dRel=25.0,
                  cutOutTime=1.25, cutOutConfidence=0.5)
      return DPathRadarOutput(lead, None, None, None, (), (), (), (), (), (), None)

  radar.controller = Controller()
  radar.update(sm, rr)
  assert captured["time_s"] == 10.0
  assert captured["radar_to_model_time_s"] == pytest.approx(0.02)
  assert captured["yaw_rate_rad_s"] == pytest.approx(-0.12)
  with log.RadarState.from_bytes(radar.radar_state.to_bytes()) as decoded:
    assert str(decoded.leadOne.radarSource) == "frontRadar"
    assert decoded.leadOne.cutOutTime == 1.25
    assert decoded.leadOne.cutOutConfidence == 0.5


@pytest.mark.parametrize("failure", (
  "required_feed", "pose_flags", "pose_angular", "pose_nan", "pose_missing", "pose_old", "pose_future",
  "radar_old", "radar_future", "ego_nan",
))
def test_invalid_inputs_clear_outputs_and_motion_history_then_recover(params, failure):
  radar = runtime.DPathRadarD(car_params())
  sm = FakeSm(model_with_lead(25.0, 0.0, 8.0))
  rr = car.RadarData.new_message(points=[radar_point(50, 25.0, 0.0)])
  radar.update(sm, rr)
  previous = radar.controller
  radar.radar_state.leadOne.status = True
  radar.radar_state.leadOne.cutOutConfidence = 1.0
  radar.radar_state.leadCutInRisk.status = True
  if failure == "required_feed":
    sm.checks = False
  elif failure == "pose_flags":
    sm["livePose"].sensorsOK = False
  elif failure == "pose_angular":
    sm["livePose"].angularVelocityDevice.valid = False
  elif failure == "pose_nan":
    sm["livePose"].angularVelocityDevice.z = float("nan")
  elif failure == "pose_missing":
    sm.logMonoTime["livePose"] = 0
  elif failure == "pose_old":
    sm.logMonoTime["livePose"] -= 201_000_000
  elif failure == "pose_future":
    sm.logMonoTime["livePose"] += 51_000_000
  elif failure == "radar_old":
    sm.logMonoTime["liveTracks"] -= 151_000_000
  elif failure == "radar_future":
    sm.logMonoTime["liveTracks"] += 151_000_000
  elif failure == "ego_nan":
    sm["carState"].vEgo = float("nan")
  radar.update(sm, rr)
  assert not radar.radar_state_valid
  assert radar.controller is not previous
  assert not radar.radar_state.leadOne.status
  assert radar.radar_state.leadOne.cutOutConfidence == 0.0
  assert not radar.radar_state.leadCutInRisk.status
  assert not radar.radar_state.leadTwo.status
  assert not radar.radar_state.leadsCutIn
  sm = FakeSm(model_with_lead(25.0, 0.0, 8.0), time_s=10.1)
  radar.update(sm, rr)
  assert radar.radar_state_valid
  assert radar.radar_state.leadOne.cutOutConfidence == 0.0
  assert not radar.radar_state.leadCutInRisk.status


def cut_in_with_a_slower_car_ahead(missed, *, second=True, frames=60):
  """A car enters 14 m ahead, between us and the lead; both radars miss it for some frames after it is leadTwo."""
  radar, v_ego, published, taken = runtime.DPathRadarD(car_params("corner180")), 20.0, [], None
  for index in range(frames):
    t = index * 0.05
    lateral, moving = max(0.4, 3.2 - max(0.0, t - 0.6)), 0.6 < t < 3.4
    points = [radar_point(10, 45.0, 0.1, speed=0.0, state=0, v_ego=v_ego)]
    if second:
      points.append(radar_point(40, 78.0 - 6.5 * t, 0.05, speed=-6.5, state=0, v_ego=v_ego))
    if taken is None or not 5 <= index - taken < 5 + missed:
      points += [radar_point(49, 14.0, lateral, speed=0.0, state=0, v_ego=v_ego),
                 radar_point(1005, 13.7, lateral - 0.1, source="corner180", speed=0.0,
                             lateral_speed=-1.0 if moving else 0.0, state=0, v_ego=v_ego)]
    sm = FakeSm(model_with_lead(45.0, 0.1, v_ego), time_s=10.0 + t, v_ego=v_ego)
    radar.update(sm, car.RadarData.new_message(points=points))
    lead_two = radar.radar_state.leadTwo
    published.append({40: "second", 49: "cut-in", 1005: "cut-in"}[lead_two.radarTrackId] if lead_two.status else None)
    if taken is None and published[-1] == "cut-in":
      taken = index
  assert taken is not None
  return taken, published


@pytest.mark.parametrize("missed", (0, 1, 4, 8, 14))
def test_a_slower_car_ahead_never_costs_us_the_cut_in(params, missed):
  taken, published = cut_in_with_a_slower_car_ahead(missed)
  alone_taken, alone = cut_in_with_a_slower_car_ahead(missed, second=False)
  assert taken == alone_taken and "second" in published[:taken]
  assert [value == "cut-in" for value in published] == [value == "cut-in" for value in alone]
  # The slower car helps while the cut-in is not measured, and the cut-in is back at once.
  gap = range(taken + 5, taken + 5 + missed)
  assert {published[index] for index in gap} <= {"second"}
  assert set(published[taken + 5 + missed:]) == {"cut-in"}


def test_the_slower_car_keeps_the_place_when_the_cut_in_stays_away(params):
  taken, published = cut_in_with_a_slower_car_ahead(100)
  assert set(published[taken + 5:]) == {"second"}
