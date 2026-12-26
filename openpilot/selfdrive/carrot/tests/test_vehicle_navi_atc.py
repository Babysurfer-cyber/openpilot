"""Stock-navigation (vNAVI) selected-route turns feed the existing ATC path.

CarState.vehicleNaviTurn* comes from opendbc's NaviTurn (selected-route ADASIS
stubs on the EV6). These tests cover only what carrot_serv does with it: the
route-drive switch, the priority against external navigation, the distance
handling, the separate ATC settings and the optional Params keys.
"""

import json
import re
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.carrot import carrot_serv
from openpilot.selfdrive.carrot.atc_guidance import ATC_HOLD_NONE
from openpilot.selfdrive.carrot.tests.test_carrot_navi_atc import (MemoryParams, NavigationSubMaster, metadata,
                                                                   native_message, navigation_message)

REPO = Path(__file__).resolve().parents[3]
VEHICLE_NAVI_KEYS = {
  'VehicleNaviRouteDrive': ('BOOL', '0'),
  'VehicleNaviAtcSeparateSettings': ('BOOL', '0'),
  'VehicleNaviAtcMode': ('INT', '0'),
  'VehicleNaviAtcTurnSpeed': ('INT', '20'),
  'VehicleNaviAtcTurnEnd': ('INT', '6'),
  'VehicleNaviAtcMapChange': ('INT', '0'),
}


class VehicleNaviParams(MemoryParams):
  ints: dict[str, int] = {}
  bools: dict[str, bool] = {}
  unknown: set[str] = set()

  def get_int(self, key):
    if key in self.unknown:
      raise carrot_serv.UnknownKeyName(key)
    return self.ints.get(key, super().get_int(key))

  def get_bool(self, key):
    if key in self.unknown:
      raise carrot_serv.UnknownKeyName(key)
    return self.bools.get(key, super().get_bool(key))


def safe_guiding_message(*, sequence=1, sdi=False):
  """CarrotNavi connected without a route or guidance item (SafeGuiding / camera only)."""
  message = navigation_message(sdi=sdi)
  message.navigationStatus.routePresent = False  # no destination route, as the APK reports SafeGuiding
  message.guidanceCurrent.meta.present = False
  message.route.meta.present = False
  message.speed.meta.sequence = sequence
  return message


def stock_turn(car_state, info=1, distance=300., source=2):
  car_state.vehicleNaviTurnInfo = info
  car_state.vehicleNaviTurnDistance = distance
  car_state.vehicleNaviTurnSource = source


def make_drive(monkeypatch):
  VehicleNaviParams.ints = {}
  VehicleNaviParams.bools = {'VehicleNaviRouteDrive': True}
  VehicleNaviParams.unknown = set()
  monkeypatch.setattr(carrot_serv, 'Params', VehicleNaviParams)
  monkeypatch.setattr(carrot_serv.messaging, 'new_message', native_message, raising=False)
  clock = SimpleNamespace(now=100.)
  monkeypatch.setattr(carrot_serv.time, 'monotonic', lambda: clock.now)
  serv = carrot_serv.CarrotServ()
  sm = NavigationSubMaster()
  sm.seen['carrotNavi'] = False  # no external navigation unless a test connects one
  publications = {}
  publisher = SimpleNamespace(send=lambda name, message: publications.__setitem__(name, message))

  class Drive:
    params = VehicleNaviParams

    def __init__(self):
      self.serv, self.sm, self.clock, self.publications = serv, sm, clock, publications
      self.odometer = 0.
      self.cs = sm.data['carState']

    def carrot_navi(self, message):
      sm.seen['carrotNavi'] = True
      sm.data['carrotNavi'] = message

    def update(self, *, dt=0.05, move=0., message=None):
      clock.now += dt
      self.odometer += move
      if message is not None:
        self.carrot_navi(message)
      sm.recv_time['carrotNavi'] = clock.now
      sm.data['selfdriveState'].distanceTraveled = self.odometer
      serv.update_navi('127.0.0.1', sm, publisher, 250., (), (), 300., 'gpsLocationExternal')
      return publications['carrotMan'].carrotMan

  return Drive()


@pytest.fixture
def vnavi(monkeypatch):
  return make_drive(monkeypatch)


def test_route_drive_off_by_default_ignores_the_stock_turn(vnavi):
  vnavi.params.bools = {}
  stock_turn(vnavi.cs)
  result = vnavi.update()
  assert vnavi.serv.vehicleNaviRouteDrive is False
  assert result.xTurnInfo == -1
  assert result.atcType == 'none'
  assert result.vehicleNaviAtcActive is False
  assert result.desiredSpeed >= 200


def test_stock_turn_reaches_the_existing_atc(vnavi):
  stock_turn(vnavi.cs, info=2, distance=60.)
  result = vnavi.update()
  assert result.vehicleNaviAtcActive is True
  assert result.xTurnInfo == 2
  assert result.xDistToTurn == 60
  assert result.atcType in ('turn right', 'atc right')
  assert result.atcHoldReason == ATC_HOLD_NONE
  assert result.desiredSource == 'atc'
  assert result.desiredSpeed < 54
  # Guidance owned by the car's route has no text, ETA or remaining distance of its own.
  assert result.szTBTMainText == ''
  assert vnavi.serv.xTurnInfoNext == -1


def test_distance_is_replaced_from_car_state_and_not_counted_down_twice(vnavi):
  stock_turn(vnavi.cs, distance=300.)
  vnavi.update()
  for expected in (290., 280., 270.):
    stock_turn(vnavi.cs, distance=expected)
    result = vnavi.update(move=10.)
    assert result.xDistToTurn == pytest.approx(expected, abs=1)
    assert vnavi.serv.xDistToTurn == pytest.approx(expected)


@pytest.mark.parametrize('distance', (0., -5., float('nan'), float('inf')))
def test_new_item_never_starts_at_or_behind_the_car(vnavi, distance):
  stock_turn(vnavi.cs, distance=distance)
  result = vnavi.update()
  assert result.vehicleNaviAtcActive is False
  assert result.xTurnInfo == -1


def test_published_item_continues_past_the_point_until_minus_35_m(vnavi):
  stock_turn(vnavi.cs, distance=5.)
  vnavi.update()
  for distance in (-5., -20., -34.):
    stock_turn(vnavi.cs, distance=distance)
    result = vnavi.update(move=10.)
    assert result.vehicleNaviAtcActive is True
    assert vnavi.serv.xDistToTurn == pytest.approx(distance)
  stock_turn(vnavi.cs, distance=-35.)
  result = vnavi.update(move=1.)
  assert result.vehicleNaviAtcActive is False
  assert result.xTurnInfo == -1
  # The same point is not taken up again while the car state still reports it.
  stock_turn(vnavi.cs, distance=-30.)
  assert vnavi.update().xTurnInfo == -1


def test_roundabout_ahead_slows_down_without_a_turn_or_signal(vnavi):
  """vehicleNaviTurnInfo 5: the slowdown of a city turn, but no "turn right"/"atc right" that blinks or steers."""
  speeds = {}
  for info in (2, 5):
    vnavi.serv.xTurnInfo, vnavi.serv.xDistToTurn, vnavi.serv.vehicle_navi_tbt_active = -1, 0, False
    for distance in (300., 120., 40.):
      stock_turn(vnavi.cs, info=info, distance=distance)
      result = vnavi.update()
      assert (result.xTurnInfo, result.xDistToTurn, result.vehicleNaviAtcActive) == (info, distance, True)
      speeds.setdefault(distance, []).append(round(result.desiredSpeed, 1))
      if info == 5:
        assert result.atcType == ('straight prepare' if distance > 60. else 'straight')
  assert all(turn == roundabout for turn, roundabout in speeds.values()) and speeds[40.][0] < 45


def test_roundabout_exit_follows_as_a_right_turn(vnavi):
  stock_turn(vnavi.cs, info=5, distance=4.)
  assert vnavi.update().atcType == 'straight'
  stock_turn(vnavi.cs, info=-1, distance=0., source=2)  # inside the ring nothing is published
  result = vnavi.update()
  assert result.xTurnInfo == -1 and result.atcType == 'none'
  stock_turn(vnavi.cs, info=2, distance=12.)
  result = vnavi.update()
  assert (result.xTurnInfo, result.xDistToTurn, result.atcType) == (2, 12, 'turn right')


def test_roundabout_reaches_the_navigation_model_as_an_approach_only(vnavi):
  stock_turn(vnavi.cs, info=5, distance=80.)
  vnavi.update()
  instruction = vnavi.publications['navInstructionCarrot'].navInstructionCarrot
  assert (instruction.maneuverType, instruction.maneuverModifier) == ('roundabout', 'straight')
  assert instruction.maneuverDistance == pytest.approx(80.)


def atc_mode(vnavi, mode, *, separate=None, enabled=True):
  vnavi.params.ints = {'AutoTurnControl': mode} | ({} if separate is None else {'VehicleNaviAtcMode': separate})
  vnavi.params.bools = {'VehicleNaviRouteDrive': True, 'AutoTurnControlEnabled': enabled,
                        'VehicleNaviAtcSeparateSettings': separate is not None}
  vnavi.serv.update_params()


def exit_signal(vnavi):
  return vnavi.update().atcRoundaboutExit


def test_roundabout_exit_signal_is_a_lamp_and_nothing_else(vnavi):
  """A flat roundabout: the signal, but no ATC item, slowdown or guidance."""
  atc_mode(vnavi, 2)
  before = vnavi.update()
  assert not before.atcRoundaboutExit
  vnavi.cs.vehicleNaviRoundaboutExit = True
  result = vnavi.update()
  assert result.atcRoundaboutExit
  assert (result.atcType, result.xTurnInfo, result.vehicleNaviAtcActive) == ('none', -1, False)
  assert (result.desiredSpeed, result.desiredSource) == (before.desiredSpeed, before.desiredSource)
  vnavi.cs.vehicleNaviRoundaboutExit = False
  assert not exit_signal(vnavi)


@pytest.mark.parametrize('mode,separate,enabled,signal', (
  (0, None, True, False), (1, None, True, True), (2, None, True, True), (3, None, True, False), (2, None, False, False),
  (0, 1, True, True), (0, 2, True, True), (2, 0, True, False), (2, 3, True, False), (0, 2, False, False)))
def test_roundabout_exit_signal_follows_the_atc_mode(vnavi, mode, separate, enabled, signal):
  """Modes 1 and 2 signal and steer; 0 and 3 (speed only) do not. The stock navigation's own mode counts if it is set."""
  atc_mode(vnavi, mode, separate=separate, enabled=enabled)
  vnavi.cs.vehicleNaviRoundaboutExit = True
  assert exit_signal(vnavi) == signal


def test_roundabout_exit_signal_needs_the_stock_route_to_own_the_turns(vnavi):
  atc_mode(vnavi, 2)
  vnavi.cs.vehicleNaviRoundaboutExit = True
  assert exit_signal(vnavi)
  assert vnavi.update(message=navigation_message()).atcRoundaboutExit is False  # CarrotNavi guides to a destination


def test_roundabout_exit_signal_needs_the_route_drive_switch(vnavi):
  atc_mode(vnavi, 2)
  vnavi.params.bools['VehicleNaviRouteDrive'] = False
  vnavi.serv.update_params()
  vnavi.cs.vehicleNaviRoundaboutExit = True
  assert not exit_signal(vnavi)


@pytest.mark.parametrize('info', (0, 6, 7, 8, 9, 10))
def test_other_stock_guidance_codes_are_not_city_turns(vnavi, info):
  stock_turn(vnavi.cs, info=info, distance=60.)
  assert vnavi.update().xTurnInfo == -1


def test_next_point_ahead_replaces_a_passed_item(vnavi):
  stock_turn(vnavi.cs, distance=5.)
  vnavi.update()
  stock_turn(vnavi.cs, distance=-10.)
  vnavi.update(move=15.)
  # A larger distance is a new item; like any new item it must lie ahead of the car.
  stock_turn(vnavi.cs, distance=150.)
  result = vnavi.update()
  assert result.vehicleNaviAtcActive is True
  assert vnavi.serv.xDistToTurn == 150.


@pytest.mark.parametrize('cancel', ('source', 'info', 'setting'))
def test_cancel_reroute_or_setting_off_releases_the_item_at_once(vnavi, cancel):
  stock_turn(vnavi.cs, distance=40.)
  assert vnavi.update().atcType in ('turn left', 'atc left')
  if cancel == 'source':
    stock_turn(vnavi.cs, info=0, distance=0., source=0)
  elif cancel == 'info':
    stock_turn(vnavi.cs, info=6, distance=40.)  # not guidance the stock route gives
  else:
    vnavi.params.bools = {}
  result = vnavi.update(move=1.)
  assert result.vehicleNaviAtcActive is False
  assert result.xTurnInfo == -1
  assert result.atcType == 'none'
  assert result.desiredSpeed >= 200


def test_mpp_candidates_never_drive_atc(vnavi):
  vnavi.cs.vehicleNaviMppTurnInfo = 1
  vnavi.cs.vehicleNaviMppDistance = 80.
  vnavi.cs.vehicleNaviMppAngle = -90.
  vnavi.cs.vehicleNaviMppValid = True
  vnavi.cs.vehicleNaviRouteState = 0
  result = vnavi.update()
  assert result.vehicleNaviAtcActive is False
  assert result.xTurnInfo == -1
  assert result.atcType == 'none'


def test_carrot_navi_route_owns_turn_guidance(vnavi):
  stock_turn(vnavi.cs, info=1, distance=300.)
  result = vnavi.update(message=navigation_message(turn_type=13, distance=150))
  assert vnavi.serv.vehicle_navi_blocker == 'carrot_navi'
  assert result.vehicleNaviAtcActive is False
  assert result.xTurnInfo == 2
  assert result.xDistToTurn == 150


def test_carrot_navi_without_route_leaves_turns_to_the_stock_route(vnavi):
  stock_turn(vnavi.cs, info=1, distance=300.)
  vnavi.cs.vEgo = vnavi.cs.vEgoCluster = 100. / 3.6
  result = vnavi.update(message=safe_guiding_message(sdi=True))
  assert vnavi.serv.carrot_navi_active
  assert vnavi.serv.vehicle_navi_blocker is None
  assert result.vehicleNaviAtcActive is True
  assert result.xTurnInfo == 1
  # CarrotNavi's camera stays exactly as it is.
  assert result.xSpdType == 1
  assert result.xSpdLimit == 60
  assert result.xSpdDist == 100


def test_carrot_navi_guidance_takes_over_with_its_own_values(vnavi):
  stock_turn(vnavi.cs, info=1, distance=300.)
  vnavi.update(message=safe_guiding_message())
  takeover = navigation_message(turn_type=12, distance=180)
  takeover.guidanceCurrent.meta.sequence = 2
  result = vnavi.update(move=5., message=takeover)
  assert result.vehicleNaviAtcActive is False
  assert result.xTurnInfo == 1
  assert result.xDistToTurn == 175  # CarrotNavi's 180 m less this frame's 5 m, as without a stock route


def test_destination_guidance_without_a_tbt_item_drops_the_stale_stock_item(vnavi):
  # A route item alone (SafeGuiding) is not a takeover; CarrotNavi destination guidance is,
  # even before its first TBT item arrives.
  stock_turn(vnavi.cs, info=1, distance=300.)
  vnavi.update(message=safe_guiding_message())
  route_only = safe_guiding_message()
  route_only.route.meta = metadata(sequence=2)
  route_only.navigationStatus.routePresent = True
  result = vnavi.update(move=5., message=route_only)
  assert vnavi.serv.vehicle_navi_blocker == 'carrot_navi'
  assert result.vehicleNaviAtcActive is False
  assert result.xTurnInfo == -1


@pytest.mark.parametrize('source', ('legacy', 'kisa'))
def test_legacy_or_kisa_navigation_blocks_the_stock_route(vnavi, source):
  stock_turn(vnavi.cs)
  if source == 'legacy':
    vnavi.serv.active_count = 80
  else:
    vnavi.serv.active_kisa_count = 100
  result = vnavi.update()
  assert vnavi.serv.vehicle_navi_blocker == source
  assert result.vehicleNaviAtcActive is False


def test_nav_instruction_blocks_the_stock_route_and_keeps_its_values(vnavi):
  stock_turn(vnavi.cs, info=1, distance=300.)
  vnavi.sm.alive['navInstruction'] = vnavi.sm.valid['navInstruction'] = True
  instruction = vnavi.sm.data['navInstruction']
  instruction.maneuverDistance = 120.
  instruction.maneuverType = 'turn'
  instruction.maneuverModifier = 'right'
  result = vnavi.update()
  assert vnavi.serv.vehicle_navi_blocker == 'nav_instruction'
  assert result.vehicleNaviAtcActive is False
  assert result.xTurnInfo == 2
  assert result.xDistToTurn == 120


def test_without_separate_settings_the_common_atc_settings_apply(vnavi):
  stock_turn(vnavi.cs, distance=40.)
  result = vnavi.update()
  assert vnavi.serv.vehicleNaviAtcSeparateSettings is False
  assert result.atcType in ('turn left', 'atc left')
  assert vnavi.serv.atcSpeed == 30  # AutoTurnControlSpeedTurn


@pytest.mark.parametrize(('mode', 'atc_type', 'speed_control'), (
  (0, False, False),
  (1, True, False),
  (2, True, True),
  (3, False, True),
))
def test_separate_settings_use_the_stock_navigation_mode(vnavi, mode, atc_type, speed_control):
  vnavi.params.bools = {'VehicleNaviRouteDrive': True, 'VehicleNaviAtcSeparateSettings': True}
  vnavi.params.ints = {'VehicleNaviAtcMode': mode, 'VehicleNaviAtcTurnSpeed': 15}
  stock_turn(vnavi.cs, distance=40.)
  result = vnavi.update()
  assert result.vehicleNaviAtcActive is True
  assert (result.atcType != 'none') is atc_type
  assert (result.desiredSource == 'atc') is speed_control
  if speed_control:
    assert vnavi.serv.atcSpeed == 15


def test_separate_settings_do_not_apply_to_external_navigation(vnavi):
  vnavi.params.bools = {'VehicleNaviRouteDrive': True, 'VehicleNaviAtcSeparateSettings': True}
  vnavi.params.ints = {'VehicleNaviAtcMode': 0}
  result = vnavi.update(message=navigation_message(turn_type=12, distance=20))
  assert result.vehicleNaviAtcActive is False
  assert result.atcType == 'turn left'  # the common AutoTurnControl (2)


def test_lfa_atc_toggle_off_also_stops_stock_navigation_atc(vnavi):
  vnavi.params.bools = {'VehicleNaviRouteDrive': True, 'VehicleNaviAtcSeparateSettings': True,
                        'AutoTurnControlEnabled': False}
  vnavi.params.ints = {'VehicleNaviAtcMode': 2}
  stock_turn(vnavi.cs, distance=40.)
  result = vnavi.update()
  assert result.atcType == 'none'
  assert result.desiredSpeed >= 200


def test_unregistered_optional_keys_fall_back_to_defaults(vnavi):
  vnavi.params.unknown = set(VEHICLE_NAVI_KEYS)
  stock_turn(vnavi.cs)
  result = vnavi.update()
  serv = vnavi.serv
  assert (serv.vehicleNaviRouteDrive, serv.vehicleNaviAtcSeparateSettings, serv.vehicleNaviAtcMode,
          serv.vehicleNaviAtcTurnSpeed, serv.vehicleNaviAtcTurnEnd, serv.vehicleNaviAtcMapChange) == (False, False, 0, 20, 6, 0)
  assert result.vehicleNaviAtcActive is False


def test_other_params_errors_are_not_hidden(vnavi, monkeypatch):
  original = vnavi.serv.params.get_int

  def broken(key):
    if key == 'VehicleNaviAtcMode':
      raise RuntimeError('params read failed')
    return original(key)

  monkeypatch.setattr(vnavi.serv.params, 'get_int', broken)
  with pytest.raises(RuntimeError):
    vnavi.update()


@pytest.mark.parametrize(('key', 'value', 'expected'), (
  ('VehicleNaviAtcMode', 9, 3), ('VehicleNaviAtcMode', -1, 0),
  ('VehicleNaviAtcTurnSpeed', 500, 100), ('VehicleNaviAtcTurnEnd', 99, 30),
))
def test_stock_navigation_settings_are_clamped(vnavi, key, value, expected):
  vnavi.params.ints = {key: value}
  vnavi.update()
  attribute = {'VehicleNaviAtcMode': 'vehicleNaviAtcMode', 'VehicleNaviAtcTurnSpeed': 'vehicleNaviAtcTurnSpeed',
               'VehicleNaviAtcTurnEnd': 'vehicleNaviAtcTurnEnd'}[key]
  assert getattr(vnavi.serv, attribute) == expected


def _manual_turn_run(vnavi, route_drive):
  vnavi.params.bools = {'VehicleNaviRouteDrive': route_drive}
  vnavi.cs.blinkerLever = 2
  vnavi.cs.leftBlinker = True
  results = [vnavi.update(dt=0.5, move=7.) for _ in range(6)]
  return [(r.desiredSource, round(r.desiredSpeed, 3)) for r in results]


def test_manual_turn_deceleration_is_unchanged(monkeypatch):
  runs = []
  for route_drive in (False, True):
    fixture = make_drive(monkeypatch)
    runs.append(_manual_turn_run(fixture, route_drive))
  assert runs[0] == runs[1]
  assert runs[1][-1][0] == 'turn'


def test_camera_deceleration_is_not_canceled_or_delayed_by_a_stock_turn(monkeypatch):
  speeds = []
  for route_drive in (False, True):
    drive = make_drive(monkeypatch)
    drive.params.bools = {'VehicleNaviRouteDrive': route_drive}
    drive.cs.vEgo = drive.cs.vEgoCluster = 100. / 3.6
    stock_turn(drive.cs, distance=1500.)
    result = drive.update(message=safe_guiding_message(sdi=True))
    assert (result.xSpdType, result.xSpdLimit, result.xSpdDist) == (1, 60, 100)
    speeds.append((result.desiredSource, result.desiredSpeed))
  assert speeds[0] == speeds[1]
  assert speeds[1][0] == 'CAM'


def test_section_control_is_kept_with_a_stock_turn(monkeypatch):
  outputs = []
  for route_drive in (False, True):
    drive = make_drive(monkeypatch)
    drive.params.bools = {'VehicleNaviRouteDrive': route_drive}
    drive.cs.vEgo = drive.cs.vEgoCluster = 90. / 3.6
    stock_turn(drive.cs, distance=400.)
    message = safe_guiding_message()
    message.speed.sectionPresent = message.speed.sectionActive = True
    message.speed.sectionSpeedLimitKph = 70
    message.speed.sectionRemainingDistanceM = 1500
    result = drive.update(message=message)
    assert result.vehicleNaviAtcActive is route_drive
    outputs.append((result.xSpdType, result.xSpdLimit, result.xSpdDist, result.desiredSource))
  assert outputs[0] == outputs[1]
  assert outputs[1][:2] == (4, 70)


def test_lane_count_and_mpp_diagnostics_never_change_control(monkeypatch):
  outputs = []
  for lanes in (False, True):
    drive = make_drive(monkeypatch)
    stock_turn(drive.cs, distance=120.)
    if lanes:
      cs = drive.cs
      cs.vehicleNaviMapLaneCount, cs.vehicleNaviMapLaneCountValid = 1, True
      cs.vehicleNaviSegmentLaneCount, cs.vehicleNaviSegmentFow, cs.vehicleNaviSegmentLaneValid = 4, 2, True
      cs.vehicleNaviMppTurnInfo, cs.vehicleNaviMppDistance, cs.vehicleNaviMppValid = 2, 60., True
    run = []
    for _ in range(5):
      r = drive.update(dt=0.1, move=1.5)
      run.append((r.xTurnInfo, r.xDistToTurn, r.atcType, r.desiredSource, round(r.desiredSpeed, 4), r.activeCarrot))
    outputs.append(run)
  assert outputs[0] == outputs[1]


def test_settings_menu_exposes_stock_navigation_atc_with_off_defaults():
  settings = json.loads((REPO / 'selfdrive/carrot_settings.json').read_text(encoding='utf-8'))
  groups = []
  for item in settings['params']:
    if item['group'] not in groups:
      groups.append(item['group'])
  assert groups[:2] == ['ATC · 자동회전', 'ATC · 순정내비']
  by_name = {item['name']: item for item in settings['params']}
  for key in VEHICLE_NAVI_KEYS:
    assert by_name[key]['group'] == 'ATC · 순정내비'
  for key in ('VehicleNaviRouteDrive', 'VehicleNaviAtcSeparateSettings', 'VehicleNaviAtcMode', 'AtcPreLaneChange'):
    assert by_name[key]['default'] == 0
  for key in ('AutoTurnControl', 'AutoTurnControlSpeedTurn', 'AutoTurnControlTurnEnd', 'AutoTurnMapChange',
              'AtcPreLaneChange'):
    assert by_name[key]['group'] == 'ATC · 자동회전'
  # No menu entry for features that this branch does not implement.
  assert not {'VehicleNaviAtcDisplayType', 'VehicleNaviAtcRightLaneChange', 'TollgateSpeedControl'} & set(by_name)


def test_params_keys_register_the_optional_keys_with_off_defaults():
  source = (REPO / 'common/params_keys.h').read_text(encoding='utf-8')
  for key, (kind, default) in VEHICLE_NAVI_KEYS.items():
    assert re.search(rf'\{{"{key}", \{{PERSISTENT, {kind}, "{default}"\}}\}}', source), key


def test_car_state_reports_the_stock_navigation_source():
  cs = car.CarState.new_message()
  assert cs.vehicleNaviTurnSource == 0
  assert cs.vehicleNaviTurnInfo == 0
  message = log.Event.new_message()
  message.init('carrotMan')
  assert message.carrotMan.vehicleNaviAtcActive is False


# --- highway exits/forks of the stock route (VehicleNaviHighwayFork, wip category) ---

def stock_fork(car_state, info=4, distance=300., kind=1, lanes=1):
  car_state.vehicleNaviForkInfo = info
  car_state.vehicleNaviForkDistance = distance
  car_state.vehicleNaviForkKind = kind
  car_state.vehicleNaviForkLaneCount = lanes


def fork_drive(monkeypatch, mode, *, route_drive=True):
  drive = make_drive(monkeypatch)
  drive.params.bools = {'VehicleNaviRouteDrive': route_drive}
  if mode is None:
    drive.params.unknown = {'VehicleNaviHighwayFork'}
  else:
    drive.params.ints = {'VehicleNaviHighwayFork': mode}
  drive.events = []
  drive.serv.navi_owner_log = drive.events.append
  drive.cs.vEgo = drive.cs.vEgoCluster = 100. / 3.6
  return drive


def test_highway_fork_defaults_to_shadow_when_the_key_is_unregistered(monkeypatch):
  drive = fork_drive(monkeypatch, None)
  stock_fork(drive.cs, distance=100.)
  result = drive.update()
  assert drive.serv.vehicleNaviHighwayFork == carrot_serv.VEHICLE_NAVI_FORK_SHADOW
  assert result.vehicleNaviAtcActive is False
  assert result.xTurnInfo == -1


def test_highway_fork_shadow_logs_the_fork_and_never_changes_control(monkeypatch):
  runs = []
  for with_fork in (False, True):
    drive = fork_drive(monkeypatch, 1)
    run = []
    for step in range(6):
      if with_fork:
        stock_fork(drive.cs, distance=400. - 60. * step)
      r = drive.update(dt=0.1, move=6.)
      run.append((r.xTurnInfo, r.xDistToTurn, r.atcType, r.desiredSource, round(r.desiredSpeed, 4), r.vehicleNaviAtcActive))
    runs.append(run)
    if with_fork:
      forks = [event for event in drive.events if event['vnavi_fork'] != -1]
      assert forks and forks[0]['vnavi_fork'] == 4 and forks[0]['vnavi_fork_kind'] == 1
      assert forks[0]['vnavi_fork_mode'] == 1 and forks[0]['vnavi_fork_dist_m'] == 400
      assert 'vnavi_fork' in forks[0]['changed']
      # Logged on changes only: the shrinking distance is no new event.
      assert len(forks) == 1
  assert runs[0] == runs[1]
  assert runs[1][-1][0] == -1 and runs[1][-1][2] == 'none'


@pytest.mark.parametrize(('info', 'atc'), ((3, 'fork left'), (4, 'fork right')))
def test_highway_fork_active_reaches_the_existing_fork_atc(monkeypatch, info, atc):
  drive = fork_drive(monkeypatch, 2)
  stock_fork(drive.cs, info=info, distance=150.)
  result = drive.update()
  assert result.vehicleNaviAtcActive is True
  assert (result.xTurnInfo, result.xDistToTurn) == (info, 150)
  assert result.atcType == atc
  assert result.szTBTMainText == '' and drive.serv.xTurnInfoNext == -1
  # Farther than the speed-dependent preparation window: prepared, not started.
  stock_fork(drive.cs, info=info, distance=1500.)
  assert drive.update().atcType == atc + ' prepare'


@pytest.mark.parametrize('gate', ('route_drive_off', 'carrot_navi', 'mode_off'))
def test_highway_fork_needs_route_drive_active_mode_and_no_other_navigation(monkeypatch, gate):
  drive = fork_drive(monkeypatch, 0 if gate == 'mode_off' else 2, route_drive=gate != 'route_drive_off')
  stock_fork(drive.cs, distance=150.)
  message = navigation_message(turn_type=13, distance=600) if gate == 'carrot_navi' else None
  result = drive.update(message=message)
  assert result.vehicleNaviAtcActive is False
  if gate == 'carrot_navi':
    assert drive.serv.vehicle_navi_blocker == 'carrot_navi'
    assert (result.xTurnInfo, result.xDistToTurn) == (2, 600)
  else:
    assert result.xTurnInfo == -1 and result.atcType == 'none'
  if gate == 'mode_off':
    assert all(event['vnavi_fork'] == -1 for event in drive.events)


def test_active_fork_holds_to_minus_35_m_then_releases_and_never_rearms(monkeypatch):
  drive = fork_drive(monkeypatch, 2)
  stock_fork(drive.cs, distance=5.)
  drive.update()
  for distance in (-5., -20., -34.):
    stock_fork(drive.cs, distance=distance)
    assert drive.update(move=10.).vehicleNaviAtcActive is True
    assert drive.serv.xDistToTurn == pytest.approx(distance)
  stock_fork(drive.cs, distance=-35.)
  result = drive.update(move=1.)
  assert result.vehicleNaviAtcActive is False and result.xTurnInfo == -1
  stock_fork(drive.cs, distance=-30.)
  assert drive.update().xTurnInfo == -1
  # The next junction ahead is a new item.
  stock_fork(drive.cs, info=3, distance=180., kind=2)
  result = drive.update()
  assert (result.xTurnInfo, result.xDistToTurn) == (3, 180)


def test_cleared_fork_releases_the_active_item_at_once(monkeypatch):
  drive = fork_drive(monkeypatch, 2)
  stock_fork(drive.cs, distance=150.)
  assert drive.update().atcType == 'fork right'
  stock_fork(drive.cs, info=0, distance=0., kind=0, lanes=0)
  result = drive.update(move=1.)
  assert result.vehicleNaviAtcActive is False
  assert result.xTurnInfo == -1 and result.atcType == 'none'


def test_city_turn_of_the_stock_route_comes_before_a_fork(monkeypatch):
  drive = fork_drive(monkeypatch, 2)
  stock_turn(drive.cs, info=1, distance=120.)
  stock_fork(drive.cs, info=4, distance=80.)
  result = drive.update()
  assert (result.xTurnInfo, result.xDistToTurn) == (1, 120)


@pytest.mark.parametrize(('value', 'expected'), ((9, 2), (-1, 0), (2, 2)))
def test_highway_fork_mode_is_clamped(monkeypatch, value, expected):
  drive = fork_drive(monkeypatch, value)
  drive.update()
  assert drive.serv.vehicleNaviHighwayFork == expected


def test_highway_fork_setting_lives_in_the_wip_category_with_shadow_default():
  settings = json.loads((REPO / 'selfdrive/carrot_settings.json').read_text(encoding='utf-8'))
  item = next(item for item in settings['params'] if item['name'] == 'VehicleNaviHighwayFork')
  assert (item['group'], item['egroup'], item['cgroup']) == ('wip', 'wip', 'wip')
  assert (item['min'], item['max'], item['default']) == (0, 2, 1)
  route_drive = next(item for item in settings['params'] if item['name'] == 'VehicleNaviRouteDrive')
  for key in ('descr', 'edescr', 'cdescr'):
    assert 'wip' in route_drive[key]
  source = (REPO / 'common/params_keys.h').read_text(encoding='utf-8')
  assert re.search(r'\{"VehicleNaviHighwayFork", \{PERSISTENT, INT, "1"\}\}', source)


def test_car_state_fork_fields_default_to_none():
  cs = car.CarState.new_message()
  assert (cs.vehicleNaviForkInfo, cs.vehicleNaviForkDistance, cs.vehicleNaviForkKind, cs.vehicleNaviForkLaneCount) == (0, 0., 0, 0)
