"""CarrotNavi and stock-navigation (vNAVI) ATC, congestion and HUD data work independently.

Policy (모든 ATC 작동은 기존 활성화 설정과 안전조건을 충족하는 경우에 한한다):

  CarrotNavi          stock destination   ATC turns from     congestion route bar
  destination route   set / not set       CarrotNavi         CarrotNavi whole route
  SafeGuiding         set                 stock navigation   up to 1 km ahead
  SafeGuiding         not set             none               up to 1 km ahead
  not connected       set                 stock navigation   none
  not connected       not set             none               none

The APK reports SafeGuiding as mode='guidance', guidanceActive=True with routePresent=False and a
route item carrying the explicit safeGuidanceAhead marker. Messages here are synthetic (a straight
road at a made-up origin); no recorded coordinates or road names.
"""
from types import SimpleNamespace

import pytest

from openpilot.cereal import custom
from openpilot.selfdrive.carrot import carrot_serv
from openpilot.selfdrive.carrot.carrot_navi_control import (
  CARROT_NAVI_MODE_DISCONNECTED, CARROT_NAVI_MODE_GUIDANCE, CARROT_NAVI_MODE_REROUTING, CARROT_NAVI_MODE_SAFE,
  CARROT_NAVI_MODE_UNKNOWN, classify_carrot_navi_mode, parse_carrot_navi_control)
from openpilot.selfdrive.carrot.route_congestion_cruise import (JAM_MAX_SET_SPEED_KPH, RouteCongestionCruiseCap,
                                                                traffic_snapshot_reason)
from openpilot.selfdrive.carrot.tests.test_vehicle_navi_atc import make_drive, stock_turn

HOLD_S = carrot_serv.CARROT_NAVI_DESTINATION_HOLD_S
# Gaps observed here, fixed and independent of the hold constant: a reroute or a TBT, status or
# service gap of this length must never let the stock route step into CarrotNavi destination guidance.
GAP_S = 5.0
DT = 0.05
TOTAL_M = 2000
LEFT_TURN, RIGHT_TURN = 12, 13  # CarrotNavi turnType -> xTurnInfo 1 / 2
CLEAR = ((0, TOTAL_M, 1),)
JAM_AHEAD = ((0, 300, 1), (300, 400, 3), (700, TOTAL_M - 700, 1))  # jam 200 m ahead of progress 100 m


class App:
  """The CarrotNavi APK as seen through carrotNavi: destination guidance, SafeGuiding or nothing."""

  def __init__(self, drive):
    self.drive = drive
    self.sequence = 0
    self.progress_m = 100

  def _meta(self, present=True):
    return {'present': present, 'sequence': self.sequence,
            'receivedMonoTimeNanos': int((self.drive.clock.now - 0.05) * 1e9)}

  def message(self, mode='safe', *, turn=None, off_route=False, traffic=CLEAR, route=True, marker=None,
              status=True, route_present=None):
    """mode: 'destination' (a CarrotNavi destination route) or 'safe' (SafeGuiding, 안심주행)."""
    self.sequence += 1
    destination = mode == 'destination'
    marker = (not destination) if marker is None else marker
    route_present = destination if route_present is None else route_present
    sections = [{'startDistanceM': s, 'lengthM': n, 'congestionCode': c} for s, n, c in (traffic or ())]
    return custom.CarrotNaviState.new_message(
      schemaVersion=1, connected=True, sessionId='navi-session',
      navigationStatus={'meta': self._meta(status), 'mode': 'guidance', 'guidanceActive': True,
                        'offRoute': off_route, 'routePresent': route_present},
      vehicle={'meta': self._meta(), 'latitude': 10.001, 'longitude': 20.001, 'headingDeg': 0., 'speedKph': 60.,
               'virtualGps': False},
      speed={'meta': self._meta(), 'roadLimitValid': True, 'roadLimitKph': 80},
      guidanceCurrent={'meta': self._meta(turn is not None), 'turnType': turn[0] if turn else 0,
                       'distanceM': turn[1] if turn else 0, 'mainText': 'maneuver' if turn else ''},
      guidanceNext={'meta': self._meta(False)},
      route={'meta': self._meta(route), 'totalDistanceM': TOTAL_M, 'remainingDistanceM': TOTAL_M - self.progress_m,
             'movedDistanceM': self.progress_m, 'remainingTimeSec': 240, 'trafficPresent': bool(sections),
             'safeGuidanceAhead': marker, 'trafficSections': sections},
      trafficSignal={'meta': self._meta(False)},
    )


class Rig:
  def __init__(self, monkeypatch):
    self.drive = make_drive(monkeypatch)
    self.app = App(self.drive)
    self.serv, self.cs, self.sm = self.drive.serv, self.drive.cs, self.drive.sm
    self.cs.vEgo = self.cs.vEgoCluster = 60. / 3.6
    self.events = []
    self.serv.navi_owner_log = self.events.append
    self.cap = RouteCongestionCruiseCap()

  def step(self, message=None, *, carrot=True, move=0.):
    """One 50 ms frame. carrot=False: the carrotNavi service stops arriving (disconnect / IPC loss)."""
    if not carrot:
      self.drive.clock.now += DT
      self.drive.odometer += move
      self.sm.alive['carrotNavi'] = False
      self.sm.data['selfdriveState'].distanceTraveled = self.drive.odometer
      self.serv.update_navi('127.0.0.1', self.sm, self.drive.publisher, 250., (), (), 300., 'gpsLocationExternal')
      return self.drive.publications['carrotMan'].carrotMan
    self.sm.alive['carrotNavi'] = True
    return self.drive.update(dt=DT, move=move, message=message)

  def congestion(self, target=110.):
    return self.cap.update(target, 60., self.sm, engaged=True, clear_target_kph=110., now_s=self.drive.clock.now)

  def traffic(self):
    return traffic_snapshot_reason(self.sm, self.drive.clock.now)


@pytest.fixture
def rig(monkeypatch):
  r = Rig(monkeypatch)
  # make_drive keeps its publisher private; expose it for frames without a carrotNavi message.
  r.drive.publisher = SimpleNamespace(send=lambda name, message: r.drive.publications.__setitem__(name, message))
  return r


def owner(result, rig):
  if result.vehicleNaviAtcActive:
    return 'vehicle_navi'
  return 'carrot_navi' if rig.serv.vehicle_navi_blocker == 'carrot_navi' and result.xTurnInfo > 0 else 'none'


# ───────────────────── §3 policy table ─────────────────────

@pytest.mark.parametrize(('carrot', 'stock', 'atc', 'bar'), [
  ('destination', True, 'carrot_navi', 'route'),
  ('destination', False, 'carrot_navi', 'route'),
  ('safe', True, 'vehicle_navi', 'safe'),
  ('safe', False, 'none', 'safe'),
  ('disconnected', True, 'vehicle_navi', None),
  ('disconnected', False, 'none', None),
])
def test_policy_table(rig, carrot, stock, atc, bar):
  if stock:
    stock_turn(rig.cs, info=2, distance=300.)
  turn = (LEFT_TURN, 150) if carrot == 'destination' else None
  message = None if carrot == 'disconnected' else rig.app.message(carrot, turn=turn)
  result = rig.step(message, carrot=carrot != 'disconnected')
  assert owner(result, rig) == atc
  assert result.xTurnInfo == {'carrot_navi': 1, 'vehicle_navi': 2, 'none': -1}[atc]
  snapshot, _ = rig.traffic()
  if bar is None:
    assert snapshot is None
  else:
    assert snapshot is not None and snapshot.safe_ahead is (bar == 'safe')
  # Only destination guidance has a remaining distance / arrival time.
  assert (result.nGoPosDist > 0) is (carrot == 'destination')
  expected_mode = {'destination': CARROT_NAVI_MODE_GUIDANCE, 'safe': CARROT_NAVI_MODE_SAFE,
                   'disconnected': CARROT_NAVI_MODE_DISCONNECTED}[carrot]
  assert rig.serv.carrot_navi_mode == expected_mode


def test_safe_guiding_route_item_alone_never_takes_turn_ownership(rig):
  """Reproduction of the reported blocking: a SafeGuiding route item used to block stock ATC."""
  stock_turn(rig.cs, info=2, distance=300.)
  for _ in range(40):
    result = rig.step(rig.app.message('safe'))
    assert rig.serv.carrot_navi_control.route.present  # the item is received ...
    assert rig.serv.vehicle_navi_blocker is None       # ... but it is not destination guidance
    assert result.vehicleNaviAtcActive and result.xTurnInfo == 2
    assert result.nGoPosDist == 0 and result.nGoPosTime == 0


def test_cameras_limits_and_signals_only_keep_stock_ownership(rig):
  stock_turn(rig.cs, info=1, distance=250.)
  message = rig.app.message('safe', route=False, traffic=None, marker=False)
  message.speed.sdiPresent, message.speed.sdiType = True, 1
  message.speed.sdiDistanceM, message.speed.sdiSpeedLimitKph = 120, 60
  result = rig.step(message)
  assert result.vehicleNaviAtcActive and result.xTurnInfo == 1
  assert (result.xSpdType, result.xSpdLimit) == (1, 60)


# ───────────────────── §13 required scenarios ─────────────────────

def test_both_destinations_carrot_navi_wins_with_its_own_direction(rig):
  stock_turn(rig.cs, info=2, distance=300.)  # stock: right
  result = rig.step(rig.app.message('destination', turn=(LEFT_TURN, 180)))  # CarrotNavi: left
  assert not result.vehicleNaviAtcActive
  assert result.xTurnInfo == 1 and result.xDistToTurn == 180
  assert result.atcType.startswith(('turn left', 'atc left'))


def test_safe_guiding_with_stock_destination_uses_both_at_once(rig):
  stock_turn(rig.cs, info=2, distance=300.)
  rig.app.progress_m = 100
  results, actions = [], []
  for _ in range(3):
    results.append(rig.step(rig.app.message('safe', traffic=JAM_AHEAD)))
    actions.append(rig.congestion())
  assert all(r.vehicleNaviAtcActive and r.xTurnInfo == 2 for r in results)
  assert (JAM_MAX_SET_SPEED_KPH, 'jam') in actions


def test_congestion_updates_during_stock_atc_leave_both_unchanged(monkeypatch):
  """The same drive with and without congestion updates: identical stock ATC output, and the
  congestion policy sees identical actions with and without stock ATC events."""
  def drive(with_traffic, with_stock):
    rig = Rig(monkeypatch)
    rig.drive.publisher = SimpleNamespace(send=lambda n, m: rig.drive.publications.__setitem__(n, m))
    out, actions = [], []
    distance = 320.
    for frame in range(160):
      if with_stock:
        info = 2 if frame < 120 else 0  # the stock destination is cleared at frame 120
        stock_turn(rig.cs, info=info, distance=distance)
      if frame % 20 == 0:
        rig.app.progress_m = 100 + frame // 4
      traffic = (JAM_AHEAD if frame >= 40 else CLEAR) if with_traffic else CLEAR
      result = rig.step(rig.app.message('safe', traffic=traffic), move=60 / 3.6 * DT)
      distance -= 60 / 3.6 * DT
      out.append((result.vehicleNaviAtcActive, result.xTurnInfo, result.xDistToTurn, result.atcType, result.desiredSpeed))
      actions.append(rig.congestion())
    return out, actions

  stock_with, actions_with = drive(True, True)
  stock_without, _ = drive(False, True)
  _, actions_no_stock = drive(True, False)
  assert stock_with == stock_without
  assert actions_with == actions_no_stock
  assert any(action == (JAM_MAX_SET_SPEED_KPH, 'jam') for action in actions_with)
  assert stock_with[100][0] and not stock_with[130][0]  # stock released when its destination was cleared


def test_stock_destination_cleared_keeps_congestion(rig):
  stock_turn(rig.cs, info=1, distance=200.)
  assert rig.step(rig.app.message('safe')).vehicleNaviAtcActive
  stock_turn(rig.cs, info=0, distance=0.)
  result = rig.step(rig.app.message('safe'))
  assert not result.vehicleNaviAtcActive and result.xTurnInfo == -1
  snapshot, _ = rig.traffic()
  assert snapshot is not None and snapshot.safe_ahead


def test_safe_guiding_traffic_loss_keeps_stock_atc_and_hides_only_the_bar(rig):
  stock_turn(rig.cs, info=2, distance=300.)
  assert rig.step(rig.app.message('safe')).vehicleNaviAtcActive
  for route_item, marker, traffic in ((False, False, None), (True, True, None), (True, False, CLEAR)):
    result = rig.step(rig.app.message('safe', route=route_item, marker=marker, traffic=traffic))
    assert result.vehicleNaviAtcActive and result.xTurnInfo == 2
    snapshot, reason = rig.traffic()
    assert snapshot is None or not snapshot.safe_ahead
  assert rig.serv.carrot_navi_mode == CARROT_NAVI_MODE_SAFE


@pytest.mark.parametrize('gap', ('tbt', 'tbt_and_route', 'status_stale', 'reroute', 'reroute_no_route',
                                 'service_lost'))
def test_destination_gap_never_lets_the_stock_route_step_in(rig, gap):
  stock_turn(rig.cs, info=2, distance=300.)
  result = rig.step(rig.app.message('destination', turn=(LEFT_TURN, 200)))
  assert result.xTurnInfo == 1
  assert HOLD_S > GAP_S
  for _ in range(int(GAP_S / DT)):
    if gap == 'service_lost':
      result = rig.step(carrot=False)
    else:
      message = {
        'tbt': lambda: rig.app.message('destination'),
        'tbt_and_route': lambda: rig.app.message('destination', route=False, traffic=None),
        'status_stale': lambda: rig.app.message('destination', status=False),
        'reroute': lambda: rig.app.message('destination', off_route=True),
        'reroute_no_route': lambda: rig.app.message('destination', off_route=True, route=False, route_present=False,
                                                    traffic=None, marker=False),
      }[gap]()
      result = rig.step(message)
    assert not result.vehicleNaviAtcActive
    assert result.xTurnInfo == -1  # neither the old CarrotNavi item nor the stock one
    assert rig.serv.vehicle_navi_blocker == 'carrot_navi'
  assert rig.serv.carrot_navi_mode in (CARROT_NAVI_MODE_GUIDANCE, CARROT_NAVI_MODE_REROUTING)


def test_reroute_reported_with_its_route_holds_for_as_long_as_it_lasts(rig):
  stock_turn(rig.cs, info=2, distance=300.)
  rig.step(rig.app.message('destination', turn=(LEFT_TURN, 200)))
  for _ in range(int(3 * GAP_S / DT)):
    result = rig.step(rig.app.message('destination', off_route=True))
    assert not result.vehicleNaviAtcActive and result.xTurnInfo == -1
  assert rig.serv.carrot_navi_mode_raw == CARROT_NAVI_MODE_REROUTING
  result = rig.step(rig.app.message('destination', turn=(RIGHT_TURN, 400)))
  assert result.xTurnInfo == 2 and result.xDistToTurn == 400 and not result.vehicleNaviAtcActive


def test_unconfirmed_off_route_without_a_route_is_safe_guiding_after_the_hold(rig):
  """An APK left off_route without a route (seen in real logs without any destination) is not a reroute."""
  stock_turn(rig.cs, info=2, distance=300.)
  idle = dict(off_route=True, route=False, route_present=False, traffic=None, marker=False)
  assert rig.step(rig.app.message('safe', **idle)).vehicleNaviAtcActive  # no destination seen: immediately stock
  rig.step(rig.app.message('destination', turn=(LEFT_TURN, 200)))
  frames_blocked = 0
  while not (result := rig.step(rig.app.message('safe', **idle))).vehicleNaviAtcActive:
    frames_blocked += 1
    assert result.xTurnInfo == -1
  assert frames_blocked * DT >= GAP_S
  assert HOLD_S - 2 * DT <= frames_blocked * DT <= HOLD_S + 2 * DT
  assert result.xTurnInfo == 2


def test_destination_end_to_explicit_safe_guiding_hands_over_at_once(rig):
  stock_turn(rig.cs, info=2, distance=300.)
  rig.step(rig.app.message('destination', turn=(LEFT_TURN, 200)))
  result = rig.step(rig.app.message('safe'))  # SafeGuiding marker, routePresent False
  assert result.vehicleNaviAtcActive and result.xTurnInfo == 2
  assert rig.serv.carrot_navi_mode == CARROT_NAVI_MODE_SAFE


def test_safe_guiding_tbt_never_drives_atc(rig):
  stock_turn(rig.cs, info=2, distance=300.)  # stock: right
  result = rig.step(rig.app.message('safe', turn=(LEFT_TURN, 120)))  # a TBT item sent in SafeGuiding
  assert result.vehicleNaviAtcActive and result.xTurnInfo == 2
  stock_turn(rig.cs, info=0, distance=0.)
  result = rig.step(rig.app.message('safe', turn=(LEFT_TURN, 115)))
  assert result.xTurnInfo == -1 and result.atcType == 'none'


# ───────────────────── §9 transitions ─────────────────────

def test_safe_to_destination_drops_the_stock_item_in_the_same_frame(rig):
  stock_turn(rig.cs, info=2, distance=300.)
  assert rig.step(rig.app.message('safe')).xTurnInfo == 2
  result = rig.step(rig.app.message('destination', turn=(LEFT_TURN, 250)), move=1.)
  assert not result.vehicleNaviAtcActive
  assert (result.xTurnInfo, result.xDistToTurn) == (1, 249)
  # Before its first TBT item, destination guidance already owns turns: no stock item either.
  rig2_result = rig.step(rig.app.message('destination'))
  assert rig2_result.xTurnInfo == -1 and not rig2_result.vehicleNaviAtcActive


def test_stock_reroute_removes_the_old_item(rig):
  stock_turn(rig.cs, info=2, distance=300.)
  assert rig.step(rig.app.message('safe')).xTurnInfo == 2
  stock_turn(rig.cs, info=0, distance=0.)  # reroute: the selected route item disappears
  result = rig.step(rig.app.message('safe'))
  assert result.xTurnInfo == -1 and not result.vehicleNaviAtcActive
  stock_turn(rig.cs, info=1, distance=500.)  # the new route's first turn
  result = rig.step(rig.app.message('safe'))
  assert (result.xTurnInfo, result.xDistToTurn) == (1, 500)


def test_carrot_disconnect_and_reconnect_carry_no_stale_turn(rig):
  stock_turn(rig.cs, info=2, distance=300.)
  rig.step(rig.app.message('destination', turn=(LEFT_TURN, 200)))
  for _ in range(int(GAP_S / DT)):
    result = rig.step(carrot=False)
    assert result.xTurnInfo == -1 and not result.vehicleNaviAtcActive
  result = rig.step(rig.app.message('destination', turn=(LEFT_TURN, 170)))
  assert (result.xTurnInfo, result.xDistToTurn) == (1, 170)
  # A disconnect longer than the hold: "not connected + stock destination" -> stock navigation.
  for _ in range(int((HOLD_S + 1.) / DT)):
    result = rig.step(carrot=False)
  assert result.vehicleNaviAtcActive and result.xTurnInfo == 2
  assert rig.serv.carrot_navi_mode == CARROT_NAVI_MODE_DISCONNECTED


# ───────────────────── existing enable and safety policies ─────────────────────

def test_atc_disabled_keeps_the_existing_disabled_policy_in_safe_guiding(rig):
  rig.drive.params.bools = {'VehicleNaviRouteDrive': True, 'AutoTurnControlEnabled': False}
  stock_turn(rig.cs, info=2, distance=100.)
  result = rig.step(rig.app.message('safe'))
  assert result.atcType == 'none' and result.desiredSpeed >= 200
  assert rig.events[-1]['vnavi_block'] == 'atc_off'


def test_route_drive_off_keeps_stock_atc_off_and_is_logged(rig):
  rig.drive.params.bools = {}
  stock_turn(rig.cs, info=2, distance=100.)
  result = rig.step(rig.app.message('safe'))
  assert not result.vehicleNaviAtcActive and result.xTurnInfo == -1
  assert rig.events[-1]['vnavi_block'] == 'route_drive_off' and rig.events[-1]['vnavi_route'] is True


@pytest.mark.parametrize('blindspot', (True, False))
def test_bsd_blocks_a_safe_guiding_stock_atc_request(monkeypatch, rig, blindspot):
  """carrotMan from stock ATC in SafeGuiding goes through the unchanged DesireHelper BSD gate.

  Without a blindspot the same request does start (positive control), so the blocked case is not vacuous.
  The request is brought to preLaneChange on the BSD suite's 'new_lane' path (the next lane opens up).
  """
  from openpilot.selfdrive.controls.tests import test_atc_bsd_safety as bsd
  stock_turn(rig.cs, info=2, distance=200.)
  published = rig.step(rig.app.message('safe'))
  assert published.vehicleNaviAtcActive and published.atcType == 'atc right'
  lane = bsd.Rig('right', monkeypatch)
  lane.route(published.xTurnInfo, published.xDistToTurn)
  if blindspot:
    lane.blindspot()
  bsd.pending(lane, 'new_lane')  # sets the same "atc right" carrotMan.atcType
  assert lane.carrot.atcType == published.atcType
  seen = lane.run(2.)
  assert bool(seen & set(bsd.EXECUTING)) is not blindspot


# ───────────────────── §12 debug log ─────────────────────

def test_owner_log_is_written_on_state_changes_only(rig):
  stock_turn(rig.cs, info=2, distance=300.)
  for _ in range(200):
    rig.step(rig.app.message('safe'), move=0.5)
  assert len(rig.events) == 1
  event = rig.events[0]
  for field in ('carrot_mode', 'atc_source', 'vnavi_block', 'vnavi_route', 'vnavi_turn', 'vnavi_dist_m',
                'traffic_valid', 'traffic_reason', 'traffic_age_s', 'safe_bar', 'changed'):
    assert field in event
  assert (event['carrot_mode'], event['atc_source'], event['vnavi_route'], event['safe_bar']) == \
         (CARROT_NAVI_MODE_SAFE, 'vehicle_navi', True, True)
  rig.step(rig.app.message('destination', turn=(LEFT_TURN, 200)))
  assert rig.events[-1]['atc_source'] == 'carrot_navi' and 'carrot_mode' in rig.events[-1]['changed'].split(',')
  assert rig.events[-1]['vnavi_block'] == 'carrot_navi'


def test_owner_log_reports_safe_congestion_loss_within_its_check_period(rig):
  """Congestion validity is re-read every NAVI_OWNER_TRAFFIC_PERIOD_S (CPU), so a loss is logged within it."""
  stock_turn(rig.cs, info=2, distance=300.)
  rig.step(rig.app.message('safe'))
  assert rig.events[-1]['safe_bar'] and rig.events[-1]['traffic_valid']
  count = len(rig.events)
  frames = 0
  while len(rig.events) == count:
    rig.step(rig.app.message('safe', route=False))
    frames += 1
    assert frames * DT <= carrot_serv.NAVI_OWNER_TRAFFIC_PERIOD_S + DT
  event = rig.events[-1]
  assert not event['safe_bar'] and not event['traffic_valid'] and event['traffic_reason'] != ''
  assert event['vnavi_atc'] and event['atc_source'] == 'vehicle_navi'  # stock ATC unaffected
  assert set(event['changed'].split(',')) == {'safe_bar', 'traffic_reason', 'traffic_valid'}


# ───────────────────── §5-1 mode classification ─────────────────────

@pytest.mark.parametrize(('status', 'safe', 'expected'), [
  # (present, guidanceActive, offRoute, routePresent, mode) as seen in real APK logs
  ((True, True, False, True, 'guidance'), False, CARROT_NAVI_MODE_GUIDANCE),
  ((True, True, True, True, 'guidance'), False, CARROT_NAVI_MODE_REROUTING),
  ((True, True, False, False, 'guidance'), True, CARROT_NAVI_MODE_SAFE),
  ((True, True, False, False, 'guidance'), False, CARROT_NAVI_MODE_SAFE),
  ((True, True, True, False, 'guidance'), False, CARROT_NAVI_MODE_SAFE),
  ((True, True, True, False, 'connected'), False, CARROT_NAVI_MODE_SAFE),
  ((True, False, False, False, 'safe_driving'), False, CARROT_NAVI_MODE_SAFE),
  ((True, True, False, True, 'guidance'), True, CARROT_NAVI_MODE_SAFE),  # an explicit marker is never a destination
  ((False, True, False, True, 'guidance'), False, CARROT_NAVI_MODE_UNKNOWN),
])
def test_mode_classification(status, safe, expected):
  present, active, off, route_present, mode = status
  assert classify_carrot_navi_mode(present, active, off, route_present, safe, mode) == expected


def test_parse_keeps_safe_guiding_geometry_but_no_turn_guidance(rig):
  message = rig.app.message('safe', turn=(LEFT_TURN, 100))
  navi = parse_carrot_navi_control(message, now_s=rig.drive.clock.now)
  assert navi.mode == CARROT_NAVI_MODE_SAFE and navi.safe_guidance_ahead and not navi.route_present
  assert navi.route.present  # unchanged route-item gate (route source geometry)
  assert not navi.current.present and not navi.next.present
  destination = parse_carrot_navi_control(rig.app.message('destination', turn=(LEFT_TURN, 100)),
                                          now_s=rig.drive.clock.now)
  assert destination.mode == CARROT_NAVI_MODE_GUIDANCE and destination.current.present
