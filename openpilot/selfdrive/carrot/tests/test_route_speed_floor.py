"""The "route" slowdown never goes below 20 km/h (owner decision); the camera's curve speed (VTRUN) keeps its setting."""
import pytest

from openpilot.selfdrive.carrot.route_speed import ROUTE_MIN_SPEED_KPH, route_speed_floor
from openpilot.selfdrive.carrot.tests.test_vehicle_navi_atc import VehicleNaviParams, make_drive


@pytest.mark.parametrize(('setting', 'floor'), [(10, 20.), (15, 20.), (20, 20.), (30, 30.), (45, 45.)])
def test_the_floor_is_the_setting_but_at_least_20(setting, floor):
  assert ROUTE_MIN_SPEED_KPH == 20.
  assert route_speed_floor(setting) == floor


def drive_with(monkeypatch, setting, **ints):
  drive = make_drive(monkeypatch)
  drive.params.bools = {}
  drive.params.ints = {'VehicleNaviRouteCurveTime': 2, **ints}
  original = VehicleNaviParams.get
  monkeypatch.setattr(VehicleNaviParams, 'get', lambda self, key, **kw: str(setting).encode()
                      if key == 'AutoCurveSpeedLowerLimit' else original(self, key, **kw))
  drive.cs.vEgo = drive.cs.vEgoCluster = 40 / 3.6
  drive.cs.vCruiseCluster = 60.
  drive.cs.navDataValid = True
  drive.cs.navLinkClass = 5
  return drive


def update(drive, vturn_kph=250., route_kph=300.):
  """drive.update() with the speeds carrot_man passes in."""
  update_navi = drive.serv.update_navi
  drive.serv.update_navi = lambda ip, sm, pm, _vturn, coords, dists, _route, gps, **kw: update_navi(
    ip, sm, pm, vturn_kph, coords, dists, route_kph, gps, **kw)
  try:
    return drive.update()
  finally:
    del drive.serv.update_navi


@pytest.mark.parametrize(('setting', 'expected'), [(10, 20.), (15, 20.), (30, 30.)])
@pytest.mark.parametrize('radius', [6., -12.])
def test_stock_route_curve(monkeypatch, setting, expected, radius):
  drive = drive_with(monkeypatch, setting, VehicleNaviRouteCurve=3)
  drive.cs.vehicleNaviCurveValid = True
  drive.cs.vehicleNaviCurveDistances, drive.cs.vehicleNaviCurveRadii = [-1.], [radius]
  result = update(drive)
  assert result.desiredSource == 'route' and result.desiredSpeed == expected
  assert drive.serv.vehicle_navi_curve.target == expected


@pytest.mark.parametrize(('setting', 'expected'), [(10, 20.), (15, 20.), (30, 30.)])
def test_carrot_navi_route_turn(monkeypatch, setting, expected):
  drive = drive_with(monkeypatch, setting, TurnSpeedControlMode=3)
  result = update(drive, route_kph=8.)
  assert result.desiredSource == 'route' and result.desiredSpeed == expected
  assert update(drive, route_kph=33.).desiredSpeed == 33.


@pytest.mark.parametrize(('setting', 'expected'), [(10, 12.), (15, 15.), (30, 30.)])
def test_camera_curve_speed_keeps_its_own_setting(monkeypatch, setting, expected):
  drive = drive_with(monkeypatch, setting, TurnSpeedControlMode=1)
  result = update(drive, vturn_kph=12.)
  assert result.desiredSource == 'VTRUN' and result.desiredSpeed == expected
