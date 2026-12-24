"""ModelDecelRatio through the real carrot_serv arbitration and CarrotPlanner's cruise cap."""

import json
import re
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.carrot import carrot_functions
from openpilot.selfdrive.carrot.tests.test_vehicle_navi_atc import VehicleNaviParams, make_drive

SELFDRIVE = Path(__file__).resolve().parents[2]


def model_drive(monkeypatch, ratio, *, accel=-2., speed_kph=60.7, should_stop=False):
  drive = make_drive(monkeypatch)
  drive.params.bools = {}
  drive.params.ints = {} if ratio is None else {'ModelDecelRatio': ratio}
  if ratio is None:
    drive.params.unknown = {'ModelDecelRatio'}
  drive.cs.vEgo = drive.cs.vEgoCluster = speed_kph / 3.6
  drive.cs.vCruiseCluster = 110.
  drive.sm.data['carControl'] = car.CarControl.new_message(enabled=True, longActive=True)
  drive.sm.data['radarState'] = log.RadarState.new_message()
  drive.accel, drive.should_stop, drive.age = accel, should_stop, 0.1

  update = drive.update

  def model_update():
    # update() advances the clock by 0.05 s; the frame is drive.age old when the arbitration runs.
    now = drive.clock.now + 0.05
    drive.sm.data['modelV2'] = log.ModelDataV2.new_message(
      timestampEof=int((now - drive.age) * 1e9), meta={'modelTurnSpeed': 250.},
      action={'desiredAcceleration': drive.accel, 'shouldStop': drive.should_stop})
    drive.sm.recv_time['modelV2'] = now - drive.age / 2
    return update()

  drive.model_update = model_update
  return drive


@pytest.mark.parametrize(('ratio', 'expected'), [(100, 42), (80, 34), (120, 51)])
def test_model_deceleration_becomes_the_model_source(monkeypatch, ratio, expected):
  # 60.7 km/h with -2 m/s^2 for 2.5 s -> 42.7 km/h, then the ratio.
  result = model_drive(monkeypatch, ratio).model_update()
  assert (result.desiredSource, result.desiredSpeed) == ('MODEL', expected)


@pytest.mark.parametrize('ratio', [None, 0])
def test_off_by_default_changes_nothing(monkeypatch, ratio):
  braking = model_drive(monkeypatch, ratio, accel=-4.).model_update()
  coasting = model_drive(monkeypatch, ratio, accel=0.).model_update()
  assert braking.desiredSource != 'MODEL'
  assert (braking.desiredSource, braking.desiredSpeed) == (coasting.desiredSource, coasting.desiredSpeed)


@pytest.mark.parametrize('mode', [3, 5])
def test_every_driving_mode_uses_it(monkeypatch, mode):
  drive = model_drive(monkeypatch, 100)
  drive.params.ints['MyDrivingMode'] = mode
  assert drive.model_update().desiredSource == 'MODEL'


def test_a_lower_source_keeps_priority(monkeypatch):
  drive = model_drive(monkeypatch, 100)
  drive.cs.vehicleNaviCurveValid = True
  drive.cs.vehicleNaviCurveDistances, drive.cs.vehicleNaviCurveRadii = [-1.], [50.]
  drive.cs.navDataValid, drive.cs.navLinkClass = True, 1
  drive.params.ints['VehicleNaviRouteCurve'] = 2
  monkeypatch.setattr(VehicleNaviParams, 'get_float',
                      lambda self, key: 100. if key == 'MapTurnSpeedFactor' else float(self.get_int(key)))
  result = drive.model_update()
  assert result.desiredSource == 'route' and result.desiredSpeed < 42


def test_stale_or_invalid_input_releases_at_once(monkeypatch):
  drive = model_drive(monkeypatch, 100)
  assert drive.model_update().desiredSource == 'MODEL'
  drive.age = 0.3
  assert drive.model_update().desiredSource != 'MODEL'
  drive.age = 0.1
  assert drive.model_update().desiredSource == 'MODEL'
  for service in ('carState', 'modelV2'):
    drive.sm.valid[service] = False
    assert drive.model_update().desiredSource != 'MODEL'
    drive.sm.valid[service] = True


def test_zero_speed_needs_the_models_stop_at_walking_pace(monkeypatch):
  assert model_drive(monkeypatch, 100, speed_kph=8.).model_update().desiredSpeed == 1
  assert model_drive(monkeypatch, 100, speed_kph=8., should_stop=True).model_update().desiredSpeed == 0
  assert model_drive(monkeypatch, 100, should_stop=True).model_update().desiredSpeed == 42


def test_the_cap_stays_at_zero_at_the_standstill(monkeypatch):
  drive = model_drive(monkeypatch, 100, accel=-.03, speed_kph=0., should_stop=True)
  result = drive.model_update()
  assert (result.desiredSource, result.desiredSpeed) == ('MODEL', 0)
  drive.accel, drive.should_stop = .5, False
  assert drive.model_update().desiredSource != 'MODEL'


def test_nothing_is_published_while_openpilot_does_not_control_the_speed(monkeypatch):
  # cruise.py turns the cruise on when desiredSpeed is below the current speed (AutoCruiseControl).
  drive = model_drive(monkeypatch, 100)
  drive.sm.data['carControl'].longActive = False
  assert drive.model_update().desiredSource != 'MODEL'


class PlannerMessages(dict):
  def __init__(self, source, *, recv_time=100., valid=True):
    super().__init__(
      carrotMan=SimpleNamespace(desiredSource=source, desiredSpeed=49, trafficState=0, atcType='none',
                                activeCarrot=0, xDistToTurn=0),
      carState=SimpleNamespace(leftBlinker=False))
    self.alive, self.valid, self.recv_time = {'carrotMan': True}, {'carrotMan': valid}, {'carrotMan': recv_time}


@pytest.mark.parametrize(('source', 'recv_time', 'valid', 'expected'), [
  ('MODEL', 100., True, 49), ('MODEL', 99.7, True, 80), ('MODEL', 100., False, 80),
  ('MODEL', 100.2, True, 80), ('CAM', 99., False, 49), ('VTRUN', 99., True, 49),
])
def test_planner_drops_only_a_stalled_model_cap(monkeypatch, source, recv_time, valid, expected):
  monkeypatch.setattr(carrot_functions.time, 'monotonic', lambda: 100.1)
  planner = SimpleNamespace(signal_detection_suspended=False, carrot_stay_stop=False, trafficState_carrot=0,
                            soft_hold_active=0)
  cap, _ = carrot_functions.CarrotPlanner._update_carrot_man(
    planner, PlannerMessages(source, recv_time=recv_time, valid=valid), 60., 80.)
  assert cap == expected


def test_setting_is_registered_and_off_by_default():
  settings = json.loads((SELFDRIVE / 'carrot_settings.json').read_text(encoding='utf-8'))
  [item] = [p for p in settings['params'] if p['name'] == 'ModelDecelRatio']
  assert (item['group'], item['min'], item['max'], item['default'], item['unit']) == ('wip', 0, 200, 0, 1)
  assert '100' in item['descr'] and '급감속' in item['descr']
  [wip] = [category for category in settings['menu'] if category['id'] == 'WIP']
  assert sum(group['params'].count('ModelDecelRatio') for group in wip['groups']) == 1
  registered = (SELFDRIVE.parent / 'common/params_keys.h').read_text(encoding='utf-8')
  assert re.search(r'\{"ModelDecelRatio", \{PERSISTENT, INT, "0"\}\}', registered)
