"""ModelDecelRatio and ScarabDecel through the real carrot_serv arbitration and CarrotPlanner's cruise cap."""

import json
import re
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.cereal import car, custom, log
from openpilot.common import big_model_catalog as catalog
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


def steering_model(monkeypatch, tmp_path, key):
  """The model this boot steers with, as launch froze it (big_model_catalog.freeze_boot)."""
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  catalog.atomic_json(tmp_path / 'boot-selection.json', {'boot': catalog.boot_id(), 'internal': key})


def scarab_drive(monkeypatch, mode, *, ratio=100, model=0., scarab=-2., should_stop=False, age=0.2, **kwargs):
  """The steering model and Scarab next to it (scarabd.py) ask for their own acceleration."""
  drive = model_drive(monkeypatch, ratio, accel=model, **kwargs)
  if mode is not None:
    drive.params.ints['ScarabDecel'] = mode
  drive.scarab, drive.scarab_stop, drive.scarab_age = scarab, should_stop, age
  drive.sm.valid['scarabDecel'] = drive.sm.alive['scarabDecel'] = True
  model_update = drive.model_update

  def both_update():
    eof = drive.clock.now + 0.05 - drive.scarab_age
    drive.sm.data['scarabDecel'] = custom.ScarabDecel.new_message(
      state='running', timestampEof=int(eof * 1e9), desiredAcceleration=drive.scarab, shouldStop=drive.scarab_stop)
    return model_update()

  drive.model_update = both_update
  return drive


@pytest.fixture(autouse=True)
def sc_model_steers(monkeypatch, tmp_path):
  steering_model(monkeypatch, tmp_path, catalog.SUNNYPILOT)


@pytest.mark.parametrize('mode', [None, 0, 1])
def test_scarab_changes_nothing_unless_applied(monkeypatch, mode):
  with_scarab = scarab_drive(monkeypatch, mode, scarab=-4., should_stop=True).model_update()
  without = model_drive(monkeypatch, 100, accel=0.).model_update()
  assert (with_scarab.desiredSource, with_scarab.desiredSpeed) == (without.desiredSource, without.desiredSpeed)
  assert with_scarab.desiredSource != 'MODEL'


@pytest.mark.parametrize(('model', 'scarab', 'expected'), [
  (0., -2., 42),     # only Scarab brakes: 60.7 km/h with -2 m/s^2 for 2.5 s
  (-2., 0., 42),     # only the steering model brakes
  (-1., -2., 42), (-2., -1., 42),
  (-2., 3., 42),     # Scarab can never take the steering model's deceleration back
])
def test_the_lower_of_both_models_applies(monkeypatch, model, scarab, expected):
  result = scarab_drive(monkeypatch, 2, model=model, scarab=scarab).model_update()
  assert (result.desiredSource, result.desiredSpeed) == ('MODEL', expected)


def test_scarab_never_accelerates(monkeypatch):
  fast = scarab_drive(monkeypatch, 2, scarab=3.).model_update()
  without = model_drive(monkeypatch, 100, accel=0.).model_update()
  assert (fast.desiredSource, fast.desiredSpeed) == (without.desiredSource, without.desiredSpeed)


def test_scarab_uses_the_model_ratio(monkeypatch):
  assert scarab_drive(monkeypatch, 2, ratio=80).model_update().desiredSpeed == 34
  assert scarab_drive(monkeypatch, 2, ratio=0).model_update().desiredSource != 'MODEL'


@pytest.mark.parametrize(('model', 'scarab', 'expected'), [
  (-4., 0., None), (-4., 3., None),   # the steering model alone no longer brakes
  (0., -2., 42), (-4., -2., 42), (3., -2., 42),
])
def test_mode_3_uses_scarab_only(monkeypatch, model, scarab, expected):
  result = scarab_drive(monkeypatch, 3, model=model, scarab=scarab).model_update()
  without = model_drive(monkeypatch, 0, accel=0.).model_update()
  expected = (without.desiredSource, without.desiredSpeed) if expected is None else ('MODEL', expected)
  assert (result.desiredSource, result.desiredSpeed) == expected


def test_mode_3_has_no_fallback_and_uses_the_ratio(monkeypatch):
  assert scarab_drive(monkeypatch, 3, ratio=80).model_update().desiredSpeed == 34
  assert scarab_drive(monkeypatch, 3, ratio=0, model=-4.).model_update().desiredSource != 'MODEL'
  drive = scarab_drive(monkeypatch, 3, model=-4.)
  drive.sm.valid['scarabDecel'] = False
  assert drive.model_update().desiredSource != 'MODEL'


def test_mode_3_starts_again_when_scarab_wants_to(monkeypatch):
  drive = scarab_drive(monkeypatch, 3, model=-.03, scarab=-.03, should_stop=True, speed_kph=0.)
  drive.should_stop = True   # the steering model still reports the stop
  assert drive.model_update().desiredSpeed == 0
  drive.scarab, drive.scarab_stop = .5, False
  assert drive.model_update().desiredSource != 'MODEL'


def test_switching_between_2_and_3_applies_and_releases_the_steering_model(monkeypatch):
  drive = scarab_drive(monkeypatch, 2, model=-2., scarab=0.)
  assert drive.model_update().desiredSource == 'MODEL'
  drive.params.ints['ScarabDecel'] = 3
  assert drive.model_update().desiredSource != 'MODEL'
  drive.params.ints['ScarabDecel'] = 2
  assert drive.model_update().desiredSource == 'MODEL'


def test_mode_3_keeps_scarab_as_the_steering_model(monkeypatch, tmp_path):
  # scarabd does not run then (process_config.scarab_decel); modelV2 is Scarab's own request.
  steering_model(monkeypatch, tmp_path, 'scarab')
  drive = scarab_drive(monkeypatch, 3, model=-2.)
  drive.sm.valid['scarabDecel'] = drive.sm.alive['scarabDecel'] = False
  assert (drive.model_update().desiredSource, drive.model_update().desiredSpeed) == ('MODEL', 42)


def stopped_by_scarab(monkeypatch, mode, speed_kph=0.):
  drive = scarab_drive(monkeypatch, mode, scarab=-.03, should_stop=True, speed_kph=speed_kph)
  assert (drive.model_update().desiredSource, drive.model_update().desiredSpeed) == ('MODEL', 0)
  drive.sm.valid['scarabDecel'] = False   # Scarab pauses: hot, or the steering model runs late
  return drive


@pytest.mark.parametrize('mode', [2, 3])
def test_a_stop_stays_when_scarab_pauses(monkeypatch, mode):
  drive = stopped_by_scarab(monkeypatch, mode)
  for _ in range(100):
    assert (drive.model_update().desiredSource, drive.model_update().desiredSpeed) == ('MODEL', 0)
  drive.sm.valid['scarabDecel'], drive.scarab, drive.scarab_stop = True, .5, False
  assert drive.model_update().desiredSource != 'MODEL'
  drive.sm.valid['scarabDecel'] = False
  assert drive.model_update().desiredSource != 'MODEL'


@pytest.mark.parametrize('release', ['gas', 'lead', 'speed', 'long', 'setting'])
def test_the_held_stop_ends_for_good(monkeypatch, release):
  drive = stopped_by_scarab(monkeypatch, 3, speed_kph=5.)
  assert drive.model_update().desiredSpeed == 0
  lead = drive.sm.data['radarState'].leadOne

  def apply(on):
    if release == 'gas':
      drive.cs.gasPressed = on
    elif release == 'lead':
      lead.status = on
    elif release == 'speed':
      drive.cs.vEgo = (12. if on else 5.) / 3.6
    elif release == 'long':
      drive.sm.data['carControl'].longActive = not on
    else:
      drive.params.ints['ScarabDecel'] = 1 if on else 3

  apply(True)
  assert drive.model_update().desiredSource != 'MODEL'
  apply(False)
  assert drive.model_update().desiredSource != 'MODEL'


def test_a_pause_while_moving_is_no_stop(monkeypatch):
  drive = scarab_drive(monkeypatch, 3, scarab=-3., should_stop=True, speed_kph=30.)
  assert drive.model_update().desiredSource == 'MODEL'
  drive.sm.valid['scarabDecel'] = False
  assert drive.model_update().desiredSource != 'MODEL'


def test_the_steering_models_stop_is_never_held(monkeypatch):
  drive = model_drive(monkeypatch, 100, accel=-.03, speed_kph=0., should_stop=True)
  assert drive.model_update().desiredSpeed == 0
  drive.sm.valid['modelV2'] = False
  assert drive.model_update().desiredSource != 'MODEL'


def test_old_or_invalid_scarab_answers_release_at_once(monkeypatch):
  drive = scarab_drive(monkeypatch, 2)
  assert drive.model_update().desiredSource == 'MODEL'
  drive.scarab_age = 0.55                       # one pass was lost
  assert drive.model_update().desiredSource == 'MODEL'
  drive.scarab_age = 0.65
  assert drive.model_update().desiredSource != 'MODEL'
  drive.scarab_age = 0.2
  for checks in (drive.sm.valid, drive.sm.alive):   # paused, stopped or crashed
    checks['scarabDecel'] = False
    assert drive.model_update().desiredSource != 'MODEL'
    checks['scarabDecel'] = True
    assert drive.model_update().desiredSource == 'MODEL'
  drive.scarab = float('nan')
  assert drive.model_update().desiredSource != 'MODEL'


def test_scarab_needs_openpilots_speed_control_and_stops_without_a_lead(monkeypatch):
  drive = scarab_drive(monkeypatch, 2, should_stop=True, speed_kph=8.)
  assert drive.model_update().desiredSpeed == 0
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


def test_scarab_setting_is_registered_and_off_by_default():
  settings = json.loads((SELFDRIVE / 'carrot_settings.json').read_text(encoding='utf-8'))
  [item] = [p for p in settings['params'] if p['name'] == 'ScarabDecel']
  assert (item['group'], item['min'], item['max'], item['default'], item['unit']) == ('wip', 0, 3, 0, 1)
  [wip] = [category for category in settings['menu'] if category['id'] == 'WIP']
  assert sum(group['params'].count('ScarabDecel') for group in wip['groups']) == 1
  registered = (SELFDRIVE.parent / 'common/params_keys.h').read_text(encoding='utf-8')
  assert re.search(r'\{"ScarabDecel", \{PERSISTENT, INT, "0"\}\}', registered)
