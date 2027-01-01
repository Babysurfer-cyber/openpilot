"""A bump of the stock navigation next to a camera, a section or nothing: who names the slowdown, what is published."""

import pytest

from openpilot.selfdrive.carrot import carrot_serv
from openpilot.selfdrive.carrot.tests.test_carrot_navi_atc import navi_drive, navigation_message  # noqa: F401


@pytest.fixture
def bump_drive(navi_drive, monkeypatch, tmp_path):  # noqa: F811
  params = navi_drive.serv.params
  get_int, get_bool = params.get_int, params.get_bool
  monkeypatch.setattr(params, 'get_int', lambda key: 2 if key == 'AutoNaviSpeedCtrlMode' else get_int(key))
  monkeypatch.setattr(params, 'get_bool', lambda key: key == 'VehicleNaviCanControl' or get_bool(key))
  monkeypatch.setattr(carrot_serv, 'STOCK_BUMP_FILE', str(tmp_path / 'bump'))
  navi_drive.now = 100.

  def update(*, bump=None, camera=None, section=None, stock_camera=None, kph=54.):
    """Distances in m; bump '' is the file while carstate rewrites it, None leaves it as it is."""
    if bump is not None:
      (tmp_path / 'bump').write_text(str(bump))
    message = navigation_message(sdi=camera is not None)
    message.guidanceCurrent.meta.present = False
    if camera is not None:
      message.speed.sdiDistanceM, message.speed.sdiSpeedLimitKph = camera, 50
    if section is not None:
      message.speed.sectionPresent = message.speed.sectionActive = True
      message.speed.sectionSpeedLimitKph, message.speed.sectionRemainingDistanceM = 50, section
    cs = navi_drive.sm.data['carState']
    cs.vEgo = cs.vEgoCluster = kph / 3.6
    cs.speedLimit, cs.speedLimitDistance = (50, stock_camera) if stock_camera else (0, 0)
    navi_drive.now += 0.05
    return navi_drive.update(navi_drive.now, message=message)

  navi_drive.step = update
  return navi_drive


def event(result):
  return result.xSpdType, result.xSpdLimit, result.xSpdDist


def test_a_camera_before_the_bump_names_its_own_slowdown_and_stays_published(bump_drive):
  # As in a logged drive: 129 m before the camera the stock navigation announced a bump 2 km ahead.
  before = bump_drive.step(camera=129, bump=0.0)
  assert (before.desiredSource, event(before)) == ('CAM', (1, 50, 129))
  after = bump_drive.step(camera=129, bump=1996.0)
  assert (after.desiredSource, after.desiredSpeed) == ('CAM', before.desiredSpeed)
  assert (event(after), after.activeCarrot) == (event(before), before.activeCarrot)


def test_the_bump_follows_once_the_camera_is_passed(bump_drive):
  assert event(bump_drive.step(camera=5, bump=400.0))[0] == 1
  passed = bump_drive.step(bump=390.0)
  assert (event(passed), passed.activeCarrot) == ((22, 30, 390 - 63), 5)  # 30 m + 2.2 s at 15 m/s


def test_a_bump_before_the_camera_is_published(bump_drive):
  result = bump_drive.step(camera=300, bump=90.0)
  assert (result.desiredSource, event(result)) == ('bump', (22, 30, 27))
  assert bump_drive.step(camera=300, bump=310.0).xSpdType == 1


def test_a_camera_slowdown_keeps_its_name_while_a_nearer_bump_is_published(bump_drive, monkeypatch):
  # A bump target above the camera's: the bump comes first but the camera decides the speed.
  get_int = bump_drive.serv.params.get_int
  monkeypatch.setattr(bump_drive.serv.params, 'get_int', lambda key: 60 if key == 'AutoNaviSpeedBumpSpeed' else get_int(key))
  result = bump_drive.step(camera=60, bump=40.0)
  assert (result.desiredSource, event(result)) == ('CAM', (22, 60, 0))
  assert result.desiredSpeed < 60


@pytest.mark.parametrize('bump', [1500.0, 40.0])
def test_a_section_stays_published_and_only_the_bump_slowdown_is_named_bump(bump_drive, bump):
  result = bump_drive.step(section=3000, bump=bump)
  assert event(result) == (4, 50, 3000)
  assert (result.desiredSource, result.desiredSpeed) == (('bump', 30) if bump < 100 else ('section', 50))


def test_a_stock_camera_before_the_bump_stays_the_hda_event(bump_drive):
  # cruise.py takes its camera snapshot from HDA with xSpdType 1 only.
  before = bump_drive.step(stock_camera=150, bump=0.0)
  assert (before.desiredSource, event(before)) == ('HDA', (1, 50, 150))
  after = bump_drive.step(stock_camera=150, bump=1900.0)
  assert (after.desiredSource, after.desiredSpeed, event(after)) == (before.desiredSource, before.desiredSpeed, event(before))


def test_a_read_during_the_rewrite_keeps_the_bump(bump_drive):
  first = bump_drive.step(bump=70.0)
  assert (first.desiredSource, first.desiredSpeed) == ('bump', 30)
  rewriting = bump_drive.step(bump='')
  assert (rewriting.desiredSource, rewriting.desiredSpeed, rewriting.xSpdType) == ('bump', 30, 22)
  again = bump_drive.step(bump=68.0)
  assert (again.desiredSource, again.desiredSpeed) == ('bump', 30)


def test_an_empty_missing_or_broken_file_is_no_bump(bump_drive):
  assert bump_drive.step().xSpdType == -1  # not written yet
  assert bump_drive.step(bump=70.0).xSpdType == 22
  assert bump_drive.step(bump='').xSpdType == 22
  assert bump_drive.step(bump='').xSpdType == -1  # only one update
  assert bump_drive.step(bump=70.0).xSpdType == 22
  assert bump_drive.step(bump='x').xSpdType == -1
  assert bump_drive.step(bump='').xSpdType == -1  # no old distance comes back


def test_a_passed_bump_ends_at_once(bump_drive):
  assert bump_drive.step(bump=0.5).desiredSource == 'bump'
  assert bump_drive.step(bump=0.0).desiredSource != 'bump'
