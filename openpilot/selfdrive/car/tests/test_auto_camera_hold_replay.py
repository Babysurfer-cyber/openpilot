"""The camera hold replay tool runs a drive log through the old and new cruise logic.

The synthetic drive reproduces the reported EV6 case: a 70 km/h 4A3 camera without a 4BE camera distance, the car
slowed by HDA to 68 km/h, the 4A3 limit dropping to 0 past the camera before the announcement ends, and the old code
keeping the set speed at 90.
"""
import io
import subprocess
import zipfile

import pytest
import zstandard

from openpilot.cereal import car, custom, log
from openpilot.selfdrive.debug import auto_camera_hold_replay as tool

PARAMS = {'MyDrivingMode': b'5', 'AutoNaviSpeedSafetyFactor': b'100', 'AutoNaviSpeedCtrlEnd': b'6',
          'IsMetric': b'1', 'CruiseSpeedUnit': b'10', 'CruiseSpeedUnitBasic': b'1', 'CruiseButtonLongDelay': b'50',
          'AutoEngage': b'1', 'LongitudinalPersonalityMax': b'4'}
OLD_REF = "8549f22"


def event(t_ns, which, msg):
  e = log.Event.new_message(logMonoTime=t_ns, valid=True)
  setattr(e, which, msg)
  return e


def ego_kph(t):
  if t < 10:
    return 90.
  if t < 20:
    return 90. - (t - 10) * 2.2  # HDA decelerates to 68
  return 68.


def drive(t_end=40., press_decel_at=None):
  """road 80 (set 90) -> camera 70 at 10 s (no 4BE distance) -> 4A3 0 at 28 s -> clear at 30 s -> 80 at 35 s."""
  init = log.InitData.new_message()
  entries = init.params.init('entries', len(PARAMS))
  for entry, (key, value) in zip(entries, PARAMS.items(), strict=True):
    entry.key, entry.value = key, value
  events = [event(995_000_000, 'initData', init)]
  frames = int(t_end * 100)
  for frame in range(frames):
    t = frame / 100
    t_ns = 1_000_000_000 + frame * 10_000_000
    camera = 10 <= t < 30
    limit = 70. if 10 <= t < 28 else (0. if 28 <= t < 35 else 80.)
    if frame % 5 == 0:
      events.append(event(t_ns - 4_000_000, 'longitudinalPlan', log.LongitudinalPlan.new_message(myDrivingMode=5)))
      hda_final = camera and t >= 14
      events.append(event(t_ns - 3_000_000, 'carrotMan', custom.CarrotMan.new_message(
        xSpdType=1 if camera else -1, xSpdLimit=70 if camera else 0, xSpdDist=1 if hda_final else (300 if camera else 0),
        desiredSpeed=70 if hda_final else (90 if camera else 250), desiredSource="HDA" if camera else "road")))
    events.append(event(t_ns - 2_000_000, 'carControl', car.CarControl.new_message(enabled=True, longActive=True,
                                                                                   latActive=True)))
    buttons = []
    if press_decel_at is not None and abs(t - press_decel_at) < 1e-6:
      buttons = [{'type': 'decelCruise', 'pressed': True}]
    elif press_decel_at is not None and abs(t - press_decel_at - .01) < 1e-6:
      buttons = [{'type': 'decelCruise', 'pressed': False}]
    events.append(event(t_ns, 'carState', car.CarState.new_message(
      vEgo=ego_kph(t) / 3.6, vEgoCluster=ego_kph(t) / 3.6, canValid=True, gearShifter='drive',
      cruiseState={'available': True, 'enabled': True}, vCruise=90., vCruiseCluster=90.,
      mapSource=2 if camera else 0, navDataValid=True, navSpeedLimit=limit, speedLimit=limit,
      speedLimitDataValid=True, navLinkClass=1, navSectionValid=True, navSectionActive=False,
      navCameraDistance=0., speedLimitDistance=1. if camera else 0., buttonEvents=buttons)))
  return events


def write_zip(tmp_path, events):
  path = tmp_path / 'route-rlogs.zip'
  with zipfile.ZipFile(path, 'w') as archive:
    # Two segments, stored out of order: the tool sorts them by segment number.
    half = len(events) // 2
    second = zstandard.ZstdCompressor().compress(b''.join(e.to_bytes() for e in events[half:]))
    first = zstandard.ZstdCompressor().compress(b''.join(e.to_bytes() for e in events[:half]))
    archive.writestr('route--1/rlog.zst', second)
    archive.writestr('route--0/rlog.zst', first)
  return path


def old_ref_available():
  return subprocess.run(["git", "-C", str(tool.REPO), "cat-file", "-e", f"{OLD_REF}^{{commit}}"],
                        capture_output=True).returncode == 0


def test_replay_releases_once_where_the_old_rule_had_no_4be_distance(tmp_path):
  out = io.StringIO()
  episodes, rows = tool.replay([write_zip(tmp_path, drive())], None, at=[15.], window=3., out=out)
  report = out.getvalue()
  assert len(episodes) == 1, report
  camera = episodes[0]
  assert camera.start == pytest.approx(10., abs=.02)
  assert camera.end == pytest.approx(30., abs=.02)
  # The new rule releases once, 0.3 s after the car reaches HDA's final 70 km/h (t = 19.09 s).
  (release_t, release), = camera.new_releases
  assert release_t == pytest.approx(19.09 + .3, abs=.05)
  assert (release['v_cruise_before_kph'], release['v_cruise_after_kph']) == (90., 80.)
  assert release['hda_target_kph'] == 70.
  assert release['ego_kph'] <= 70.
  assert camera.new[-1] == 80.
  # The old rule never had the 4BE camera distance it required.
  assert camera.old_blockers.most_common(1)[0][0].startswith(("navCameraDistance<=0", "no fresh HDA"))
  assert camera.old_blockers["navCameraDistance<=0 (no 4BE camera)"] == camera.frames - 1
  assert camera.old_blockers["(would pass)"] == 0
  assert camera.logged == [90.] * len(camera.logged)
  assert rows and all(abs(r['t'] - 15.) <= 3. for r in rows)
  assert "Camera 1" in report and "released: 00:19." in report


@pytest.mark.skipif(not old_ref_available(), reason=f"{OLD_REF} not in this checkout (shallow clone)")
def test_replay_reproduces_the_old_hold_and_the_new_release(tmp_path):
  out = io.StringIO()
  (camera,), _ = tool.replay([write_zip(tmp_path, drive())], OLD_REF, out=out)
  # Old: the set speed stays 90 through the camera and its 4A3 0 clearance (the reported symptom).
  assert camera.old_done is None
  assert set(camera.old) == {90.}
  assert camera.new[-1] == 80.
  assert len(camera.new_releases) == 1


def test_replay_keeps_the_drivers_speed_change(tmp_path):
  (camera,), _ = tool.replay([write_zip(tmp_path, drive(press_decel_at=12.))], None, out=io.StringIO())
  assert [name for _, name in camera.inputs] == ['decelCruise']
  assert camera.new_releases == []
  assert camera.new[-1] == 89.
  assert any(reason == "driver override" for _, reason in camera.new_reasons)
