"""Messages in, one record out, nothing toward the car."""
import json
import math
from pathlib import Path
import re

import pytest

from openpilot.cereal import car, log, messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.selfdrive.carrot.bluetooth import model as bluetooth
from openpilot.selfdrive.carrot.esa import esad, output
from openpilot.selfdrive.carrot.esa.const import CANCEL_TEXT, REASON_TEXT, STATE_TEXT, STATE_TEXT_EN, Cancel, State, Zone
from openpilot.selfdrive.carrot.esa.core import EmergencyStop
from openpilot.selfdrive.carrot.esa.output import NEUTRAL, Command, ControlGate

ROOT = Path(__file__).parents[5]
SERVICES = ('modelV2', 'carState', 'carControl', 'selfdriveState', 'liveTracks', 'carrotNavi')
X = [192.0 * (i / 32) ** 2 for i in range(33)]


class SM(dict):
  def __init__(self, now):
    super().__init__({s: getattr(messaging.new_message(s), s) for s in SERVICES})
    self.seen = dict.fromkeys(SERVICES, True)
    self.valid = dict.fromkeys(SERVICES, True)
    self.alive = dict.fromkeys(SERVICES, True)
    self.recv_time = dict.fromkeys(SERVICES, now)


def highway(now=100.0, width=2.8):
  sm = SM(now)
  cs = sm['carState']
  cs.vEgo, cs.canValid, cs.gearShifter = 25.0, True, 'drive'
  cs.navDataValid, cs.navLinkClass, cs.laneLineInfoValid, cs.rightLaneLine = True, 1, True, 11
  cs.bsdDataMonitorAvailable = cs.rightBsdStockValid = cs.rightBsdCornerValid = True
  sm['selfdriveState'].active = sm['carControl'].latActive = sm['carControl'].longActive = True
  m = sm['modelV2']
  for item, y in zip(m.init('laneLines', 4), (-5.4, -1.8, 1.8, 5.4), strict=True):
    item.x, item.y = X, [y] * 33
  for item, y in zip(m.init('roadEdges', 2), (-9.0, 1.8 + width), strict=True):
    item.x, item.y = X, [y] * 33
  m.laneLineProbs, m.laneLineStds, m.roadEdgeStds = [0.1, 0.9, 0.9, 0.05], [0.1] * 4, [0.5, 0.3]
  return sm


def observe(sm, now=100.0, **kwargs):
  values = {'setting_on': True, 'button': False, 'restarted': False, 'entering': False}
  return esad.Adapter().observe(sm, kwargs.pop('driver', esad.DriverInput()), now=now, **{**values, **kwargs})


def test_healthy_highway_is_read_as_such():
  o = observe(highway())
  assert o.op_active and o.lat_active and o.long_active and o.drive and o.can_ok and o.camera_ok and o.bsd_ok and o.corner_ok and o.radar_ok
  assert o.road.edge[0] - o.road.right_line[0] == pytest.approx(2.8) and o.line_type == 11 and o.nav_valid
  assert not o.verified_clear, "no EV6 sensor proves that people or debris are absent"


@pytest.mark.parametrize("service,fields", [
  ('modelV2', ('camera_ok',)), ('carState', ('can_ok', 'nav_valid', 'bsd_ok', 'corner_ok')), ('carControl', ('lat_active', 'long_active')),
  ('selfdriveState', ('op_active',)), ('liveTracks', ('radar_ok',))])
@pytest.mark.parametrize("how", ['stale', 'invalid', 'never'])
def test_a_missing_message_never_reads_as_healthy(service, fields, how):
  sm = highway()
  if how == 'stale':
    sm.recv_time[service] = 99.0
  else:
    getattr(sm, 'valid' if how == 'invalid' else 'seen')[service] = False
  o = observe(sm)
  assert not any(getattr(o, f) for f in fields)
  assert service != 'modelV2' or not o.road.valid


def test_sensor_health_flags():
  for field, flag in (('bsdDataMonitorAvailable', 'bsd_ok'), ('rightBsdStockValid', 'bsd_ok'), ('rightBsdCornerValid', 'corner_ok')):
    sm = highway()
    setattr(sm['carState'], field, False)
    assert not getattr(observe(sm), flag)
  sm = highway()
  sm['liveTracks'].errors.radarFault = True
  assert not observe(sm).radar_ok
  sm = highway()
  sm['carState'].laneLineInfoValid = False
  assert observe(sm).line_type == -1


def test_broken_model_output_is_unknown():
  sm = highway()
  sm['modelV2'].roadEdges[1].y = [math.nan] * 33
  assert not observe(sm).road.valid
  sm = highway()
  sm['modelV2'].init('laneLines', 0)
  o = observe(sm)
  assert not o.road.valid and math.isnan(o.outer_line)


def test_short_pedal_tap_between_two_model_frames_counts():
  driver = esad.DriverInput()
  cs = car.CarState.new_message(brakePressed=True)
  driver.add(cs)
  assert observe(highway(), driver=driver).brake
  assert not observe(highway(), driver=driver).brake
  cs = car.CarState.new_message()
  event = cs.init('buttonEvents', 1)[0]
  event.type, event.pressed = 'cancel', True
  driver.add(cs)
  assert observe(highway(), driver=driver).cancel_button


def test_radar_track_is_turned_to_the_right_side():
  sm = highway()
  point = sm['liveTracks'].init('points', 1)[0]
  point.dRel, point.yRel, point.vRel = 40.0, -3.2, -25.0
  track = observe(sm).tracks[0]
  assert (track.x, track.y, track.v) == (40.0, pytest.approx(3.2), pytest.approx(0.0))


def test_traffic_events():
  sm = highway(now=100.0)
  events = sm['carrotNavi'].trafficEvents
  events.valid, events.meta.receivedMonoTimeNanos = True, int(99e9)
  items = events.init('events', 3)
  for item, (category, distance) in zip(items, ((3, 200), (1, 900), (2, 1400)), strict=True):
    item.category, item.distanceM = category, distance
  assert observe(sm).traffic_event == 900
  events.meta.receivedMonoTimeNanos = int(80e9)
  assert observe(sm).traffic_event == math.inf


def test_outer_line_is_followed_while_the_car_crosses_it():
  sm, outer = highway(), esad.OuterLine()
  m = sm['modelV2']
  assert outer.update(m, False) == pytest.approx(1.8)
  for line in (1.3, 0.8, 0.3, -0.2, -0.7, -1.2):             # past the line the model calls it the left ego line
    index = 2 if line >= 0 else 1
    m.laneLines[index].y = [line] * 33
    m.laneLines[3 - index].y = [line + (3.0 if index == 1 else -3.6)] * 33
    assert outer.update(m, True) == pytest.approx(line)


def test_record_round_trip():
  adapter, core, sm = esad.Adapter(), EmergencyStop(), highway(now=0.0)
  now = 0.0
  for i in range(1000):
    now = i * 0.05
    for service in SERVICES:
      sm.recv_time[service] = now
    o = adapter.observe(sm, esad.DriverInput(), now=now, setting_on=True, button=i == 900, restarted=False, entering=False)
    d = core.update(o, now)
  msg = messaging.new_message('emergencyStopAssist')
  esad.fill(msg.emergencyStopAssist, o, d, core, button='1', connected=True, rear_distance=12.0)
  r = messaging.log_from_bytes(msg.to_bytes()).emergencyStopAssist
  assert str(r.state) == 'hold' and r.reason == 'obstacleUnverified' and r.candidate and not r.obstacleVerified
  assert r.requestButton == '1' and r.requestTime == pytest.approx(45.0) and r.highway and r.frwinfo == 0
  assert r.requested.rightBlinker and r.requested.suspendAtc and r.controlBlocked and not r.controlEnabled
  applied = r.applied
  assert not (applied.rightBlinker or applied.laneChangeRight or applied.stopRequest or applied.stopHold or applied.suspendAtc or
              applied.suspendOvertake or applied.suspendAutoSpeed)
  assert math.isnan(applied.targetSpeed) and math.isnan(applied.lateralOffset)
  assert len(r.rightLineY) == len(r.roadEdgeY) == 11 and r.shoulderWidth == pytest.approx(2.8)


def test_enums_match_the_message():
  schema = messaging.new_message('emergencyStopAssist').emergencyStopAssist.schema.fields
  for field, enum in (('state', State), ('zone', Zone), ('cancelCause', Cancel)):
    assert schema[field].schema.enumerants == {e.name: e.value for e in enum}


def test_every_state_and_reason_has_a_text():
  assert set(STATE_TEXT) == set(STATE_TEXT_EN) == set(State) - {State.off}
  assert set(CANCEL_TEXT) == set(Cancel) - {Cancel.none}
  source = ''.join((ROOT / 'openpilot/selfdrive/carrot/esa' / f).read_text() for f in ('core.py', 'zones.py', 'shoulder.py'))
  for reason in re.findall(r"(?:append\(|return |reason = |_end\(State\.\w+, now, |else )'([a-zA-Z]+)'", source):
    assert reason in REASON_TEXT, reason


# ── real output stays closed ──

def test_the_gate_is_a_closed_source_constant():
  assert output.CONTROL_OUTPUT_ENABLED is False
  gate = ControlGate()
  assert gate.apply(Command(right_blinker=True, stop_request=True, target_speed=5.0)) == NEUTRAL and gate.blocked
  assert gate.apply(NEUTRAL) == NEUTRAL and not gate.blocked


def test_nothing_that_drives_reads_esa():
  allowed = {'openpilot/cereal', 'openpilot/selfdrive/carrot/esa', 'openpilot/selfdrive/ui'}
  readers = set()
  for folder in ('openpilot/cereal', 'openpilot/selfdrive', 'openpilot/system', 'openpilot/common', 'opendbc_repo/opendbc/car', 'panda'):
    for path in (ROOT / folder).rglob('*'):
      if path.suffix in ('.py', '.cc', '.h', '.c', '.capnp') and 'node_modules' not in path.parts and '.cheddar-runtime' not in path.parts:
        if 'emergencyStopAssist' in path.read_text(errors='ignore'):
          name = str(path.relative_to(ROOT))
          if not any(name.startswith(a + '/') for a in allowed):
            readers.add(name)
  assert not readers
  source = (ROOT / 'openpilot/selfdrive/carrot/esa/esad.py').read_text()
  assert "PubMaster(['emergencyStopAssist'])" in source and 'sendcan' not in source


def test_setting_process_and_log():
  settings = {p['name']: p for p in json.loads((ROOT / 'openpilot/selfdrive/carrot_settings.json').read_text())['params']}
  assert settings['EmergencyStopAssist']['default'] == 0 and settings['EmergencyStopAssist']['control'] == 'toggle'
  assert '{"EmergencyStopAssist", {PERSISTENT, BOOL, "0"}}' in (ROOT / 'openpilot/common/params_keys.h').read_text()
  assert SERVICE_LIST['emergencyStopAssist'].should_log and SERVICE_LIST['emergencyStopAssist'].frequency == 20.
  source = (ROOT / 'openpilot/system/manager/process_config.py').read_text()
  assert 'PythonProcess("esad", "openpilot.selfdrive.carrot.esa.esad", enable_esa, restart_if_crash=True, spawn=True)' in source
  assert "self.ignored_processes.add('esad')" in (ROOT / 'openpilot/selfdrive/selfdrived/selfdrived.py').read_text()


# ── remote ──

def test_remote_request_reaches_esa_and_connection_state(tmp_path, monkeypatch):
  now = [1000.0]
  monkeypatch.setattr(bluetooth.time, 'monotonic', lambda: now[0])
  mac = 'AA:BB:CC:DD:EE:01'
  devices = {'devices': {mac: {'name': 'remote', 'profile': 'generic', 'enabled': True, 'mapping': {'key:115': 'emergencyStop'}}}}
  monkeypatch.setattr(esad, 'config', lambda: bluetooth.validate_config(devices))
  monkeypatch.setattr(esad, 'RUNTIME', tmp_path)
  monkeypatch.setattr(esad, 'CommandReader', lambda channel: bluetooth.CommandReader(channel, tmp_path))
  writer, remote = bluetooth.CommandWriter(tmp_path), esad.Remote()
  now[0] += 1
  assert not remote.update(now[0]) and not remote.connected
  bluetooth.atomic_json(tmp_path / 'status.json', {'time': now[0] + 1, 'grabbed': [mac]})
  now[0] += 1.1
  writer.send(mac, 'emergencyStop', now[0] - 0.05, button='key:115')
  assert remote.update(now[0]) and remote.connected and remote.button == 'key:115'
  now[0] += 0.05
  assert not remote.update(now[0]), "read once"
  bluetooth.atomic_json(tmp_path / 'status.json', {'time': now[0] + 1, 'grabbed': []})
  now[0] += 1.1
  remote.update(now[0])
  assert not remote.connected


def test_lane_change_state_is_the_real_one():
  sm = highway()
  meta = sm['modelV2'].meta
  meta.laneChangeDirection, meta.laneChangeState = log.LaneChangeDirection.right, log.LaneChangeState.preLaneChange
  assert not observe(sm).lane_changing
  meta.laneChangeState = log.LaneChangeState.laneChangeStarting
  assert observe(sm).lane_changing
  meta.laneChangeDirection = log.LaneChangeDirection.left
  assert not observe(sm).lane_changing


def test_only_a_crash_during_a_request_is_reported(tmp_path):
  path = tmp_path / 'active'
  marker = esad.ActiveMarker(path)
  assert not marker.died(100.0)
  marker.update(False, 100.0)
  assert not path.exists()
  marker.update(True, 101.0)
  assert path.exists() and esad.ActiveMarker(path).died(105.0), "restarted after a crash"
  assert not esad.ActiveMarker(path).died(105.0), "reported once"
  marker.update(True, 110.0)
  assert not esad.ActiveMarker(path).died(110.0 + esad.RESTART_WINDOW_S + 1), "a later drive"
  marker.update(True, 200.0)
  marker.update(False, 201.0)
  assert not path.exists(), "the request ended"


def test_a_clean_stop_leaves_nothing_to_report(tmp_path, monkeypatch):
  path = tmp_path / 'active'
  monkeypatch.setattr(esad.ActiveMarker.__init__, '__defaults__', (path,))
  def run(marker):
    marker.update(True, 1.0)
    assert path.exists()
    raise KeyboardInterrupt
  monkeypatch.setattr(esad, 'run', run)
  with pytest.raises(KeyboardInterrupt):
    esad.main()
  assert not path.exists()
