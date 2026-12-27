"""Bad values and broken connections from a navigation app must not end carrotMan for the rest of the drive.

Values from the app are stored in CarrotServ and written to carrotMan every cycle, and the receivers run in daemon
threads that nothing restarts. Valid input must give exactly the same state as before. All values are synthetic.
"""
import contextlib
import json
import math
import socket
import struct
import threading
import time
from types import SimpleNamespace

import pytest
import zmq

from openpilot.selfdrive.carrot import carrot_man, carrot_navi, carrot_navi_cereal, carrot_serv
from openpilot.selfdrive.carrot.tests.test_vehicle_navi_atc import make_drive

FRAME = {
  "carrotIndex": 7, "nRoadLimitSpeed": 80, "nSdiType": 1, "nSdiSpeedLimit": 60, "nSdiSection": 1, "nSdiDist": 300,
  "nTBTDist": 250, "nTBTTurnType": 12, "szTBTMainText": "turn", "szNearDirName": "near", "szFarDirName": "far",
  "nTBTDistNext": 600, "nTBTTurnTypeNext": 13, "nGoPosDist": 12000, "nGoPosTime": 900, "szPosRoadName": "road",
  "vpPosPointLat": 10.5, "vpPosPointLon": 20.5, "nPosAngle": 90.0, "nPosSpeed": 50.0,
}


@pytest.fixture
def drive(monkeypatch):
  return make_drive(monkeypatch)


def feed(drive, **changes):
  with contextlib.suppress(Exception):  # carrot_man catches a rejected frame and keeps receiving
    drive.serv.update({**FRAME, **changes})


def published(drive):
  drive.update()  # update_navi writes every stored value to carrotMan and raises when one does not fit


# --- values ---

@pytest.mark.parametrize("key", ["szTBTMainText", "szNearDirName", "szFarDirName", "szPosRoadName", "szGoalName"])
@pytest.mark.parametrize("value", [None, 37, 1.5, True, [], {"a": 1}])
def test_text_of_any_type_keeps_carrot_man_published(drive, key, value):
  feed(drive, goalPosX=1.0, goalPosY=2.0, **{key: value})
  published(drive)
  expected = "" if value is None else str(value)
  assert getattr(drive.serv, key) == expected


@pytest.mark.parametrize("command", [
  {"carrotCmd": "DETECT"}, {"carrotCmd": "DETECT", "carrotArg": None}, {"carrotCmd": "DETECT", "carrotArg": 3},
  {"carrotCmd": None, "carrotArg": None}, {"carrotCmd": ["DETECT"], "carrotArg": {"x": 1}}, {"carrotCmd": 5},
])
def test_command_without_usable_text_keeps_carrot_man_published(drive, command):
  feed(drive, **command)
  published(drive)
  published(drive)


@pytest.mark.parametrize("key", [*carrot_serv.LEGACY_NAVI_INT_FIELDS, *carrot_serv.LEGACY_NAVI_FLOAT_FIELDS, "nRoadLimitSpeed"])
@pytest.mark.parametrize("value", [None, "", "x", [], 1e19, -1e19, 2**31, math.nan, math.inf])
def test_unusable_number_never_stops_publishing(drive, key, value):
  feed(drive)
  published(drive)
  before = {name: getattr(drive.serv, name) for name in carrot_serv.LEGACY_NAVI_INT_FIELDS}
  feed(drive, **{"nTBTDist": 111, "nSdiDist": 222, key: value})
  published(drive)
  published(drive)
  if key in carrot_serv.LEGACY_NAVI_INT_FIELDS:  # a rejected frame leaves no half-updated guidance behind
    assert {name: getattr(drive.serv, name) for name in before} == before


def test_valid_frame_is_stored_unchanged(drive):
  feed(drive, nSdiDist="300", nGoPosTime=900.9)  # numeric strings and fractions stay accepted
  serv = drive.serv
  assert (serv.nTBTDist, serv.nTBTTurnType, serv.nSdiDist, serv.nGoPosDist, serv.nGoPosTime) == (250, 12, 300, 12000, 900)
  assert (serv.szTBTMainText, serv.szTBTMainTextNext, serv.szNearDirName, serv.szPosRoadName) == ("turn", "turn", "near", "road")
  assert (serv.vpPosPointLatNavi, serv.vpPosPointLonNavi, serv.nPosAngle, serv.nPosSpeed) == (10.5, 20.5, 90.0, 50.0)
  assert (serv.xTurnInfo, serv.xDistToTurn) == (1, 250)


def test_missing_values_keep_their_defaults(drive):
  drive.serv.update({"nRoadLimitSpeed": 80, "szPosRoadName": "null"})
  serv = drive.serv
  assert (serv.nSdiType, serv.nSdiDist, serv.nTBTTurnType, serv.nTBTDist, serv.szTBTMainText, serv.szPosRoadName) == (-1, -1, -1, 0, "", "")


def test_bad_clock_value_does_not_drop_the_guidance(drive, monkeypatch):
  monkeypatch.setattr(carrot_serv, "PC", False)
  for epoch in (None, "x", 10**18):
    drive.serv.nTBTDist = 0
    drive.serv.update({**FRAME, "carrotIndex": 60, "epochTime": epoch})
    assert drive.serv.nTBTDist == 250


def test_app_command_counter_beyond_int32_is_published(drive):
  feed(drive, carrotIndex=1_700_000_000_000, carrotCmd="NONE", carrotArg="")
  published(drive)


@pytest.mark.parametrize("bad", [{"latitude": None}, {"latitude": math.nan}, {"accuracy": None}, {"heading": "x"}])
def test_phone_position_with_an_unusable_number_is_ignored(drive, bad):
  serv = drive.serv
  before = (serv.phone_latitude, serv.vpPosPointLatNavi)
  with pytest.raises(ValueError):
    serv.update({"latitude": 11.0, "longitude": 21.0, "heading": 5.0, "accuracy": 4.0, **bad})
  assert (serv.phone_latitude, serv.vpPosPointLatNavi) == before
  serv.update({"latitude": 11.0, "longitude": 21.0, "heading": 5.0, "accuracy": 4.0, "gps_speed": None})
  assert (serv.phone_latitude, serv.nPosSpeed) == (11.0, 0.0)


@pytest.mark.parametrize("datagram", [
  b"kisawazeroadname:37", b"kisawazeroadspdlimit:fast", b"kisawazeroadspdlimit:99999999999",
  b"kisawazereportid:5/kisawazealertdist:300", b"kisawazereportid:camera/kisawazealertdist:300",
  b"kisawazereportid:camera/kisawazealertdist:99999999999999 m",
])
def test_waze_datagram_never_stops_publishing(drive, datagram):
  parse = carrot_man.CarrotMan.parse_kisa_data
  drive.serv.update_kisa(parse(None, datagram))
  published(drive)


def test_valid_waze_datagram_is_unchanged(drive):
  drive.serv.update_kisa({"kisawazeroadspdlimit": 60, "kisawazeroadname": "road",
                          "kisawazereportid": "id_camera", "kisawazealertdist": "300 M"})
  serv = drive.serv
  assert (serv.nRoadLimitSpeed, serv.szPosRoadName, serv.xSpdLimit, serv.xSpdDist, serv.xSpdType) == (60, "road", 65, 300, 101)
  assert serv.xSpdPosted == 60


# --- receivers ---

class StopLoop(BaseException):
  pass


def bare_man():
  man = carrot_man.CarrotMan.__new__(carrot_man.CarrotMan)
  man.is_running = True
  man.remote_addr = None
  man._rgdata_ts_lock = threading.Lock()
  man._last_rgdata_timestamp_ms = 0
  return man


def test_route_server_survives_a_reset_connection_and_a_silent_phone(monkeypatch):
  man, routes = bare_man(), []
  man.params = SimpleNamespace(put=lambda *args: None)
  man.send_routes = lambda coords: routes.append(len(coords))
  monkeypatch.setattr(carrot_man, "ROUTE_CLIENT_TIMEOUT_S", 0.2)
  monkeypatch.setattr(carrot_man, "ROUTE_SERVER_RETRY_S", 0.05)
  port = socket.create_server(("127.0.0.1", 0))
  number = port.getsockname()[1]
  port.close()
  real_bind = socket.socket.bind

  class LocalSocket(socket.socket):
    def bind(self, address):
      return real_bind(self, ("127.0.0.1", number) if address[1] == 7709 else address)
  monkeypatch.setattr(carrot_man.socket, "socket", LocalSocket)
  threading.Thread(target=man.carrot_route, daemon=True).start()

  def connect():
    for _ in range(100):
      with contextlib.suppress(OSError):
        return socket.create_connection(("127.0.0.1", number), timeout=2)
      time.sleep(0.02)
    raise AssertionError("route server is not listening")

  reset = connect()  # RST right after connecting: this used to end the thread
  reset.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
  reset.close()
  silent = connect()  # connected but never sends
  with connect() as phone:
    phone.sendall(struct.pack("!I", 16) + struct.pack("!ffff", 20.0, 10.0, 20.1, 10.1))
    deadline = time.monotonic() + 5
    while not routes and time.monotonic() < deadline:
      time.sleep(0.02)
  silent.close()
  man.is_running = False
  assert routes == [2]


def test_navi_tcp_server_retries_a_busy_port_and_closes_the_connection(monkeypatch):
  man, received, sleeps = bare_man(), [], []
  man._dispatch_obj = received.append
  busy = socket.create_server(("0.0.0.0", 0))
  port = busy.getsockname()[1]
  real_sleep = time.sleep

  def fake_sleep(seconds):
    sleeps.append(seconds)
    busy.close()
    real_sleep(0.01)
  monkeypatch.setattr(carrot_man.time, "sleep", fake_sleep)
  threading.Thread(target=man.carrot_navi_tcp_server, args=(port,), daemon=True).start()
  for _ in range(200):
    if sleeps:
      break
    real_sleep(0.01)
  assert sleeps[0] == carrot_man.NAVI_SERVER_RETRY_S
  for index in range(2):  # the second phone is served after the first one left
    for _ in range(200):
      with contextlib.suppress(OSError):
        client = socket.create_connection(("127.0.0.1", port), timeout=2)
        break
      real_sleep(0.01)
    client.sendall(json.dumps({"n": index}).encode() + b"\n")
    client.shutdown(socket.SHUT_WR)
    assert client.recv(1) == b""  # the server closes its side at once
    client.close()
  assert received == [{"n": 0}, {"n": 1}]
  man.is_running = False


def test_vanished_phone_is_detected_by_keepalive():
  with socket.socket() as conn:
    carrot_man.CarrotMan._enable_keepalive(conn)
    assert conn.getsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE)
    if hasattr(socket, "TCP_KEEPIDLE"):
      idle, interval, count = (conn.getsockopt(socket.IPPROTO_TCP, option)
                               for option in (socket.TCP_KEEPIDLE, socket.TCP_KEEPINTVL, socket.TCP_KEEPCNT))
      assert 30 <= idle + interval * count <= 120
    assert conn.gettimeout() is None  # a silent but present phone stays connected


def test_http_server_retries_after_an_error(monkeypatch):
  man, calls = bare_man(), []
  man.carrot_navi_http_port = 7713

  async def server(port):
    calls.append(port)
    raise OSError("address in use")
  man.carrot_navi_http_server = server

  def fake_sleep(_seconds):
    if len(calls) >= 3:
      man.is_running = False
  monkeypatch.setattr(carrot_man.time, "sleep", fake_sleep)
  man.carrot_navi_http_thread()
  assert calls == [7713] * 3


def test_every_command_request_gets_a_reply(monkeypatch):
  man, replies, created = bare_man(), [], []
  requests = [b'{"unknown": 1}', b'null', b'[1]', b'{"echo_cmd": "x"}', b'{"tmux_send": 1}']
  monkeypatch.setattr(carrot_man.time, "sleep", lambda _s: None)

  def failing_run(*_args, **_kwargs):
    raise OSError("no shell")
  monkeypatch.setattr(carrot_man.subprocess, "run", failing_run)

  class Rep:
    def __init__(self, _kind):
      created.append(self)

    def bind(self, _address):
      if len(created) < 3:
        raise zmq.ZMQError(98)  # the old socket still holds the port

    def recv(self, _flags):
      return requests.pop(0)

    def send(self, data):
      replies.append(json.loads(data))

    def close(self, linger=None):
      pass

  class Poller:
    def register(self, sock, _flags):
      self.sock = sock

    def poll(self, _timeout):
      if not requests:
        raise StopLoop
      return {self.sock: zmq.POLLIN}
  monkeypatch.setattr(carrot_man.zmq, "Context", lambda: SimpleNamespace(socket=Rep))
  monkeypatch.setattr(carrot_man.zmq, "Poller", Poller)
  with pytest.raises(StopLoop):
    man.carrot_cmd_zmq()
  assert len(created) == 3
  assert [next(iter(reply)) for reply in replies] == ["error", "error", "error", "echo_cmd", "tmux_send"]
  assert replies[3]["exitStatus"] == -1


def test_rgdata_is_accepted_again_after_the_phone_clock_moved_back():
  man = bare_man()
  now = 1_700_000_000_000
  assert man._is_stale_rgdata(now) == (False, 0)
  assert man._is_stale_rgdata(now)[0]                     # duplicate
  assert man._is_stale_rgdata(now - 5_000)[0]             # late packet
  assert not man._is_stale_rgdata(now + 1_000)[0]
  assert not man._is_stale_rgdata(now - 3_600_000)[0]     # clock corrected or another phone
  assert man._is_stale_rgdata(now - 3_600_000)[0]
  assert not man._is_stale_rgdata(now - 3_599_000)[0]


def test_discovery_beacon_survives_any_error():
  beacon = carrot_navi.CarrotNaviDiscoveryBeacon()
  calls = []

  def broadcast_once():
    calls.append(1)
    if len(calls) == 3:
      beacon._stop.set()
    raise RuntimeError("interface list changed")
  beacon.broadcast_once, beacon.interval_s = broadcast_once, 0.001
  beacon._run()
  assert len(calls) == 3


def test_cereal_publisher_survives_a_snapshot_error(monkeypatch):
  errors = []
  publisher = carrot_navi_cereal.CarrotNaviCerealPublisher.__new__(carrot_navi_cereal.CarrotNaviCerealPublisher)
  publisher._stop = threading.Event()
  monkeypatch.setattr(carrot_navi_cereal, "PUBLISH_COALESCE_SECONDS", 0.0)
  published_snapshots = []

  def snapshot():
    if len(errors) < 2:
      raise RuntimeError("snapshot")
    return {"generation": 5, "session_id": "s", "items": {}}

  def publish_once(value):
    published_snapshots.append(value["generation"])
    publisher._stop.set()
    return value["generation"]
  publisher.receiver = SimpleNamespace(cereal_snapshot=snapshot, wait_for_state_change=lambda _t: True,
                                       record_cereal_publish=errors.append)
  publisher.publish_once = publish_once
  publisher._run()
  assert errors == ["snapshot", "snapshot"]
  assert published_snapshots == [5]
