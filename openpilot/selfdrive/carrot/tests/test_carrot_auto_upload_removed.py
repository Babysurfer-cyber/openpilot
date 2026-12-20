"""Regression tests for removing the automatic carrot developer-server log upload.

carrot_cmd_zmq used to capture the tmux console 50 s after going onroad and send it,
together with the comma settings, to the developer FTP server, and it re-sent the log
whenever CarrotException was set. These tests drive the real thread loop with mocked
ZMQ, FTP and subprocess calls and check that no FTP connection is ever opened
automatically, while echo_cmd and the explicit manual 'tmux_send' request keep working.
ms-xy1.0: carrot-wip (8576293fa) removed the Panda debug trigger (pandad logs the panda serial), so no drive
raises it any more.
"""
import ast
import io
import json
from pathlib import Path
from types import SimpleNamespace

import pytest
import zmq

from openpilot.cereal import log
from openpilot.selfdrive.carrot import carrot_man


ROOT = Path(__file__).resolve().parents[3]
CARROT_MAN_PATH = ROOT / "selfdrive" / "carrot" / "carrot_man.py"
NetworkType = log.DeviceState.NetworkType

TICKS_PER_SECOND = 10  # carrot_cmd_zmq polls every 100 ms
OLD_AUTO_UPLOAD_TICK = 500  # the removed upload fired 50 s after going onroad
CARROT_EXCEPTION_VALUES = ("exception", "log", "tmux_send", "1")


class StopLoop(BaseException):
  """Ends the endless thread loop; BaseException is not caught by its `except Exception`."""


class Recorder:
  def __init__(self):
    self.ftp = []  # (method, args) for every FTP object call
    self.subprocess = []
    self.socket_connects = []
    self.replies = []
    self.sockets_created = 0
    self.sockets_closed = 0


def make_ftp_class(rec):
  class RecordingFTP:
    def __init__(self, *args, **kwargs):
      rec.ftp.append(("__init__", args))

    def __getattr__(self, name):
      def call(*args, **kwargs):
        rec.ftp.append((name, args))
      return call
  return RecordingFTP


class FakeParams:
  def __init__(self, values=None):
    self.values = dict(values or {})
    self.writes = []

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key, *args, **kwargs):
    return self.values.get(key)

  def put(self, key, value, *args, **kwargs):
    self.writes.append((key, value))
    self.values[key] = value

  put_bool = put
  put_nonblocking = put


class Drive:
  """Scripted world for the ZMQ loop: one script step per 100 ms poll."""

  def __init__(self, manager, steps):
    self.manager = manager
    self.steps = list(steps)
    self.tick = 0
    self.panda_debug_ticks = []


def drive_steps(onroad=True, network=NetworkType.wifi, ticks=1, exception=None, message=None, poll_error=None):
  return [dict(onroad=onroad, network=network, exception=exception, message=message, poll_error=poll_error)] * ticks


@pytest.fixture
def zmq_loop(monkeypatch):
  rec = Recorder()
  ftp_class = make_ftp_class(rec)
  monkeypatch.setattr(carrot_man, "FTP", ftp_class)
  monkeypatch.setattr("ftplib.FTP", ftp_class)

  def blocked_connection(address, *args, **kwargs):
    rec.socket_connects.append(address)
    raise OSError("network blocked in test")
  monkeypatch.setattr("socket.create_connection", blocked_connection)

  def fake_run(cmd, *args, **kwargs):
    rec.subprocess.append(cmd)
    return SimpleNamespace(returncode=0, stdout=b"ok", stderr=b"")
  monkeypatch.setattr(carrot_man.subprocess, "run", fake_run)
  monkeypatch.setattr(carrot_man.time, "sleep", lambda _s: None)

  tmux_log = b"tmux console"

  def fake_open(path, mode="r", *args, **kwargs):
    if path == "/data/media/tmux.log" and "r" in mode:
      return io.BytesIO(tmux_log)
    raise AssertionError(f"unexpected file access in carrot_cmd_zmq: {path} {mode}")
  monkeypatch.setattr(carrot_man, "open", fake_open, raising=False)

  device_params = FakeParams({"CarName": "KIA EV6 2022", "GitBranch": "test-branch", "DongleId": "0000000000000000"})
  monkeypatch.setattr(carrot_man, "Params", lambda: device_params)

  state = {}

  class FakeSocket:
    def __init__(self):
      rec.sockets_created += 1

    def bind(self, address):
      assert address == "tcp://*:7710"

    def recv(self, flags=0):
      return state["pending"].pop(0)

    def send(self, data, *args, **kwargs):
      rec.replies.append(json.loads(data.decode()))

    def close(self):
      rec.sockets_closed += 1

  class FakePoller:
    def register(self, socket, flags):
      self.socket = socket

    def poll(self, timeout):
      assert timeout == 100
      drive = state["drive"]
      if drive.tick >= len(drive.steps):
        raise StopLoop
      step = drive.steps[drive.tick]
      manager = drive.manager
      manager.params.values["IsOnroad"] = step["onroad"]
      manager.sm["deviceState"].networkType = step["network"]
      if step["exception"] is not None:
        manager.params.values["CarrotException"] = step["exception"]
      if manager.show_panda_debug:
        drive.panda_debug_ticks.append(drive.tick - 1)
        manager.show_panda_debug = False  # consumed by the carrot_panda_debug thread
      drive.tick += 1
      if step["poll_error"] is not None:
        raise step["poll_error"]
      if step["message"] is not None:
        state["pending"].append(json.dumps(step["message"]).encode())
        return {self.socket: zmq.POLLIN}
      return {}

  monkeypatch.setattr(carrot_man.zmq, "Context", lambda: SimpleNamespace(socket=lambda kind: FakeSocket()))
  monkeypatch.setattr(carrot_man.zmq, "Poller", FakePoller)

  def run(steps, params=None):
    manager = carrot_man.CarrotMan.__new__(carrot_man.CarrotMan)
    manager.params = params if params is not None else FakeParams()
    manager.sm = {"deviceState": SimpleNamespace(networkType=NetworkType.none)}
    manager.show_panda_debug = False
    drive = Drive(manager, steps)
    state.update(drive=drive, pending=[])
    with pytest.raises(StopLoop):
      manager.carrot_cmd_zmq()
    assert drive.tick == len(steps)
    if manager.show_panda_debug:
      drive.panda_debug_ticks.append(drive.tick - 1)
    return SimpleNamespace(manager=manager, drive=drive)

  return SimpleNamespace(run=run, rec=rec, device_params=device_params)


def assert_no_upload(rec):
  assert rec.ftp == []
  assert rec.socket_connects == []
  assert not any("tmux capture-pane" in str(cmd) or "apilot.py" in str(cmd) for cmd in rec.subprocess)


# --- §5 1, 2, 4, 5: onroad at 50 s, long drives, Wi-Fi and mobile data ---

@pytest.mark.parametrize("network", [NetworkType.wifi, NetworkType.cell3G, NetworkType.cell4G, NetworkType.cell5G, NetworkType.ethernet],
                         ids=["wifi", "cell3G", "cell4G", "cell5G", "ethernet"])
def test_no_upload_after_50s_onroad_on_any_network(zmq_loop, network):
  result = zmq_loop.run(drive_steps(network=network, ticks=OLD_AUTO_UPLOAD_TICK + 10 * TICKS_PER_SECOND))
  assert_no_upload(zmq_loop.rec)
  assert result.drive.panda_debug_ticks == []


def test_no_upload_during_a_long_drive(zmq_loop):
  zmq_loop.run(drive_steps(network=NetworkType.cell4G, ticks=60 * 60 * TICKS_PER_SECOND))
  assert_no_upload(zmq_loop.rec)


# --- §5 3: internet delayed until after the old 50 s point, then reconnected ---

def test_no_upload_when_internet_reconnects_after_50s(zmq_loop):
  steps = (drive_steps(network=NetworkType.none, ticks=OLD_AUTO_UPLOAD_TICK + 300) +
           drive_steps(network=NetworkType.wifi, ticks=600) +
           drive_steps(network=NetworkType.none, ticks=200) +
           drive_steps(network=NetworkType.cell5G, ticks=600))
  zmq_loop.run(steps)
  assert_no_upload(zmq_loop.rec)


# --- §5 6: CarrotException written by sentry, logmessaged or the UI ---

@pytest.mark.parametrize("value", CARROT_EXCEPTION_VALUES)
@pytest.mark.parametrize("onroad", [True, False], ids=["onroad", "offroad"])
def test_carrot_exception_does_not_trigger_upload_and_stays_recorded(zmq_loop, value, onroad):
  params = FakeParams({"CarrotException": value})
  steps = drive_steps(onroad=onroad, network=NetworkType.none, ticks=50) + drive_steps(onroad=onroad, network=NetworkType.wifi, ticks=700)
  result = zmq_loop.run(steps, params=params)
  assert_no_upload(zmq_loop.rec)
  # The local error record is left untouched; the thread neither consumes nor clears it.
  assert result.manager.params.values["CarrotException"] == value
  assert result.manager.params.writes == []


def test_carrot_exception_raised_mid_drive_does_not_trigger_upload(zmq_loop):
  steps = (drive_steps(network=NetworkType.wifi, ticks=100) +
           drive_steps(network=NetworkType.wifi, ticks=1, exception="exception") +
           drive_steps(network=NetworkType.wifi, ticks=100) +
           drive_steps(network=NetworkType.wifi, ticks=1, exception="log") +
           drive_steps(network=NetworkType.cell4G, ticks=700))
  zmq_loop.run(steps)
  assert_no_upload(zmq_loop.rec)


# --- §5 7, 8, 10: ignition restart, comma reboot and the Panda debug trigger ---

def test_ignition_restart_does_not_upload_or_trigger_panda_debug(zmq_loop):
  steps = (drive_steps(onroad=False, ticks=20) +
           drive_steps(onroad=True, ticks=600) +
           drive_steps(onroad=False, ticks=30) +
           drive_steps(onroad=True, ticks=600))
  result = zmq_loop.run(steps)
  assert_no_upload(zmq_loop.rec)
  assert result.drive.panda_debug_ticks == []


def test_comma_reboot_starts_a_fresh_thread_without_upload(zmq_loop):
  for _boot in range(3):
    result = zmq_loop.run(drive_steps(network=NetworkType.wifi, ticks=600), params=FakeParams({"CarrotException": "exception"}))
    assert result.drive.panda_debug_ticks == []
  assert_no_upload(zmq_loop.rec)


def test_panda_debug_is_not_triggered_offroad(zmq_loop):
  result = zmq_loop.run(drive_steps(onroad=False, network=NetworkType.wifi, ticks=700))
  assert result.drive.panda_debug_ticks == []
  assert_no_upload(zmq_loop.rec)


# --- §5 17: loop errors re-create the socket and keep running without uploading ---

def test_loop_error_recreates_socket_and_continues(zmq_loop):
  steps = (drive_steps(ticks=10) + drive_steps(ticks=1, poll_error=RuntimeError("zmq poll failed")) +
           drive_steps(ticks=600))
  result = zmq_loop.run(steps)
  assert zmq_loop.rec.sockets_created == 2
  assert zmq_loop.rec.sockets_closed == 1
  assert result.drive.tick == len(steps)
  assert_no_upload(zmq_loop.rec)


# --- explicit requests on port 7710 keep their behavior ---

def test_echo_cmd_request_is_unchanged(zmq_loop):
  zmq_loop.run(drive_steps(ticks=1, message={"echo_cmd": "echo hi"}))
  assert zmq_loop.rec.subprocess == ["echo hi"]
  assert zmq_loop.rec.replies == [{"echo_cmd": "echo hi", "exitStatus": 0, "result": "ok", "error": ""}]
  assert_no_upload(zmq_loop.rec)


def test_manual_tmux_send_request_still_sends_only_the_console_log(zmq_loop):
  zmq_loop.run(drive_steps(onroad=False, ticks=5) + drive_steps(onroad=False, ticks=1, message={"tmux_send": "user-password"}))
  rec = zmq_loop.rec
  assert any("tmux capture-pane" in str(cmd) for cmd in rec.subprocess)
  calls = [name for name, _ in rec.ftp]
  assert calls[0] == "__init__"
  assert ("login", ("carrotpilot", "user-password")) in rec.ftp
  stored = [args[0] for name, args in rec.ftp if name == "storbinary"]
  assert len(stored) == 1 and stored[0].startswith("STOR tmux_send-")
  assert not any("toggles" in name for name in stored)
  assert calls[-1] == "quit"
  assert rec.replies == [{"tmux_send": "user-password", "result": "success"}]


def test_send_tmux_no_longer_takes_a_settings_upload_flag():
  with pytest.raises(TypeError):
    carrot_man.CarrotMan.send_tmux(None, "pw", "onroad", send_settings=True)


# --- §3-3, 3-4: static checks on the remaining code ---

def _carrot_man_tree():
  return ast.parse(CARROT_MAN_PATH.read_text(encoding="utf-8"))


def _carrot_man_class(tree):
  return next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "CarrotMan")


def test_auto_upload_code_is_gone():
  source = CARROT_MAN_PATH.read_text(encoding="utf-8")
  for removed in ("is_tmux_sent", "send_settings", "toggle_values", "save_toggle_values", "CarrotException",
                  "Ekdrmsvkdlffjt7710", "NetworkType", "networkConnected", '"onroad"'):
    assert removed not in source, removed
  assert not hasattr(carrot_man.CarrotMan, "save_toggle_values")


def test_ftp_upload_is_reachable_only_from_the_manual_tmux_send_request():
  cls = _carrot_man_class(_carrot_man_tree())
  callers = []
  for method in cls.body:
    if not isinstance(method, ast.FunctionDef):
      continue
    for node in ast.walk(method):
      if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr in ("send_tmux", "make_tmux_data"):
        callers.append((method.name, node.func.attr, node.lineno))
  assert {(name, attr) for name, attr, _ in callers} == {("carrot_cmd_zmq", "send_tmux"), ("carrot_cmd_zmq", "make_tmux_data")}
  assert len(callers) == 2

  # Both calls sit inside the `elif 'tmux_send' in json_obj:` branch of a received request.
  zmq_loop = next(m for m in cls.body if isinstance(m, ast.FunctionDef) and m.name == "carrot_cmd_zmq")
  branch = next(node for node in ast.walk(zmq_loop) if isinstance(node, ast.If) and isinstance(node.test, ast.Compare)
                and isinstance(node.test.left, ast.Constant) and node.test.left.value == "tmux_send")
  branch_lines = {n.lineno for stmt in branch.body for n in ast.walk(stmt) if hasattr(n, "lineno")}
  assert all(lineno in branch_lines for _, _, lineno in callers)

  # FTP is only constructed inside send_tmux, and the server is named nowhere else in the module.
  ftp_users = {m.name for m in cls.body if isinstance(m, ast.FunctionDef)
               for node in ast.walk(m) if isinstance(node, ast.Name) and node.id == "FTP"}
  assert ftp_users == {"send_tmux"}
  source_lines = CARROT_MAN_PATH.read_text(encoding="utf-8").splitlines()
  send_tmux = next(m for m in cls.body if isinstance(m, ast.FunctionDef) and m.name == "send_tmux")
  server_lines = [i + 1 for i, line in enumerate(source_lines) if "shind0" in line or "8021" in line]
  assert server_lines and all(send_tmux.lineno <= line <= send_tmux.end_lineno for line in server_lines)


def test_broadcast_startup_no_longer_writes_settings_json():
  cls = _carrot_man_class(_carrot_man_tree())
  broadcast = next(m for m in cls.body if isinstance(m, ast.FunctionDef) and m.name == "broadcast_version_info")
  called = {node.func.attr for node in ast.walk(broadcast) if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)}
  assert "save_toggle_values" not in called


def test_carrot_exception_has_no_upload_consumer_in_python_sources():
  # sentry, logmessaged and the UI still record CarrotException locally; no module may read it and upload.
  upload_readers = []
  for folder in ("selfdrive", "system", "common"):
    for path in (ROOT / folder).rglob("*.py"):
      if "tests" in path.parts:
        continue
      text = path.read_text(encoding="utf-8", errors="ignore")
      reads_exception = 'get("CarrotException"' in text or "get('CarrotException'" in text
      if reads_exception and any(marker in text for marker in ("FTP(", "storbinary", "send_tmux")):
        upload_readers.append(str(path.relative_to(ROOT)))
  assert upload_readers == []
