"""Manager and worker mode ownership, without spawning camera processes."""
import ast
import signal
import time
from abc import ABC, abstractmethod
from collections.abc import Callable, ValuesView
from pathlib import Path
from types import SimpleNamespace

import pytest

from cereal import car, log
from openpilot.selfdrive.carrot import signal_mode
from openpilot.selfdrive.modeld.signal_color_shadow import requested


REPO = Path(__file__).parents[3]


def manager_lifecycle(monkeypatch, selected):
  """Execute the production manager lifecycle; fake only OS process operations.

  Extract definitions to avoid importing unrelated native IPC/sentry bootstrap.
  No manager start/stop/state/gating logic is copied into the fake process.
  """
  processes = []

  class Process:
    def __init__(self, **kwargs):
      self.pid = 10000 + len(processes)
      self.exitcode = None
      self.live = False
      self.signals = []
      processes.append(self)

    def start(self):
      self.live = True

    def is_alive(self):
      return self.live

    def complete(self, exitcode=0):
      self.live = False
      self.exitcode = exitcode

    def join(self, timeout=None):
      assert self.exitcode is not None

  def kill(pid, sig):
    process = next(p for p in processes if p.pid == pid)
    process.signals.append(sig)
    process.complete()

  path = REPO / 'system/manager/process.py'
  nodes = [node for node in ast.parse(path.read_text()).body
           if (isinstance(node, ast.ClassDef) and node.name in ('ManagerProcess', 'PythonProcess'))
           or (isinstance(node, ast.FunctionDef) and node.name in ('ensure_running', 'join_process'))]
  namespace = dict(ABC=ABC, abstractmethod=abstractmethod, Callable=Callable, ValuesView=ValuesView,
                   Process=Process, launcher=None, signal=signal, time=time,
                   os=SimpleNamespace(kill=kill), log=log, car=car, Params=object,
                   cloudlog=SimpleNamespace(info=lambda *args:None))
  exec(compile(ast.Module(nodes, type_ignores=[]), str(path), 'exec'), namespace)
  path = REPO / 'system/manager/process_config.py'
  config = ast.parse(path.read_text())
  observer_definitions = [node for node in config.body
                          if (isinstance(node, ast.FunctionDef) and node.name == 'signal_color_observer')
                          or (isinstance(node, ast.ClassDef) and node.name == 'SignalObserverProcess')]
  exec(compile(ast.Module(observer_definitions, type_ignores=[]), str(path), 'exec'), namespace)
  registration = next(node for node in ast.walk(config)
                      if isinstance(node, ast.Call) and node.args
                      and isinstance(node.args[0], ast.Constant) and node.args[0].value == 'signalcolord')

  monkeypatch.setattr(signal_mode, 'signal_mode', lambda:selected[0])
  params = SimpleNamespace(get_int=lambda key:selected[0])
  worker = namespace[registration.func.id]('signalcolord', 'selfdrive.modeld.signal_color_shadow',
                                         namespace['signal_color_observer'])

  def step(*, expect_fault=False):
    namespace['ensure_running']([worker], True, params=params, CP=None)
    state = worker.get_process_state_msg()
    # This is the exact manager state combination selfdrived rejects.
    assert bool(state.shouldBeRunning and not state.running) == expect_fault
    return state

  return worker, processes, step


def test_navigation_only_boot_does_not_require_or_start_camera_worker(monkeypatch):
  selected = [4]
  worker, processes, step = manager_lifecycle(monkeypatch, selected)
  for _ in range(3):
    state = step()
    assert not state.running and not state.shouldBeRunning
  assert not requested() and worker.proc is None and not processes

  selected[0] = 3
  assert requested()
  state = step()
  assert state.running and state.shouldBeRunning and len(processes) == 1


@pytest.mark.parametrize('already_exited', [False, True])
def test_camera_to_navigation_only_and_back_restarts_worker(monkeypatch, already_exited):
  selected = [3]
  worker, processes, step = manager_lifecycle(monkeypatch, selected)
  assert requested() and step().running
  original = worker.proc

  selected[0] = 4
  assert not requested()
  if already_exited:
    # A worker can observe the changed setting and return before manager polls.
    original.complete()
  state = step()
  assert not state.running and not state.shouldBeRunning
  if not already_exited:
    assert original.signals == [signal.SIGINT]

  # One manager poll in mode4 suffices, even while stop() is nonblocking.
  selected[0] = 3
  assert requested()
  state = step()
  assert state.running and state.shouldBeRunning
  assert worker.proc is not original and len(processes) == 2


def test_brief_mode_four_observed_only_by_worker_still_restarts(monkeypatch):
  selected = [3]
  worker, processes, step = manager_lifecycle(monkeypatch, selected)
  assert requested() and step().running
  original = worker.proc

  # The worker observes4 and exits, but manager never polls before3 returns.
  selected[0] = 4
  assert not requested()
  original.complete()
  selected[0] = 3
  assert requested()
  state = step()
  assert state.running and state.shouldBeRunning
  assert worker.proc is not original and len(processes) == 2


@pytest.mark.parametrize('exitcode', [1, -signal.SIGKILL])
def test_abnormal_worker_exit_is_not_silently_restarted(monkeypatch, exitcode):
  selected = [3]
  worker, processes, step = manager_lifecycle(monkeypatch, selected)
  assert step().running
  original = worker.proc
  original.complete(exitcode)
  for _ in range(3):
    state = step(expect_fault=True)
    assert state.shouldBeRunning and not state.running and state.exitCode == exitcode
  assert worker.proc is original and len(processes) == 1
