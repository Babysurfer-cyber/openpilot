import os
from pathlib import Path
import shutil
import subprocess
import sys
import textwrap

import pytest

from openpilot.system.manager import build, build_memory


def meminfo(tmp_path, **fields):
  path = tmp_path / 'meminfo'
  path.write_text(''.join(f'{name}: {mb * 1024:>12} kB\n' for name, mb in fields.items()))
  return path


@pytest.mark.parametrize('total, jobs', [(3616, 4), (7600, 8), (None, 8)])
def test_small_devices_start_with_half_the_jobs(monkeypatch, total, jobs):
  monkeypatch.setattr(build_memory, 'meminfo_mb', lambda field: total)
  assert build_memory.first_build_jobs(8) == jobs


def test_meminfo_is_read_in_mb_and_tolerates_a_missing_field(tmp_path):
  path = meminfo(tmp_path, MemTotal=3616, MemAvailable=21)
  assert build_memory.meminfo_mb('MemAvailable', path) == 21
  assert build_memory.meminfo_mb('SwapTotal', path) is None
  assert build_memory.meminfo_mb('MemTotal', tmp_path / 'absent') is None


def test_only_compilers_below_the_build_are_found(tmp_path):
  processes = {1: ('init', 0), 10: ('scons', 1), 11: ('sh', 10), 12: ('clang++', 11), 13: ('python3 (x) y', 10),
               14: ('clang', 13), 20: ('clang++', 1)}
  for pid, (name, parent) in processes.items():
    (tmp_path / str(pid)).mkdir()
    (tmp_path / str(pid) / 'stat').write_text(f'{pid} ({name}) S {parent} 0 0')
  (tmp_path / '99').mkdir()  # ended while the list was read
  assert sorted(build_memory.compiler_pids(10, tmp_path)) == [12, 14]


@pytest.mark.skipif(not sys.platform.startswith('linux') or shutil.which('scons') is None, reason='needs /proc and SCons')
@pytest.mark.parametrize('exhausted', [True, False])
def test_exhausted_build_keeps_the_model_and_retries_with_fewer_jobs(tmp_path, monkeypatch, exhausted):
  # A real SCons build: "clang" hangs while the memory is exhausted, as on the device; the model compile continues.
  compiler = tmp_path / 'clang'
  shutil.copy(shutil.which('sleep'), compiler)
  (tmp_path / 'SConstruct').write_text(textwrap.dedent('''
    import os
    AddOption('--minimal', action='store_true')
    env = Environment(ENV=os.environ)
    jobs = GetOption('num_jobs')
    model = env.Command('a_model', [], 'echo run >> model_runs; sleep 2; echo model > $TARGET')
    done = env.Command('b_done', [], 'echo done > $TARGET')
    for i in range(6):
      env.Command(f'c{i}.o', [], f'./clang {30 if jobs > 2 and os.environ["EXHAUSTED"] == "1" else 0.1} && echo o > $TARGET')
  '''))
  low = tmp_path / 'low'
  if exhausted:
    low.touch()
  monkeypatch.setenv('EXHAUSTED', str(int(exhausted)))
  monkeypatch.setattr(build_memory, 'meminfo_mb', lambda field: 3616 if field == 'MemTotal' else 20 if low.exists() else 900)
  monkeypatch.setattr(build_memory, 'POLL_SECONDS', 0.05)
  monkeypatch.setattr(build_memory, 'LOW_MEMORY_SECONDS', 0.5)
  commands, messages = [], []
  popen = subprocess.Popen

  def record(command, **kwargs):
    commands.append(command[1])
    if len(commands) > 1:
      low.unlink(missing_ok=True)
    return popen(command, **kwargs)
  monkeypatch.setattr(build.subprocess, 'Popen', record)
  monkeypatch.setattr(build, 'AGNOS', True)
  monkeypatch.setattr(build, 'BASEDIR', str(tmp_path))
  monkeypatch.setattr(build, 'CACHE_DIR', tmp_path / 'cache')
  monkeypatch.setattr(build, 'HARDWARE', type('Hardware', (), {'set_power_save': lambda self, value: None,
                                                               'get_device_type': lambda self: 'tizi'})())
  monkeypatch.setattr(os, 'cpu_count', lambda: 8)
  monkeypatch.setattr(os, 'sched_setaffinity', lambda pid, cpus: None)
  spinner = type('Spinner', (), {'update': lambda self, text: messages.append(text),
                                 'update_progress': lambda self, *a: None, 'close': lambda self: None})()

  build.build(spinner, minimal=True)

  assert commands == (['-j4', '-j2'] if exhausted else ['-j4'])
  assert (build_memory.LOW_MEMORY_MESSAGE in messages) == exhausted
  assert Path(tmp_path / 'model_runs').read_text() == 'run\n'  # not compiled again by the retry
  assert all((tmp_path / f'c{i}.o').exists() for i in range(6))
