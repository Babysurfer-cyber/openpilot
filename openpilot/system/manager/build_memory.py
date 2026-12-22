"""Keep the device build moving when it runs out of memory.

AGNOS has no swap. With too many compilers running next to the driving model compile, the kernel keeps dropping and
re-reading program pages instead of killing a process: SCons neither finishes nor fails, so build.py's retry with
fewer jobs never starts. Start with fewer jobs on small devices, and stop the compilers when memory stays exhausted.
"""
import os
from pathlib import Path
import signal
import threading
import time

# NOTE: Do NOT import anything here that needs be built (e.g. params)

SMALL_DEVICE_MB = 6 * 1024
MIN_AVAILABLE_MB = 100
LOW_MEMORY_SECONDS = 20.
POLL_SECONDS = 2.
COMPILERS = ('clang', 'cc1')
LOW_MEMORY_MESSAGE = "Low memory: retrying the build with fewer jobs"


def meminfo_mb(field: str, path: Path = Path('/proc/meminfo')) -> float | None:
  try:
    for line in path.read_text().splitlines():
      name, _, value = line.partition(':')
      if name == field:
        return int(value.split()[0]) / 1024
  except (OSError, ValueError, IndexError):
    pass
  return None


def first_build_jobs(nproc: int) -> float:
  total = meminfo_mb('MemTotal')
  return max(1, nproc / 2) if total is not None and total < SMALL_DEVICE_MB else nproc


def compiler_pids(root: int, proc: Path = Path('/proc')) -> list[int]:
  """Compilers started (directly or through a shell) by process root."""
  names, children = {}, {}
  for stat in proc.glob('[0-9]*/stat'):
    try:
      # The name is in parentheses and may contain spaces or parentheses itself.
      head, _, tail = stat.read_text().rpartition(')')
      pid, _, name = head.partition(' (')
      parent = int(tail.split()[1])
      names[int(pid)] = name
    except (OSError, ValueError, IndexError):
      continue  # the process ended meanwhile
    children.setdefault(parent, []).append(int(pid))
  found, pending = [], [root]
  while pending:
    for pid in children.get(pending.pop(), ()):
      pending.append(pid)
      if names[pid].startswith(COMPILERS):
        found.append(pid)
  return found


class BuildMemoryWatch:
  """Stop SCons's compilers when memory stays exhausted, which fails this attempt so that build.py retries it."""

  def __init__(self, process):
    self.process = process
    self.triggered = False
    self._stop = threading.Event()
    self._thread = threading.Thread(target=self._run, daemon=True)
    self._thread.start()

  def stop(self) -> None:
    self._stop.set()

  def _run(self) -> None:
    low_since = None
    while not self._stop.wait(POLL_SECONDS):
      available = meminfo_mb('MemAvailable')
      if available is None or available >= MIN_AVAILABLE_MB:
        low_since = None
        continue
      now = time.monotonic()
      if low_since is None:
        low_since = now
      elif now - low_since >= LOW_MEMORY_SECONDS:
        # Only the compilers: the long model compile keeps running and is not repeated by the retry.
        # SIGKILL: the compiler handles SIGTERM itself, which can take minutes while its pages keep being dropped.
        # It writes to a temporary file and renames it, so no partial object is left behind.
        pids = compiler_pids(self.process.pid)
        if pids:
          self.triggered = True
          print(f"Low memory ({available:.0f} MB available) for {now - low_since:.0f}s; stopping {len(pids)} compilers")
          for pid in pids:
            try:
              os.kill(pid, signal.SIGKILL)
            except OSError:
              pass
        low_since = None
