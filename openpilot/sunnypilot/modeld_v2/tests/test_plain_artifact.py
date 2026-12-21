"""ms-xy1.0: runs sunnypilot's plain artifact checks in their own process, on the pinned sunnypilot tinygrad."""
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[4]
CHECKS = ('round_trip_matches_jit', 'replay_check_catches_a_changed_kernel',
          'cache_round_trip_holds_no_weights_and_is_rebuilt_when_stale', 'tinygrad_api_the_loader_reads')


def test_plain_artifact_checks(tmp_path):
  work = tmp_path / 'work'
  work.mkdir()
  env = os.environ | {'CARROT_BIG_MODEL_DIR': str(tmp_path / 'models'),
                      'PYTHONPATH': os.pathsep.join(filter(None, (str(ROOT), os.environ.get('PYTHONPATH'))))}
  result = subprocess.run([sys.executable, '-m', 'openpilot.sunnypilot.modeld_v2.tests.plain_artifact_checks', str(work)],
                          cwd=ROOT, env=env, capture_output=True, text=True, timeout=600)
  assert result.returncode == 0, result.stderr[-4000:]
  assert result.stdout.split('\n')[:len(CHECKS)] == [f'passed {name}' for name in CHECKS]
