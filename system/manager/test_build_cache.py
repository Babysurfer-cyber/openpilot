import os

from openpilot.system.manager.build import prune_build_cache


def _write_file(path, data, mtime):
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_bytes(data)
  os.utime(path, (mtime, mtime))
  return path


def test_cache_pruning_preserves_root_metadata(tmp_path):
  config = _write_file(tmp_path / "config", b'{"prefix_len": 2}', 1)
  tag = _write_file(tmp_path / "CACHEDIR.TAG", b"metadata", 2)
  old = _write_file(tmp_path / "AA" / "artifact", b"1234", 3)
  new = _write_file(tmp_path / "BB" / "artifact", b"5678", 4)

  prune_build_cache(tmp_path, 4)

  assert not old.exists()
  assert new.read_bytes() == b"5678"
  assert config.read_bytes() == b'{"prefix_len": 2}'
  assert tag.read_bytes() == b"metadata"


def test_cache_pruning_at_limit_keeps_artifacts(tmp_path):
  artifact = _write_file(tmp_path / "AA" / "artifact", b"1234", 1)
  prune_build_cache(tmp_path, 4)
  assert artifact.exists()


def test_cache_pruning_zero_budget_keeps_config(tmp_path):
  config = _write_file(tmp_path / "config", b'{"prefix_len": 2}', 1)
  artifact = _write_file(tmp_path / "AA" / "artifact", b"1234", 2)
  prune_build_cache(tmp_path, 0)
  assert not artifact.exists()
  assert config.exists()


def test_cache_pruning_missing_directory(tmp_path):
  missing = tmp_path / "missing"
  prune_build_cache(missing, 10)
  assert not missing.exists()
