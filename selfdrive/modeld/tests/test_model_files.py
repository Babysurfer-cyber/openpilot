"""File-layout tests; no model execution or vehicle access."""
from pathlib import Path

import pytest

from openpilot.selfdrive.modeld.model_files import model_names


def populate(base: Path, names: list[str], compiled: bool) -> None:
  suffixes = ("_tinygrad.pkl", "_metadata.pkl") if compiled else (".onnx",)
  for name in names:
    for suffix in suffixes:
      (base / (name + suffix)).write_bytes(b"fixture")


@pytest.mark.parametrize("compiled", [False, True])
@pytest.mark.parametrize("policy", ["driving_policy", "driving_on_policy"])
def test_legacy_and_on_policy_layout(tmp_path, compiled, policy):
  names = ["driving_vision", policy]
  populate(tmp_path, names, compiled)
  assert model_names(tmp_path, compiled=compiled) == names
  assert model_names(tmp_path, compiled=compiled, require_off_policy=True) == []


@pytest.mark.parametrize("compiled", [False, True])
def test_opv7_layout_and_missing_or_empty_files(tmp_path, compiled):
  names = ["driving_vision", "driving_on_policy", "driving_off_policy"]
  populate(tmp_path, names, compiled)
  assert model_names(tmp_path, compiled=compiled, require_off_policy=True) == names
  suffix = "_metadata.pkl" if compiled else ".onnx"
  p = tmp_path / ("driving_off_policy" + suffix)
  p.write_bytes(b"")
  assert model_names(tmp_path, compiled=compiled) == []
  p.unlink()
  assert model_names(tmp_path, compiled=compiled, require_off_policy=True) == []


def test_no_cross_pair_or_empty_policy(tmp_path):
  populate(tmp_path, ["driving_vision"], True)
  (tmp_path / "driving_on_policy_tinygrad.pkl").write_bytes(b"fixture")
  (tmp_path / "driving_policy_metadata.pkl").write_bytes(b"fixture")
  assert model_names(tmp_path, compiled=True) == []


def test_complete_on_policy_preferred(tmp_path):
  populate(tmp_path, ["driving_vision", "driving_policy", "driving_on_policy"], True)
  assert model_names(tmp_path, compiled=True) == ["driving_vision", "driving_on_policy"]


def test_off_policy_source_without_compiled_pair_rejected(tmp_path):
  populate(tmp_path, ["driving_vision", "driving_on_policy"], True)
  (tmp_path / "driving_off_policy.onnx").write_bytes(b"fixture")
  assert model_names(tmp_path, compiled=True) == []
