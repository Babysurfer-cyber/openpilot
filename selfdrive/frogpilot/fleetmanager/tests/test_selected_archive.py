"""Regression tests for selected Fleet Manager segment ZIP downloads."""
from io import BytesIO
import zipfile

import pytest

from openpilot.selfdrive.frogpilot.fleetmanager.rlog_archive import stream_selected_zip
from openpilot.selfdrive.frogpilot.fleetmanager.selected_archive import (
  MAX_SELECTED_SEGMENTS, collect_selected_files,
)


ROUTE = "00000d6a--3aee6e7b2b"


def _write(root, number, name, data):
  folder = root / f"{ROUTE}--{number}"
  folder.mkdir(exist_ok=True)
  (folder / name).write_bytes(data)


def test_selected_rlog_zip_only_contains_checked_segments(tmp_path):
  for num in (0, 1, 2):
    _write(tmp_path, num, "rlog.zst", f"zstd #{num}".encode())
  known = [f"{ROUTE}--{i}" for i in (0, 1, 2)]
  selected = [known[2], known[0]]
  files = collect_selected_files(ROUTE, selected, known, "rlog", str(tmp_path))
  archive = BytesIO(b"".join(stream_selected_zip(files, chunk_size=3)))
  with zipfile.ZipFile(archive) as z:
    assert z.namelist() == [f"{ROUTE}--0/rlog.zst", f"{ROUTE}--2/rlog.zst"]
    assert z.read(f"{ROUTE}--2/rlog.zst") == b"zstd #2"
    assert all(member.compress_type == zipfile.ZIP_STORED for member in z.infolist())


def test_selected_video_zip_preserves_original_files(tmp_path):
  _write(tmp_path, 0, "fcamera.hevc", b"camera-0")
  _write(tmp_path, 1, "fcamera.hevc", b"camera-1")
  _write(tmp_path, 0, "qcamera.ts", b"qcamera-0")
  known = [f"{ROUTE}--0", f"{ROUTE}--1"]
  files = collect_selected_files(ROUTE, known, known, "fcamera", str(tmp_path))
  with zipfile.ZipFile(BytesIO(b"".join(stream_selected_zip(files)))) as archive:
    assert archive.namelist() == [f"{ROUTE}--0/fcamera.hevc", f"{ROUTE}--1/fcamera.hevc"]
    assert archive.read(f"{ROUTE}--0/fcamera.hevc") == b"camera-0"
  all_files = collect_selected_files(ROUTE, known, known, "all", str(tmp_path))
  with zipfile.ZipFile(BytesIO(b"".join(stream_selected_zip(all_files)))) as archive:
    assert len(archive.namelist()) == 3
    assert f"{ROUTE}--0/qcamera.ts" in archive.namelist()


def test_missing_camera_file_is_skipped(tmp_path):
  _write(tmp_path, 0, "dcamera.hevc", b"data")
  known = [f"{ROUTE}--0", f"{ROUTE}--1"]
  files = collect_selected_files(ROUTE, known, known, "dcamera", str(tmp_path))
  assert [f[0] for f in files] == [known[0]]
  with pytest.raises(FileNotFoundError):
    collect_selected_files(ROUTE, known, known, "ecamera", str(tmp_path))


@pytest.mark.parametrize("selected", [
  [],
  ["../etc/passwd"],
  ["another-route--0"],
  [f"{ROUTE}--999"],
  [f"{ROUTE}--0/../../passwd"],
  [f"{ROUTE}--０"],  # Unicode digit should be rejected, ASCII-only identifiers.
  [f"{ROUTE}--0"] * (MAX_SELECTED_SEGMENTS + 1),
])
def test_invalid_selection_is_rejected(tmp_path, selected):
  with pytest.raises(ValueError):
    collect_selected_files(ROUTE, selected, [f"{ROUTE}--0"], "rlog", str(tmp_path))


def test_invalid_media_type_is_rejected(tmp_path):
  with pytest.raises(ValueError):
    collect_selected_files(ROUTE, [f"{ROUTE}--0"], [f"{ROUTE}--0"], "../rlog", str(tmp_path))


def test_duplicated_checkbox_entries_do_not_duplicate_zip_members(tmp_path):
  _write(tmp_path, 0, "rlog.zst", b"test")
  segment = f"{ROUTE}--0"
  files = collect_selected_files(ROUTE, [segment, segment], [segment], "rlog", str(tmp_path))
  assert len(files) == 1


def test_symlink_cannot_read_outside_log_directory(tmp_path):
  root = tmp_path / "log"
  root.mkdir()
  outside = tmp_path / "private"
  outside.mkdir()
  (outside / "rlog.zst").write_bytes(b"secret")
  (root / f"{ROUTE}--0").symlink_to(outside, target_is_directory=True)
  with pytest.raises(FileNotFoundError):
    collect_selected_files(ROUTE, [f"{ROUTE}--0"], [f"{ROUTE}--0"], "rlog", str(root))


def test_missing_file_after_listing_yields_valid_zip(tmp_path):
  segment = f"{ROUTE}--0"
  missing = str(tmp_path / segment / "rlog.zst")
  existing = tmp_path / "qcamera.ts"
  existing.write_bytes(b"ok")
  files = [(segment, missing, "rlog.zst"), (segment, str(existing), "qcamera.ts")]
  with zipfile.ZipFile(BytesIO(b"".join(stream_selected_zip(files)))) as archive:
    assert archive.namelist() == [f"{segment}/qcamera.ts"]
    assert archive.read(f"{segment}/qcamera.ts") == b"ok"
