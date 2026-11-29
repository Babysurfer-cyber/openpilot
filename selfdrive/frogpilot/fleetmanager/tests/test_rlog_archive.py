"""Regression checks for full-route rlog ZIP downloads."""

from io import BytesIO
import zipfile

from openpilot.selfdrive.frogpilot.fleetmanager.rlog_archive import stream_rlog_zip


ROUTE = "00000d3f--5a12c700c9"


def test_stream_rlogs_preserves_segments_and_bytes(tmp_path):
  segment_files = []
  for index, payload in [(0, b"original data 0"), (2, bytes.fromhex("28b52ffd") * 128)]:
    segment = f"{ROUTE}--{index}"
    folder = tmp_path / segment
    folder.mkdir()
    path = folder / "rlog.zst"
    path.write_bytes(payload)
    segment_files.append((segment, str(path)))

  archive_bytes = b"".join(stream_rlog_zip(segment_files, chunk_size=11))
  with zipfile.ZipFile(BytesIO(archive_bytes)) as archive:
    assert archive.namelist() == [f"{ROUTE}--0/rlog.zst", f"{ROUTE}--2/rlog.zst"]
    assert archive.read(f"{ROUTE}--0/rlog.zst") == b"original data 0"
    assert archive.read(f"{ROUTE}--2/rlog.zst") == bytes.fromhex("28b52ffd") * 128
    assert all(info.compress_type == zipfile.ZIP_STORED for info in archive.infolist())


def test_missing_file_is_skipped_without_breaking_archive(tmp_path):
  existing = tmp_path / "rlog.zst"
  existing.write_bytes(b"ok")
  segments = [(f"{ROUTE}--0", str(tmp_path / "missing.zst")),
              (f"{ROUTE}--1", str(existing))]
  with zipfile.ZipFile(BytesIO(b"".join(stream_rlog_zip(segments)))) as archive:
    assert archive.namelist() == [f"{ROUTE}--1/rlog.zst"]
    assert archive.read(f"{ROUTE}--1/rlog.zst") == b"ok"
