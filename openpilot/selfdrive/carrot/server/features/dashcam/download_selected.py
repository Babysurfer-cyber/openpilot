"""List and stream the original files of picked dashcam segments as one ZIP.

A phone can open a ZIP without another app, unlike the TAR of the time-range
download. Recordings are stored, not compressed: they are compressed already.
"""

import asyncio
from collections.abc import Iterator
from datetime import datetime
from pathlib import Path
import re
import struct
from typing import BinaryIO
import zipfile
import zlib

from aiohttp import web

from .downloads import ARTIFACTS, CHUNK_SIZE, DOWNLOAD_HEADERS, KST, SEGMENT_NAME, _open_recording, _recorded_artifacts, _stream_bytes


MAX_SEGMENTS = 2000
SEGMENT_RANGE = re.compile(r"([0-9]{1,6})(?:-([0-9]{1,6}))?")
ZIP32_LIMIT = 0xFFFFFFFF
ZIP16_LIMIT = 0xFFFF


def _selected_segments(request: web.Request) -> tuple[str, list[int]]:
  """Read a route and its segment numbers. "0-5,9" keeps a long selection short enough for a link."""
  route = request.query.get("route", "")
  if not SEGMENT_NAME.fullmatch(f"{route}--0"):
    raise web.HTTPBadRequest(text="bad route name")
  numbers: set[int] = set()
  for part in request.query.get("segments", "").split(","):
    match = SEGMENT_RANGE.fullmatch(part)
    if match is None:
      raise web.HTTPBadRequest(text="invalid segment numbers")
    first = int(match[1])
    last = int(match[2] or first)
    if first > last:
      raise web.HTTPBadRequest(text="invalid segment numbers")
    # Look at the range before listing it, so a huge one costs nothing.
    if last - first < MAX_SEGMENTS:
      numbers.update(range(first, last + 1))
    if last - first >= MAX_SEGMENTS or len(numbers) > MAX_SEGMENTS:
      raise web.HTTPBadRequest(text="too many segments")
  return route, sorted(numbers)


def _selected_files(route: str, numbers: list[int], kinds: tuple[str, ...]) -> Iterator[tuple[str, str, Path, int]]:
  for number in numbers:
    segment = f"{route}--{number}"
    for kind, (path, size) in _recorded_artifacts(segment, kinds).items():
      yield segment, kind, path, size


async def preview_selected(request: web.Request) -> web.Response:
  route, numbers = _selected_segments(request)

  def count() -> dict[str, dict[str, int]]:
    totals = {kind: {"files": 0, "bytes": 0} for kind in ARTIFACTS}
    for _, kind, _, size in _selected_files(route, numbers, tuple(ARTIFACTS)):
      totals[kind]["files"] += 1
      totals[kind]["bytes"] += size
    return totals

  return web.json_response({"segments": len(numbers), "kinds": await asyncio.to_thread(count)}, headers=DOWNLOAD_HEADERS)


def _zip_member(name: str, size: int, mtime: float = 0, crc: int = 0) -> zipfile.ZipInfo:
  # ZIP dates start in 1980. The device clock can be wrong before it syncs.
  modified = datetime.fromtimestamp(max(mtime, 0), KST).timetuple()[:6]
  member = zipfile.ZipInfo(name, max(modified, (1980, 1, 1, 0, 0, 0)))
  member.file_size = member.compress_size = size
  member.CRC = crc
  return member


def _zip_header(member: zipfile.ZipInfo) -> bytes:
  # Sizes and CRC go in front of the data. Some phone apps cannot read a stored
  # member that only gets them behind it.
  return member.FileHeader(zip64=False)


def _zip_directory(members: list[tuple[zipfile.ZipInfo, int]], start: int) -> bytes:
  directory = bytearray()
  for member, offset in members:
    name = member.filename.encode("ascii")
    year, month, day, hour, minute, second = member.date_time
    large = offset >= ZIP32_LIMIT
    extra = struct.pack("<HHQ", 1, 8, offset) if large else b""
    version = zipfile.ZIP64_VERSION if large else zipfile.DEFAULT_VERSION
    directory += struct.pack(
      "<4s4B4HL2L5H2L", b"PK\x01\x02", version, 3, version, 0, 0, zipfile.ZIP_STORED,
      hour << 11 | minute << 5 | second // 2, (year - 1980) << 9 | month << 5 | day,
      member.CRC, member.compress_size, member.file_size, len(name), len(extra), 0, 0, 0,
      0o644 << 16, ZIP32_LIMIT if large else offset,
    ) + name + extra
  count, size = len(members), len(directory)
  if start >= ZIP32_LIMIT or count >= ZIP16_LIMIT:
    end = start + size
    directory += struct.pack("<4sQ2H2L4Q", b"PK\x06\x06", 44, 45, 45, 0, 0, count, count, size, start)
    directory += struct.pack("<4sLQL", b"PK\x06\x07", 0, end, 1)
  directory += struct.pack(
    "<4s4H2LH", b"PK\x05\x06", 0, 0, min(count, ZIP16_LIMIT), min(count, ZIP16_LIMIT), size, min(start, ZIP32_LIMIT), 0,
  )
  return bytes(directory)


def _zip_length(files: list[tuple[str, Path, int]]) -> int:
  members = []
  offset = 0
  for name, _, size in files:
    member = _zip_member(name, size)
    members.append((member, offset))
    offset += len(_zip_header(member)) + size
  return offset + len(_zip_directory(members, offset))


def _checksum(file: BinaryIO, size: int) -> int:
  crc = 0
  while size and (data := file.read(min(CHUNK_SIZE, size))):
    crc = zlib.crc32(data, crc)
    size -= len(data)
  if size:
    raise OSError("recording truncated during download")
  file.seek(0)
  return crc


async def download_selected(request: web.Request) -> web.StreamResponse:
  route, numbers = _selected_segments(request)
  requested = set(request.query.getall("kind", ()))
  if not requested or requested.difference(ARTIFACTS):
    raise web.HTTPBadRequest(text="choose a file type")
  kinds = tuple(kind for kind in ARTIFACTS if kind in requested)
  # The same names as single downloads, so files stay apart after unpacking.
  files = [
    (f"{segment}--{path.name}", path, size)
    for segment, _, path, size in await asyncio.to_thread(lambda: list(_selected_files(route, numbers, kinds)))
  ]
  if not files:
    raise web.HTTPNotFound(text="no recordings available for these segments")

  span = f"{numbers[0]}" if len(numbers) == 1 else f"{numbers[0]}-{numbers[-1]}"
  response = web.StreamResponse(headers={
    **DOWNLOAD_HEADERS,
    "Content-Type": "application/zip",
    "Content-Disposition": f'attachment; filename="{route}--{span}.zip"',
  })
  # Lets the browser show progress. It also makes a download that loses a file
  # on the way fail there instead of ending as a ZIP with a missing segment.
  response.content_length = _zip_length(files)
  await response.prepare(request)
  members = []
  offset = 0
  for name, path, size in files:
    file, details = await asyncio.to_thread(_open_recording, path)
    with file:
      if details.st_size != size:
        raise OSError("recording changed during download")
      member = _zip_member(name, size, details.st_mtime, await asyncio.to_thread(_checksum, file, size))
      header = _zip_header(member)
      await response.write(header)
      await _stream_bytes(response, file, size)
    members.append((member, offset))
    offset += len(header) + size
  await response.write(_zip_directory(members, offset))
  return response
