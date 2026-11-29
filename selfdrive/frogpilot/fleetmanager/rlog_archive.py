"""Stream route rlog files into one ZIP without writing a temporary archive.

Each segment keeps its original rlog.zst bytes (already zstd-compressed),
so the resulting archive is easy to inspect and does not waste CPU compressing.
"""

import zipfile


class _ZipOutput:
  """Collect only the output written since the last response chunk."""

  def __init__(self):
    self._chunks = []

  def write(self, data):
    if data:
      self._chunks.append(data)
    return len(data)

  def flush(self):
    pass

  def drain(self):
    chunks, self._chunks = self._chunks, []
    return chunks


def stream_rlog_zip(segment_files, chunk_size=512 * 1024):
  """Yield a ZIP with ``<segment>/rlog.zst`` for every available segment.

  ``segment_files`` is an iterable of (safe segment name, absolute file path).
  Callers validate route IDs and select the available files before streaming.
  The ZIP uses stored entries because .zst files are compressed already.
  """
  output = _ZipOutput()
  with zipfile.ZipFile(output, mode="w", compression=zipfile.ZIP_STORED, allowZip64=True) as archive:
    for segment, path in segment_files:
      try:
        source = open(path, "rb")
      except FileNotFoundError:
        # Storage cleanup may remove a segment after the route was listed.
        continue
      with source:
        with archive.open(f"{segment}/rlog.zst", mode="w", force_zip64=True) as member:
          for data in iter(lambda: source.read(chunk_size), b""):
            member.write(data)
            yield from output.drain()
        yield from output.drain()
  yield from output.drain()
