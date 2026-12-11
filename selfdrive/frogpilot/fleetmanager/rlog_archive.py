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


def stream_selected_zip(segment_files, chunk_size=512 * 1024):
  """Stream an archive of (safe segment, absolute path, original filename).

  Video files (.hevc/.ts) and rlogs (.zst) are stored without re-encoding.
  ZIP64 allows recordings larger than 4 GiB. No temporary ZIP is written.
  """
  output = _ZipOutput()
  with zipfile.ZipFile(output, mode="w", compression=zipfile.ZIP_STORED, allowZip64=True) as archive:
    for segment, path, filename in segment_files:
      try:
        source = open(path, "rb")
      except FileNotFoundError:
        # A recording can disappear when the logger rotates old segments.
        continue
      with source:
        with archive.open(f"{segment}/{filename}", mode="w", force_zip64=True) as member:
          for data in iter(lambda source=source: source.read(chunk_size), b""):
            member.write(data)
            yield from output.drain()
        yield from output.drain()
  yield from output.drain()


def stream_rlog_zip(segment_files, chunk_size=512 * 1024):
  """Preserve existing whole-route rlog ZIP download API."""
  yield from stream_selected_zip(((segment, path, "rlog.zst") for segment, path in segment_files),
                                 chunk_size=chunk_size)
