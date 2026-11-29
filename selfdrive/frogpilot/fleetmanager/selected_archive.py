"""Select original Fleet Manager recordings for a bounded streaming ZIP download.

Filenames are fixed, and segment names must belong to the requested route.
This avoids transcoding multi-gigabyte video archives on the comma device.
"""
from __future__ import annotations

import os
import re

MEDIA_FILES = {
  "rlog": ("rlog.zst",),
  "qcamera": ("qcamera.ts",),
  "fcamera": ("fcamera.hevc",),
  "dcamera": ("dcamera.hevc",),
  "ecamera": ("ecamera.hevc",),
}
MAX_SELECTED_SEGMENTS = 120


def collect_selected_files(route: str, selected: list[str], available: list[str],
                           kind: str, log_root: str) -> list[tuple[str, str, str]]:
  """Return (segment, path, original filename) for selected, existing files.

  Every selected segment must belong to the route and be present in the
  current segment listing. Missing camera types and files cleaned up in the
  meantime are skipped. Fail if no files remain; never return an empty ZIP.
  """
  if kind != "all" and kind not in MEDIA_FILES:
    raise ValueError("Unknown recording type")
  if not 1 <= len(selected) <= MAX_SELECTED_SEGMENTS:
    raise ValueError(f"Select 1–{MAX_SELECTED_SEGMENTS} segments")
  pattern = re.compile(rf"^{re.escape(route)}--[0-9]+$")
  known = set(available)
  chosen = []
  seen = set()
  for segment in selected:
    if (not pattern.fullmatch(segment) or segment not in known):
      raise ValueError("Unknown or invalid segment")
    if segment not in seen:
      chosen.append(segment)
      seen.add(segment)
  chosen.sort(key=lambda segment: int(segment.rsplit("--", 1)[-1]))
  filenames = tuple(name for items in MEDIA_FILES.values() for name in items) if kind == "all" else MEDIA_FILES[kind]
  root = os.path.realpath(log_root)
  found = []
  for segment in chosen:
    for filename in filenames:
      path = os.path.join(root, segment, filename)
      # Only stream recording files inside the log root, even if a directory
      # was replaced by a symlink between the listing and this request.
      if os.path.commonpath((root, os.path.realpath(path))) != root:
        continue
      try:
        if os.path.isfile(path) and os.path.getsize(path) > 0:
          found.append((segment, path, filename))
      except OSError:
        # Files can vanish when the logger rotates old recordings.
        continue
  if not found:
    raise FileNotFoundError("No recordings of the selected type remain")
  return found
