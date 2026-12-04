#!/usr/bin/env python3
"""Review a calibrated passive SPAS direction capture at the EV6 M18-S branch."""

import argparse
import json
import re
from bisect import bisect_right
from collections import Counter
from itertools import pairwise
from pathlib import Path

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from openpilot.tools.lib.ev6_spas_topology import STOCK_SPAS_LENGTHS


SPAS1 = 0x165
SPAS2 = 0x16A
MIN_SAMPLES = 10
MAX_GAP_NS = 100_000_000
CAPTURE_SCHEMA = {
  "type": "capture",
  "format": "ev6-m18-source-v1",
  "capture_point": "M18-S",
  "method": "passive_directional",
  "clock": "shared_monotonic",
  "phase": "post_arbitration_pre_ack",
}
ATTESTATIONS = ("intact_wiring", "orientation_verified", "calibration_verified")
FRAME_KEYS = {"type", "time_ns", "can_id", "data_hex", "direction", "margin_ps"}
END_KEYS = {"type", "frame_count", "dropped_frames"}
DIRECTIONS = ("from_module", "toward_module", "unknown")


def _unique_object(pairs):
  result = dict(pairs)
  if len(result) != len(pairs):
    raise ValueError("duplicate JSON field")
  return result


def _records(lines):
  for line_number, line in enumerate(lines, start=1):
    if line.strip():
      try:
        row = json.loads(line, object_pairs_hook=_unique_object)
      except ValueError as exc:
        raise ValueError(f"line {line_number}: invalid JSON record") from exc
      if not isinstance(row, dict):
        raise ValueError(f"line {line_number}: expected an object")
      yield line_number, row


def _is_nonnegative_int(value):
  return type(value) is int and value >= 0


def _read_capture(lines):
  records = _records(lines)
  _, header = next(records, (0, {}))
  if (header.keys() != (CAPTURE_SCHEMA.keys() | set(ATTESTATIONS)) or
      any(header[key] != value for key, value in CAPTURE_SCHEMA.items()) or
      any(type(header[key]) is not bool for key in ATTESTATIONS)):
    raise ValueError("expected an ev6-m18-source-v1 calibrated passive capture header")

  frames = {address: [] for address in STOCK_SPAS_LENGTHS}
  end = None
  previous_time = 0
  for line_number, row in records:
    if end is not None:
      raise ValueError(f"line {line_number}: records after the end marker")
    if row.get("type") == "end":
      if row.keys() != END_KEYS or not all(_is_nonnegative_int(row[key]) for key in ("frame_count", "dropped_frames")):
        raise ValueError(f"line {line_number}: invalid end record")
      end = row
      continue
    if row.get("type") != "frame" or row.keys() != FRAME_KEYS:
      raise ValueError(f"line {line_number}: invalid frame record fields")
    now, address, data_hex, direction, margin = (row[key] for key in ("time_ns", "can_id", "data_hex", "direction", "margin_ps"))
    if type(now) is not int or now <= previous_time:
      raise ValueError(f"line {line_number}: timestamps must be positive and strictly increasing")
    if type(address) is not int or address not in STOCK_SPAS_LENGTHS:
      raise ValueError(f"line {line_number}: expected a decimal SPAS1 or SPAS2 CAN ID")
    if not isinstance(data_hex, str) or len(data_hex) != 2 * STOCK_SPAS_LENGTHS[address] or re.fullmatch(r"[0-9A-Fa-f]+", data_hex) is None:
      raise ValueError(f"line {line_number}: payload does not have the expected SPAS hex length")
    if direction not in DIRECTIONS or not _is_nonnegative_int(margin):
      raise ValueError(f"line {line_number}: invalid direction label or margin")
    frames[address].append((now, bytes.fromhex(data_hex), direction if margin > 0 else "unknown"))
    previous_time = now
  if end is None:
    raise ValueError("missing end record; capture may be truncated")
  return header, frames, end


def _summarize_frames(address, frames):
  directions = Counter(direction for _, _, direction in frames)
  crc_errors = sum(int.from_bytes(data[:2], "little") != hkg_can_fd_checksum(address, None, data) for _, data, _ in frames)
  discontinuities = sum(now - prev_time > MAX_GAP_NS or data[2] != (prev_data[2] + 1) % 256
                        for (prev_time, prev_data, _), (now, data, _) in pairwise(frames))
  return {"frames": len(frames), "from_module": directions["from_module"], "toward_module": directions["toward_module"],
          "unresolved": directions["unknown"], "crc_errors": crc_errors, "discontinuities": discontinuities}


def _covered_onsets(frames):
  spas1_times = [now for now, _, _ in frames[SPAS1]]
  onsets = Counter()
  for (_, before, _), (now, data, _) in pairwise(frames[SPAS2]):
    direction = {3: "left", 4: "right"}.get(data[16] >> 5)
    if before[16] >> 5 != 0 or direction is None:
      continue
    following = bisect_right(spas1_times, now)
    if (0 < following < len(spas1_times) and now - spas1_times[following - 1] <= MAX_GAP_NS and
        spas1_times[following] - now <= MAX_GAP_NS):
      onsets[direction] += 1
  return {name: onsets[name] for name in ("left", "right")}


def analyze_capture(lines):
  """Check capture consistency and report direction supported by its declared measurement."""
  header, frames, end = _read_capture(lines)
  streams = {hex(address): _summarize_frames(address, rows) for address, rows in frames.items()}
  issues = []
  if not all(header[key] for key in ATTESTATIONS):
    issues.append("incomplete_attestation")
  if end["dropped_frames"] or end["frame_count"] != sum(stream["frames"] for stream in streams.values()):
    issues.append("capture_loss")
  for address, stream in streams.items():
    if stream["frames"] < MIN_SAMPLES:
      issues.append(f"{address}:insufficient_frames")
    for name in ("toward_module", "unresolved", "crc_errors", "discontinuities"):
      if stream[name]:
        issues.append(f"{address}:{name}")
  onsets = {"left": 0, "right": 0} if issues else _covered_onsets(frames)
  if not issues and not any(onsets.values()):
    issues.append("no_covered_oem_onset")
  return {"status": "inconclusive" if issues else "supports_module_direction", "issues": issues, "streams": streams,
          "onsets": onsets}


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("capture", type=Path, help="a local ev6-m18-source-v1 JSONL file exported from a directional instrument")
  args = parser.parse_args()
  try:
    with args.capture.open(encoding="utf-8") as capture:
      report = analyze_capture(capture)
  except (OSError, ValueError) as exc:
    parser.error(str(exc))
  print(json.dumps(report, indent=2))
  return 0 if report["status"] == "supports_module_direction" else 1


if __name__ == "__main__":
  raise SystemExit(main())
