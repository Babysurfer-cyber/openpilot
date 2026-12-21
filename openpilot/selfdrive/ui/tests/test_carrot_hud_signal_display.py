"""Port of ms-xy selfdrive/ui/tests/test_signal_display.cc (Catch2 + Qt JSON reader)."""
import copy
import json
import math
from dataclasses import replace

import pytest

from openpilot.selfdrive.ui.carrot_hud.signal_display import (Color, Record, SignalDisplayReader, State, Track, parse,
                                                             reference_transform, source_box, supported_geometry)


def lamp(track_id=1, color=Color.red) -> Track:
  return Track(track_id, (600., 200., 650., 220.), color, color != Color.unknown, False)


def packet(timestamp=10., frame_id=200, tracks=None) -> Record:
  return Record("session-a", frame_id, timestamp, 1344, 760, tuple(tracks) if tracks is not None else (lamp(),))


def json_packet() -> dict:
  return {"version": 1, "stream": "road", "size": [1344, 760], "frame_id": 200, "timestamp": 10.,
          "session": "session-a",
          "tracks": [{"id": 1, "box": [600, 200, 650, 220], "raw": "red", "state": "red", "age": 0}]}


def write(path, obj) -> None:
  path.write_text(json.dumps(obj, separators=(",", ":")))


def test_capture_time_bounds_repeated_packets_and_unknown_color():
  state = State()
  record = packet()
  state.update(record, 10.1)
  assert state.color(10.1) == Color.red
  assert not state.held(10.1)
  state.update(record, 10.5)
  assert state.held(10.5)
  record = packet(11., 220, [lamp(1, Color.unknown)])
  state.update(record, 11.1)
  assert state.color(11.1) == Color.red
  assert state.held(11.1)
  assert state.tracks(11.1, 220, 11.1, 1344, 760, False)[0].held
  assert state.color(12.01) == Color.unknown
  state.update(record, 12.1)
  assert state.color(12.1) == Color.unknown
  assert not state.visible(13.01)


def test_fresh_red_green_and_mixed_replace_previous_colors():
  state = State()
  state.update(packet(), 10.1)
  state.update(packet(10.2, 204, [lamp(1, Color.green)]), 10.25)
  assert state.color(10.25) == Color.green
  assert not state.held(10.25)
  state.update(packet(10.3, 206, [lamp(1, Color.green), lamp(2, Color.red)]), 10.35)
  assert state.color(10.35) == Color.mixed


@pytest.mark.parametrize("change", [
  {"session": "session-b", "timestamp": 10.2},  # session change
  {"frame_id": 199, "timestamp": 10.2},         # frame reversal
  {"timestamp": 9.9},                           # capture reversal
])
def test_reset_rejects_time_reversal_session_changes_and_invalid_packets(change):
  state = State()
  state.update(packet(), 10.1)
  record = replace(packet(), **change, tracks=())
  state.update(record, 10.3)
  assert state.color(10.3) == Color.unknown
  state.update(replace(record, timestamp=math.nan), 10.3)
  assert not state.visible(10.3)
  state.update(packet(timestamp=11.), 10.3)
  assert not state.visible(10.3)


def test_boxes_require_a_fresh_matching_road_camera_and_geometry():
  state = State()
  state.update(packet(), 10.1)
  assert len(state.tracks(10.1, 200, 10.1, 1344, 760, False)) == 1
  assert state.tracks(10.1, 200, 10.1, 1344, 760, True) == []
  assert state.tracks(10.1, 200, 10.1, 1928, 1208, False) == []
  assert state.tracks(10.5, 200, 10.1, 1344, 760, False) == []
  assert state.tracks(10.1, 200, 10.2, 1344, 760, False) == []
  assert state.tracks(10.1, 241, 10.1, 1344, 760, False) == []
  held = state.tracks(10.5, 210, 10.5, 1344, 760, False)
  assert len(held) == 1
  assert held[0].held
  assert not held[0].confirmed
  assert state.tracks(12.01, 240, 12.01, 1344, 760, False) == []


def test_identity_handoff_preserves_bounded_ui_color_only():
  state = State()
  state.update(packet(), 10.1)
  state.update(packet(10.2, 204, [lamp(2, Color.unknown)]), 10.25)
  boxes = state.tracks(10.25, 204, 10.25, 1344, 760, False)
  assert len(boxes) == 1
  assert boxes[0].id == 2
  assert boxes[0].color == Color.red
  assert boxes[0].held
  assert not boxes[0].confirmed
  assert state.color(12.01) == Color.unknown


def test_tracks_bounded_and_newest_first():
  state = State()
  for i in range(25):
    x = 10. + i * 50.
    if x + 20. > 1344:
      break
    state.update(packet(10. + i * .01, 200 + i, [Track(100 + i, (x, 100., x + 20., 120.), Color.red, True)]),
                 10. + i * .01)
  boxes = state.tracks(10.25, 224, 10.25, 1344, 760, False)
  assert 0 < len(boxes) <= 20
  assert [b.id for b in boxes] == sorted((b.id for b in boxes), reverse=True)


def test_inverse_crop_maps_the_reference_centre_and_full_width():
  assert source_box(lamp(), 1344, 760) == lamp().box
  raw = source_box(Track(1, (0., 0., 1344., 760.)), 1928, 1208)
  assert raw[0] == pytest.approx(0.)
  assert raw[2] == pytest.approx(1928.)
  assert (raw[1] + raw[3]) / 2. == pytest.approx(604.)
  assert raw[1] > 0.
  assert raw[3] < 1208.
  t = reference_transform(1928, 1208)
  assert raw[1] * t[0] + t[2] == pytest.approx(0., abs=1e-9)
  assert raw[3] * t[0] + t[2] == pytest.approx(760.)
  assert not supported_geometry(2688, 1520)


def _too_many_tracks(record):
  record["tracks"] = [{} for _ in range(21)]


@pytest.mark.parametrize("mutate", [
  lambda r: r.update(timestamp=12.),             # future
  lambda r: r.update(timestamp=7.),              # expired
  lambda r: r.update(extra="a" * 9000),          # oversize
  lambda r: r.update(stream="wideRoad"),         # wrong stream
  lambda r: r.update(size=[1928, 1208]),         # wrong dimensions
  lambda r: r.pop("session"),                    # missing session
  lambda r: r.update(frame_id=-1),               # bad frame
  lambda r: r.update(frame_id=200.5),            # fractional frame
  lambda r: r.update(tracks="invalid"),          # nonlist tracks
  _too_many_tracks,                              # too many tracks
  lambda r: r.update(version=True),              # a JSON bool is not a number
  lambda r: r.update(timestamp="10"),            # a string is not a number
])
def test_reader_rejects_malformed_stale_and_oversize_input(tmp_path, mutate):
  path = tmp_path / "display.json"
  reader = SignalDisplayReader(str(path))
  record = json_packet()
  write(path, record)
  assert reader.read(True, 10.1).color(10.1) == Color.red
  mutate(record)
  write(path, record)
  result = reader.read(True, 10.2)
  assert not result.visible(10.2)
  assert result.color(10.2) == Color.unknown


def test_reader_rejects_non_json_and_non_finite_constants(tmp_path):
  path = tmp_path / "display.json"
  reader = SignalDisplayReader(str(path))
  for text in ("not json", "[]", json.dumps(json_packet()).replace("10.0", "NaN"), "\xff"):
    path.write_bytes(text.encode("latin-1") if text == "\xff" else text.encode())
    assert not reader.read(True, 10.1).visible(10.1)
    reader = SignalDisplayReader(str(path))
  assert parse(b'{"version": 1') is None


def test_reader_skips_bad_tracks_but_keeps_the_packet():
  record = json_packet()
  good = record["tracks"][0]
  record["tracks"] = [
    good,
    dict(good),                                   # duplicate id: skipped
    {**good, "id": 2, "age": 1},                  # not a current observation: skipped
    {**good, "id": 3, "box": [600, 200, 650]},    # wrong box: skipped
    {**good, "id": 4, "box": [700, 200, 650, 220]},  # inverted box: skipped
    {**good, "id": 5, "raw": "green", "state": "unknown"},  # unconfirmed green
    "not a track",
  ]
  parsed = parse(json.dumps(record).encode())
  assert parsed is not None
  assert [t.id for t in parsed.tracks] == [1, 5]
  assert parsed.tracks[0].color == Color.red and parsed.tracks[0].confirmed
  assert parsed.tracks[1].color == Color.green and not parsed.tracks[1].confirmed


def test_geometry_metadata_must_match_the_actual_producer_transform(tmp_path):
  path = tmp_path / "display.json"
  reader = SignalDisplayReader(str(path))
  record = json_packet()
  record["source_size"] = [1928, 1208]
  record["reference_transform"] = list(reference_transform(1928, 1208))
  write(path, record)
  assert reader.read(True, 10.1).record.source_width == 1928
  assert len(reader.read(True, 10.1).tracks(10.1, 200, 10.1, 1928, 1208, False)) == 1
  record = copy.deepcopy(record)
  record["reference_transform"] = [1., 0., 0.]
  write(path, record)
  assert not reader.read(True, 10.2).visible(10.2)


def test_disabled_mode_never_consumes_an_old_observation(tmp_path):
  path = tmp_path / "display.json"
  reader = SignalDisplayReader(str(path))
  write(path, json_packet())
  assert not reader.read(False, 10.1).visible(10.1)
  assert reader.read(True, 10.2).color(10.2) == Color.red
  assert not reader.read(False, 10.3).visible(10.3)
  assert reader.read(False, 10.3).color(10.3) == Color.unknown
  assert not reader.read(True, 12.1).visible(12.1)


def test_missing_file_and_poll_interval(tmp_path):
  path = tmp_path / "display.json"
  reader = SignalDisplayReader(str(path))
  assert not reader.read(True, 10.1).visible(10.1)
  write(path, json_packet())
  assert not reader.read(True, 10.12).visible(10.12)  # next poll is 50 ms after the last
  assert reader.read(True, 10.16).visible(10.16)
  path.unlink()
  assert not reader.read(True, 10.22).visible(10.22)


def test_identity_handoff_needs_half_overlap_with_one_old_box():
  def shifted(track_id, dx, color):
    return Track(track_id, (600. + dx, 200., 650. + dx, 220.), color, color != Color.unknown, False)
  # IoU of a 50 px box shifted by 12 px is 38/62 (0.61): the replacement ID inherits the color.
  state = State()
  state.update(packet(), 10.1)
  state.update(packet(10.2, 204, [shifted(2, 12., Color.unknown)]), 10.25)
  assert state.tracks(10.25, 204, 10.25, 1344, 760, False)[0].color == Color.red
  # Shifted by 20 px the IoU is 30/70 (0.43): a different housing keeps its own unknown color.
  state = State()
  state.update(packet(), 10.1)
  state.update(packet(10.2, 204, [shifted(2, 20., Color.unknown)]), 10.25)
  boxes = state.tracks(10.25, 204, 10.25, 1344, 760, False)
  assert [b.color for b in boxes if b.id == 2] == [Color.unknown]


def test_reader_clock_going_back_rereads(tmp_path):
  path = tmp_path / "display.json"
  reader = SignalDisplayReader(str(path))
  write(path, json_packet())
  assert reader.read(True, 10.2).color(10.2) == Color.red
  record = json_packet()
  record.update(timestamp=9.95, tracks=[{**record["tracks"][0], "raw": "green", "state": "green"}])
  write(path, record)
  # The monotonic clock went back (UI restart of the clock source): the old state and poll time are dropped.
  assert reader.read(True, 10.0).color(10.0) == Color.green
