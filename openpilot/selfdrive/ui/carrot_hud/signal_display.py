"""Road-camera traffic-light boxes for the UI (ms-xy signal_display.h / signal_display.cc).

Observation-only display state read from /dev/shm/carrot_signal_display.json, written by
selfdrive/carrot/signal_display.py. None of this memory is a control input.
"""
import json
import math
from dataclasses import dataclass, field, replace
from enum import IntEnum

FRESH_AGE = .35
DISPLAY_HOLD = 2.
CAMERA_SKEW = .25
REFERENCE_WIDTH = 1344
REFERENCE_HEIGHT = 760
MAX_TRACKS = 20
MAX_BYTES = 8192
UINT32_MAX = 0xFFFFFFFF
DEFAULT_PATH = "/dev/shm/carrot_signal_display.json"


class Color(IntEnum):
  unknown = 0
  red = 1
  green = 2
  mixed = 3


@dataclass(frozen=True)
class Track:
  id: int = 0
  box: tuple[float, float, float, float] = (0., 0., 0., 0.)
  color: Color = Color.unknown
  confirmed: bool = False
  held: bool = False


@dataclass(frozen=True)
class Record:
  session: str = ""
  frame_id: int = 0
  timestamp: float = -math.inf
  source_width: int = REFERENCE_WIDTH
  source_height: int = REFERENCE_HEIGHT
  tracks: tuple[Track, ...] = field(default_factory=tuple)


def supported_geometry(width: int, height: int) -> bool:
  return (width == REFERENCE_WIDTH and height == REFERENCE_HEIGHT) or (width == 1928 and height == 1208)


def reference_transform(width: int, height: int) -> tuple[float, float, float]:
  scale = REFERENCE_WIDTH / width
  return scale, 0., (REFERENCE_HEIGHT - height * scale) / 2.


def source_box(track: Track, width: int, height: int) -> tuple[float, float, float, float]:
  """The track's reference-space box mapped back into the camera frame of width x height."""
  s, ox, oy = reference_transform(width, height)
  b = track.box
  return (b[0] - ox) / s, (b[1] - oy) / s, (b[2] - ox) / s, (b[3] - oy) / s


def valid_record(record: Record, now: float) -> bool:
  if not math.isfinite(now) or not math.isfinite(record.timestamp):
    return False
  age = now - record.timestamp
  return (0 <= age <= DISPLAY_HOLD and bool(record.session) and len(record.session.encode()) <= 256 and
          supported_geometry(record.source_width, record.source_height) and len(record.tracks) <= MAX_TRACKS)


def valid_track(track: Track) -> bool:
  b = track.box
  return (0 < track.id < 1000000 and len(b) == 4 and all(math.isfinite(x) for x in b) and
          0 <= b[0] < b[2] <= REFERENCE_WIDTH and 0 <= b[1] < b[3] <= REFERENCE_HEIGHT)


def intersection_over_union(a: Track, b: Track) -> float:
  area = (max(0., min(a.box[2], b.box[2]) - max(a.box[0], b.box[0])) *
          max(0., min(a.box[3], b.box[3]) - max(a.box[1], b.box[1])))
  total = ((a.box[2] - a.box[0]) * (a.box[3] - a.box[1]) +
           (b.box[2] - b.box[0]) * (b.box[3] - b.box[1]) - area)
  return area / max(total, 1.)


@dataclass(frozen=True)
class _Saved:
  track: Track
  observed: float
  color_time: float
  frame_id: int


class State:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self._have_record = False
    self._current = Record()
    self._saved: dict[int, _Saved] = {}  # iterated in id order, as the C++ std::map
    self._summary_color = Color.unknown
    self._summary_color_time = -math.inf

  def _saved_items(self) -> list[tuple[int, _Saved]]:
    return sorted(self._saved.items())

  def update(self, record: Record, now: float) -> None:
    if not valid_record(record, now):
      self.reset()
      return
    cur = self._current
    if self._have_record and (record.session != cur.session or record.timestamp < cur.timestamp or
                              record.frame_id < cur.frame_id or record.source_width != cur.source_width or
                              record.source_height != cur.source_height):
      self.reset()
      cur = self._current
    changed = (not self._have_record or record.session != cur.session or record.timestamp != cur.timestamp or
               record.frame_id != cur.frame_id)
    if not changed:
      return  # Repeated reads never renew capture-based expiry.

    self._saved = {k: v for k, v in self._saved.items() if not now - v.observed > DISPLAY_HOLD}
    present_ids = {t.id for t in record.tracks}

    inherited: dict[int, _Saved] = {}
    colors = 0
    for track in record.tracks:
      if not valid_track(track):
        continue
      colors |= int(track.color)
      if track.color != Color.unknown or track.id in self._saved:
        continue
      matches = [old for old_id, old in self._saved_items()
                 if old_id not in present_ids and now - old.color_time <= DISPLAY_HOLD and
                 intersection_over_union(old.track, track) >= .5]
      if len(matches) == 1 and sum(intersection_over_union(matches[0].track, t) >= .5 for t in record.tracks) == 1:
        inherited[track.id] = matches[0]
    if colors:
      self._summary_color = Color(colors)
      self._summary_color_time = record.timestamp

    # A replacement ID at the same housing must not leave duplicate old boxes.
    def overlaps(a: tuple[float, ...]) -> bool:
      return any(valid_track(t) and max(a[0], t.box[0]) < min(a[2], t.box[2]) and
                 max(a[1], t.box[1]) < min(a[3], t.box[3]) for t in record.tracks)
    self._saved = {k: v for k, v in self._saved.items() if k in present_ids or not overlaps(v.track.box)}

    for track in record.tracks:
      if not valid_track(track):
        continue
      previous = self._saved.get(track.id, inherited.get(track.id))
      color_time = record.timestamp
      if track.color == Color.unknown and previous is not None and now - previous.color_time <= DISPLAY_HOLD:
        track = replace(track, color=previous.track.color, confirmed=False)
        color_time = previous.color_time
      self._saved[track.id] = _Saved(track, record.timestamp, color_time, record.frame_id)
    while len(self._saved) > MAX_TRACKS:
      oldest_id = min(self._saved_items(), key=lambda item: item[1].observed)[0]
      del self._saved[oldest_id]
    self._current = record
    self._have_record = True

  def color(self, now: float) -> Color:
    if now >= self._summary_color_time and now - self._summary_color_time <= DISPLAY_HOLD:
      return self._summary_color
    return Color.unknown

  def held(self, now: float) -> bool:
    return (self.color(now) != Color.unknown and
            (now - self._summary_color_time > FRESH_AGE or self._summary_color_time != self._current.timestamp))

  def visible(self, now: float) -> bool:
    return self._have_record and valid_record(self._current, now)

  def tracks(self, now: float, frame_id: int, camera_timestamp: float, width: int, height: int,
             wide: bool) -> list[Track]:
    cur = self._current
    if (wide or not self.visible(now) or width != cur.source_width or height != cur.source_height or
        not math.isfinite(camera_timestamp) or now < camera_timestamp or now - camera_timestamp > FRESH_AGE or
        abs(camera_timestamp - cur.timestamp) > DISPLAY_HOLD or abs(int(frame_id) - cur.frame_id) > 40):
      return []
    items: list[tuple[float, Track]] = []
    for _, old in self._saved_items():
      if now < old.observed or now - old.observed > DISPLAY_HOLD:
        continue
      track = old.track
      if now - old.color_time > DISPLAY_HOLD:
        track = replace(track, color=Color.unknown, confirmed=False)
      fresh = (old.observed == cur.timestamp and now - cur.timestamp <= FRESH_AGE and
               abs(camera_timestamp - cur.timestamp) <= CAMERA_SKEW and abs(int(frame_id) - cur.frame_id) <= 5)
      held = not fresh or old.color_time != old.observed
      track = replace(track, held=held, confirmed=False if held else track.confirmed)
      items.append((old.observed, track))
    items.sort(key=lambda item: item[0], reverse=True)  # stable, newest first
    return [track for _, track in items[:MAX_TRACKS]]

  @property
  def record(self) -> Record:
    return self._current


# ---- JSON transport ----------------------------------------------------------------------------------------

def _is_number(value) -> bool:
  return isinstance(value, (int, float)) and not isinstance(value, bool)


def _number(value) -> float | None:
  if not _is_number(value) or not math.isfinite(value):
    return None
  return float(value)


def _integer(value, minimum: int, maximum: int) -> int | None:
  x = _number(value)
  if x is None or x < minimum or x > maximum or x != math.floor(x):
    return None
  return int(x)


def _to_int(value, default: int) -> int:
  """Qt QJsonValue::toInt: integral numbers only, otherwise the default."""
  x = _number(value)
  return int(x) if x is not None and x == math.floor(x) else default


def _to_str(value) -> str:
  return value if isinstance(value, str) else ""


def _reject_constant(name: str):
  raise ValueError(f"non-finite JSON constant {name}")


def parse(data: bytes) -> Record | None:
  try:
    obj = json.loads(data.decode("utf-8"), parse_constant=_reject_constant)
  except (UnicodeDecodeError, ValueError, RecursionError):
    return None
  if not isinstance(obj, dict):
    return None
  size = obj.get("size")
  size = size if isinstance(size, list) else []
  timestamp = _number(obj.get("timestamp"))
  frame_id = _integer(obj.get("frame_id"), 0, UINT32_MAX)
  if (_to_int(obj.get("version"), -1) != 1 or _to_str(obj.get("stream")) != "road" or len(size) != 2 or
      _to_int(size[0], -1) != REFERENCE_WIDTH or _to_int(size[1], -1) != REFERENCE_HEIGHT or
      not isinstance(obj.get("session"), str) or timestamp is None or frame_id is None or
      not isinstance(obj.get("tracks"), list)):
    return None
  session = obj["session"]
  source_width, source_height = REFERENCE_WIDTH, REFERENCE_HEIGHT

  # Reference-sized old packets are still accepted. Other camera geometries require the producer's explicit,
  # matching scale/crop metadata.
  if "source_size" in obj or "reference_transform" in obj:
    source = obj.get("source_size")
    transform = obj.get("reference_transform")
    source = source if isinstance(source, list) else []
    transform = transform if isinstance(transform, list) else []
    if len(source) != 2 or len(transform) != 3:
      return None
    width, height = _integer(source[0], 1, 8192), _integer(source[1], 1, 8192)
    if width is None or height is None or not supported_geometry(width, height):
      return None
    source_width, source_height = width, height
    expected = reference_transform(width, height)
    for i in range(3):
      value = _number(transform[i])
      if value is None or abs(value - expected[i]) > 1e-6:
        return None

  raw_tracks = obj["tracks"]
  if len(raw_tracks) > MAX_TRACKS:
    return None
  tracks: list[Track] = []
  ids: set[int] = set()
  for value in raw_tracks:
    if not isinstance(value, dict):
      continue
    box = value.get("box")
    box = box if isinstance(box, list) else []
    track_id = _integer(value.get("id"), 1, 999999)
    age = _integer(value.get("age"), 0, 0)
    if len(box) != 4 or track_id is None or age is None or track_id in ids:
      continue
    coords = [_number(x) for x in box]
    if any(c is None for c in coords):
      continue
    track = Track(id=track_id, box=tuple(coords))
    if not valid_track(track):
      continue
    raw = _to_str(value.get("raw"))
    color = Color.red if raw == "red" else Color.green if raw == "green" else Color.unknown
    confirmed = color != Color.unknown and _to_str(value.get("state")) == raw
    tracks.append(replace(track, color=color, confirmed=confirmed))
    ids.add(track_id)
  return Record(session=session, frame_id=frame_id, timestamp=timestamp,
                source_width=source_width, source_height=source_height, tracks=tuple(tracks))


class SignalDisplayReader:
  """Polls the producer's file every 50 ms while enabled; any read or parse failure clears the display."""
  POLL_S = .05

  def __init__(self, source_path: str = DEFAULT_PATH):
    self.path = source_path
    self._bytes = b""
    self._state = State()
    self._next_read = 0.

  def _clear(self) -> State:
    self._state.reset()
    self._bytes = b""
    return self._state

  def read(self, enabled: bool, now: float) -> State:
    if not enabled or not math.isfinite(now) or now < self._next_read - self.POLL_S - 1e-9:
      self._clear()
      self._next_read = 0.
      if not enabled or not math.isfinite(now):
        return self._state
    if now < self._next_read:
      return self._state
    self._next_read = now + self.POLL_S
    try:
      with open(self.path, "rb") as f:
        raw = f.read(MAX_BYTES + 1)
    except OSError:
      return self._clear()
    if len(raw) > MAX_BYTES:
      return self._clear()
    if raw != self._bytes:
      record = parse(raw)
      if record is None or not valid_record(record, now):
        return self._clear()
      self._state.update(record, now)
      self._bytes = raw
    return self._state
