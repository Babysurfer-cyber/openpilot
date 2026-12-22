"""Fresh OEM display-radar observations, before cluster message forwarding."""

from dataclasses import dataclass
from itertools import islice
import math
from time import monotonic_ns


CORNER_MESSAGES = ("ADRV_0x1ea", "CCNC_0x162")
STOCK_BSD_MESSAGE = "BLINDSPOTS_REAR_CORNERS"
MAX_SAMPLE_AGE_NS = 300_000_000
CORNERS = ("LF", "RF", "LR", "RR")
STOCK_BSD_SIGNALS = (
  (("FL_INDICATOR", 63), ("INDICATOR_LEFT_TWO", 3), ("INDICATOR_LEFT_FOUR", 1)),
  (("FR_INDICATOR", 63), ("INDICATOR_RIGHT_TWO", 3), ("INDICATOR_RIGHT_FOUR", 1)),
)
STOCK_BSD_SOUND_SIGNALS = ("WARNING_SOUND_LEFT", "WARNING_SOUND_RIGHT")
CORNER_SIGNALS = tuple((corner, f"{corner}_DETECT_DISTANCE", f"{corner}_DETECT_LATERAL") for corner in CORNERS)


@dataclass(frozen=True)
class CornerSample:
  distance: float
  lateral: float
  timestamp_ns: int
  source: str


class BlindspotInputState:
  def __init__(self):
    self.last_packet_ns = 0
    self.last_clock_ns = 0
    self.last_reference_ns = 0
    self.source_timestamps = {}

  def reference_time(self, packet_ns):
    # CANParser's clock stops when the receive queue is empty. Advance it by
    # elapsed time until a new packet arrives, also when replay uses log time.
    if packet_ns <= 0 and self.last_packet_ns == 0:
      return 0
    now_ns = monotonic_ns()
    estimated_ns = self.last_reference_ns
    if self.last_clock_ns and (packet_ns <= self.last_packet_ns or self.last_reference_ns > self.last_packet_ns):
      estimated_ns += now_ns - self.last_clock_ns
    if packet_ns > self.last_packet_ns:
      self.last_packet_ns = packet_ns
    self.last_clock_ns = now_ns
    self.last_reference_ns = max(self.last_packet_ns, estimated_ns)
    return self.last_reference_ns


def register_seen_messages(parser, names):
  """Optional messages can first appear after the startup discovery window."""
  for name in names:
    message = parser.dbc.name_to_msg.get(name)
    if message is not None and message.address in parser.seen_addresses and message.address not in parser.addresses:
      parser._add_message(name, math.nan)
    if message is not None and message.address in parser.message_states:
      parser.message_states[message.address].ignore_alive = True


def _fresh(timestamp_ns, now_ns):
  return timestamp_ns > 0 and 0 <= now_ns - timestamp_ns <= MAX_SAMPLE_AGE_NS


def _message_timestamp(parser, name, timestamps, now_ns, source_timestamps):
  timestamp = timestamps.get("COUNTER", 0)
  if not _fresh(timestamp, now_ns):
    return 0
  if source_timestamps is None:
    return timestamp

  source = (parser.bus, name)
  newest = max(timestamp, source_timestamps.get(source, 0))
  # Several CAN events can be drained in one update. Reject a regressing
  # timestamp even when the newer packet from the same batch was overwritten.
  updates = len(parser.vl_all[name].get("COUNTER", ()))
  if updates > 1:
    state = parser.message_states[parser.dbc.name_to_msg[name].address]
    newest = max(newest, *islice(reversed(state.timestamps), updates))
  source_timestamps[source] = newest
  return timestamp if timestamp == newest else 0


def read_corner_samples(parser, now_ns, source_timestamps=None):
  # Use the camera-side OEM stream. The ECAN copy can be transmitted by our
  # own cluster forwarding code, so it must not feed back into BSD detection.
  result = {}
  for name in CORNER_MESSAGES:
    timestamps = parser.ts_nanos.get(name, {})
    timestamp = _message_timestamp(parser, name, timestamps, now_ns, source_timestamps)
    if not timestamp:
      continue
    values = parser.vl[name]
    for corner, distance_signal, lateral_signal in CORNER_SIGNALS:
      if timestamps.get(distance_signal) != timestamp or timestamps.get(lateral_signal) != timestamp:
        continue
      distance = values.get(distance_signal, math.nan)
      lateral = values.get(lateral_signal, math.nan)
      rear = corner[1] == "R"
      # The limits follow the DBC's unsigned bit widths and 0.1 m scaling.
      max_distance = (255 if rear else 2047) * 0.1
      max_lateral = (63 if rear and name == "ADRV_0x1ea" else 127) * 0.1
      if not (0.0 <= distance <= max_distance and 0.0 <= lateral <= max_lateral):
        continue
      # Keep a timestamped empty observation when the distance disappears.
      # Detection-class codes differ between these messages; do not infer a
      # common validity bit. The BSD warning area is checked separately.
      if distance <= 0.1:
        distance, lateral = 0.0, 0.0
      previous = result.get(corner)
      if previous is None or (
        (distance <= 0.1, distance, -timestamp)
        < (previous.distance <= 0.1, previous.distance, -previous.timestamp_ns)
      ):
        # A valid close object cannot be hidden by a farther/stale stream.
        # Its longitudinal and lateral distances always come from one source.
        result[corner] = CornerSample(distance, lateral, timestamp, name)
  return result


def corner_radar_blocked(parser, now_ns, source_timestamps):
  name = "CCNC_0x162"
  # FAULT_LCA = 3 means LANE_CHANGE_ASSIST_FUNCTION_DISABLED_RADAR_BLOCKED.
  if parser.vl.get(name, {}).get("FAULT_LCA") != 3:
    return False
  timestamps = parser.ts_nanos[name]
  timestamp = _message_timestamp(parser, name, timestamps, now_ns, source_timestamps)
  return bool(timestamp and timestamps.get("FAULT_LCA") == timestamp)


def read_stock_blindspots(parsers, now_ns, source_timestamps=None):
  warnings = [False, False]
  complete = [False, False]
  for parser in parsers:
    timestamps = parser.ts_nanos.get(STOCK_BSD_MESSAGE, {})
    timestamp = _message_timestamp(parser, STOCK_BSD_MESSAGE, timestamps, now_ns, source_timestamps)
    if not timestamp:
      continue
    values = parser.vl[STOCK_BSD_MESSAGE]
    for side, indicators in enumerate(STOCK_BSD_SIGNALS):
      warnings[side] |= any(timestamps.get(name) == timestamp and values.get(name, 0) > 0 for name, _ in indicators)
      complete[side] |= all(timestamps.get(name) == timestamp and 0 <= values.get(name, math.nan) <= maximum
                            for name, maximum in indicators)
  return warnings[0], warnings[1], complete[0], complete[1]


def read_stock_bsd_sound(parsers, now_ns, source_timestamps=None):
  """Factory blind spot warning sound per side, on for its 1.75 s."""
  sound = [False, False]
  for parser in parsers:
    timestamps = parser.ts_nanos.get(STOCK_BSD_MESSAGE, {})
    if _message_timestamp(parser, STOCK_BSD_MESSAGE, timestamps, now_ns, source_timestamps):
      values = parser.vl[STOCK_BSD_MESSAGE]
      for side, name in enumerate(STOCK_BSD_SOUND_SIGNALS):
        sound[side] |= values.get(name, 0) > 0
  return sound[0], sound[1]
