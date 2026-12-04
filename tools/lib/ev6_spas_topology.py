"""Summarize SPAS observations in a recorded Panda CAN stream."""

from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from itertools import groupby
from operator import itemgetter

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum


STOCK_SPAS_LENGTHS = {0x165: 24, 0x16A: 32}
# PANDA_BUS_OFFSET and CAN_*_BUS_OFFSET in selfdrive/pandad/panda.h.
PANDA_BUS_OFFSET = 4
FRAME_STATUS = {0x80: "returned", 0xC0: "rejected"}
MAX_RETURN_LAG_NS = 20_000_000


def blinker_stalk_crc_valid(data):
  """Check the CRC on a recorded 8-byte EV6 BLINKER_STALKS frame."""
  if len(data) != 8:
    return False
  crc = 0
  for value in data[1:]:
    crc ^= value
    for _ in range(8):
      crc = ((crc << 1) ^ (0x1D if crc & 0x80 else 0)) & 0xFF
  return data[0] == (crc ^ 0x65)


def _valid_spas(address, data):
  return (len(data) == STOCK_SPAS_LENGTHS[address] and
          int.from_bytes(data[:2], "little") == hkg_can_fd_checksum(address, None, data))


def inspect_spas_sources(frames, panda_index):
  """Count SPAS frames from chronologically ordered (logMonoTime, message) pairs.

  A shared observation counts each valid inbound record also seen with the same
  address and payload on a different inbound bus at the same event timestamp.
  A match does not establish which node sent a frame or where its receiver is.
  Returned and rejected records are counted separately based on pandad's flags.
  """
  first_bus = panda_index * PANDA_BUS_OFFSET
  rows = {(bus, address): {"bus": bus, "address": address, "rx_valid": 0, "rx_invalid": 0,
                           "same_event_other_bus": 0, "returned": 0, "rejected": 0}
          for bus in range(first_bus, first_bus + 3) for address in STOCK_SPAS_LENGTHS}

  for _, event in groupby(frames, key=itemgetter(0)):
    matching = defaultdict(Counter)
    for _, msg in event:
      address = msg.address
      bus = msg.src & 0x3F
      row = rows.get((bus, address))
      if row is None:
        continue
      status = msg.src & 0xC0
      if status in FRAME_STATUS:
        row[FRAME_STATUS[status]] += 1
      elif status == 0:
        data = bytes(msg.dat)
        if _valid_spas(address, data):
          row["rx_valid"] += 1
          matching[address, data][bus] += 1
        else:
          row["rx_invalid"] += 1

    for (address, _), counts_by_bus in matching.items():
      if len(counts_by_bus) > 1:
        for bus, count in counts_by_bus.items():
          rows[bus, address]["same_event_other_bus"] += count

  return list(rows.values())


def inspect_spas_return_matches(frames, panda_index):
  """Compare stock RX and queued TX return records across the two intercept buses.

  A match needs one byte-identical valid RX on the opposite bus up to 20 ms
  before the return (or in the same host batch), with each RX used only once.
  An identical recent native record on the return bus makes it ambiguous.
  This shows matching records in the log. Panda returns before physical TX
  completion, and a host batch cannot resolve wire timing or name an ECU.
  """
  first_bus = panda_index * PANDA_BUS_OFFSET
  buses = (first_bus, first_bus + 2)
  inbound = defaultdict(list)
  returns = defaultdict(list)
  counts = Counter()
  for now, msg in frames:
    bus = msg.src & 0x3F
    if bus not in buses or msg.address not in STOCK_SPAS_LENGTHS:
      continue
    status = msg.src & 0xC0
    data = bytes(msg.dat)
    if status == 0 and _valid_spas(msg.address, data):
      inbound[bus, msg.address, data].append(now)
      counts[bus, msg.address, "inbound"] += 1
    elif status == 0x80:
      returns[bus, msg.address, data].append(now)

  report = []
  for native_bus, return_bus in (buses, buses[::-1]):
    for address in STOCK_SPAS_LENGTHS:
      row = {"address": address, "native_bus": native_bus, "return_bus": return_bus,
             "valid_native": counts[native_bus, address, "inbound"], "returns": 0, "matched": 0,
             "ambiguous": 0, "unmatched": 0}
      for (bus, returned_address, data), times in returns.items():
        if bus != return_bus or returned_address != address:
          continue
        candidates = inbound.get((native_bus, address, data), ())
        same_bus = inbound.get((return_bus, address, data), ())
        row["returns"] += len(times)
        # Count a return only if neither it nor its candidate has another plausible partner.
        for now in times:
          first = bisect_left(candidates, now - MAX_RETURN_LAG_NS)
          last = bisect_right(candidates, now)
          if first == last:
            row["unmatched"] += 1
          else:
            same_bus_rx = bisect_left(same_bus, now - MAX_RETURN_LAG_NS) < bisect_right(same_bus, now)
            competing_returns = bisect_right(times, candidates[first] + MAX_RETURN_LAG_NS) - bisect_left(times, candidates[first])
            if last - first == 1 and not same_bus_rx and competing_returns == 1:
              row["matched"] += 1
            else:
              row["ambiguous"] += 1
      report.append(row)
  return report
