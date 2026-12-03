"""Summarize SPAS observations in a recorded Panda CAN stream."""

from collections import Counter, defaultdict
from itertools import groupby
from operator import itemgetter

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum


STOCK_SPAS_LENGTHS = {0x165: 24, 0x16A: 32}
# PANDA_BUS_OFFSET and CAN_*_BUS_OFFSET in selfdrive/pandad/panda.h.
PANDA_BUS_OFFSET = 4
FRAME_STATUS = {0x80: "returned", 0xC0: "rejected"}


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
        if (len(data) == STOCK_SPAS_LENGTHS[address] and
            int.from_bytes(data[:2], "little") == hkg_can_fd_checksum(address, None, data)):
          row["rx_valid"] += 1
          matching[address, data][bus] += 1
        else:
          row["rx_invalid"] += 1

    for (address, _), counts_by_bus in matching.items():
      if len(counts_by_bus) > 1:
        for bus, count in counts_by_bus.items():
          rows[bus, address]["same_event_other_bus"] += count

  return list(rows.values())
