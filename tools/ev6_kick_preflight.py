#!/usr/bin/env python3
"""Compare local EV6 CAN-FD logs with the upstream SPAS Kick prerequisites."""

import argparse
import json
from collections import Counter, defaultdict
from itertools import chain, pairwise
from pathlib import Path

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import CarParams
from openpilot.tools.lib.ev6_spas_topology import PANDA_BUS_OFFSET, STOCK_SPAS_LENGTHS
from openpilot.tools.lib.logreader import LogReader


STALK = 0x3C1
APRK_REQUEST = 0x7B1
APRK_REPLY = 0x7B9
KICK_LENGTHS = {**STOCK_SPAS_LENGTHS, STALK: 8}
PANDA_STATE_FRESH_NS = 250_000_000


def _recorded_profile(events):
  params = [event.carParams for event in events if event.which() == "carParams" and event.valid]
  if not params or any(cp.carFingerprint != "KIA_EV6" or not cp.flags & HyundaiFlags.CANFD for cp in params):
    raise ValueError("expected valid KIA_EV6 CAN-FD CarParams")
  profiles = set()
  for cp in params:
    selected = [(index, config.safetyParam) for index, config in enumerate(cp.safetyConfigs)
                if config.safetyModel == CarParams.SafetyModel.hyundaiCanfd]
    if len(selected) != 1:
      raise ValueError("expected one Hyundai CAN-FD Panda in each CarParams")
    profiles.add((*selected[0], cp.alternativeExperience, bool(cp.flags & HyundaiFlags.CANFD_CAMERA_SCC)))
  if len(profiles) != 1:
    raise ValueError("recorded EV6 profile changes across the supplied logs")
  return profiles.pop()


def _diagnostic_category(data, response):
  if len(data) != 8:
    return None
  if data[0] >> 4 == 1:
    return "read_data" if response and data[2] == 0x62 else None
  if not 1 <= data[0] <= 7:
    return None
  service = data[1]
  if response and service == 0x7F and data[0] >= 3:
    return "negative"
  if response:
    service -= 0x40
  if service in (0x22, 0x3E) and data[0] >= (3 if service == 0x22 else 2):
    return "read_data" if service == 0x22 else "tester_present"
  if data[0] < (3 if service == 0x28 and not response else 2):
    return None
  subfunction = data[2] & 0x7F
  return {
    (0x10, 1): "default_session", (0x10, 3): "extended_session",
    (0x28, 0): "enable_communication", (0x28, 3): "disable_communication",
  }.get((service, subfunction))


def _stalk_crc_valid(data):
  crc = 0
  for value in data[1:]:
    crc ^= value
    for _ in range(8):
      crc = ((crc << 1) ^ (0x1D if crc & 0x80 else 0)) & 0xFF
  return data[0] == (crc ^ 0x65)


def _summarize_stock(address, frames):
  expected_length = KICK_LENGTHS[address]
  sized = [(now, data) for now, data in frames if len(data) == expected_length]
  if address == STALK:
    checked = [(now, data[1] >> 4) for now, data in sized if _stalk_crc_valid(data)]
    # This stalk counter records lever transitions and can repeat on a healthy bus.
    counter_changes = sum(previous != current for (_, previous), (_, current) in pairwise(checked))
    return {"crc_valid": len(checked), "counter_changes": counter_changes}
  checked = [(now, data[2]) for now, data in sized
             if int.from_bytes(data[:2], "little") == hkg_can_fd_checksum(address, None, data)]
  discontinuities = sum(current != (previous + 1) % 256 for (_, previous), (_, current) in pairwise(checked))
  return {"crc_valid": len(checked), "counter_discontinuities": discontinuities}


def audit_kick_preflight(messages):
  """Report logged compatibility and diagnostic evidence without inferring ECU takeover."""
  events = sorted(messages, key=lambda event: event.logMonoTime)
  panda_index, safety_param, alternative_experience, camera_scc = _recorded_profile(events)
  ecan = panda_index * PANDA_BUS_OFFSET
  active_panda_stamp = None
  saw_active_safety = False
  stock = defaultdict(list)
  diagnostics = {phase: {"host_requests": Counter(), "native_responses": Counter()}
                 for phase in ("before_active_safety", "active_safety")}

  for event in events:
    service = event.which()
    if service == "pandaStates":
      active_panda_stamp = None
      if event.valid and len(event.pandaStates) > panda_index:
        panda = event.pandaStates[panda_index]
        if (panda.safetyModel == CarParams.SafetyModel.hyundaiCanfd and panda.safetyParam == safety_param and
            panda.alternativeExperience == alternative_experience):
          active_panda_stamp = event.logMonoTime
          saw_active_safety = True
    elif event.valid and service in ("can", "sendcan"):
      matching_panda = active_panda_stamp is not None and event.logMonoTime - active_panda_stamp <= PANDA_STATE_FRESH_NS
      phase = "active_safety" if matching_panda else "before_active_safety"
      reply = service == "can"
      for message in getattr(event, service):
        if message.src != ecan:
          continue
        address = message.address
        if reply and matching_panda and address in KICK_LENGTHS:
          stock[address].append((event.logMonoTime, bytes(message.dat)))
        if address == (APRK_REPLY if reply else APRK_REQUEST):
          category = _diagnostic_category(bytes(message.dat), reply)
          if category is not None:
            if saw_active_safety and not matching_panda:
              phase = "unconfirmed_after_active_safety"
            bucket = diagnostics.setdefault(phase, {"host_requests": Counter(), "native_responses": Counter()})
            bucket["native_responses" if reply else "host_requests"][category] += 1

  if not saw_active_safety:
    raise ValueError("recording has no matching active Hyundai CAN-FD Panda state")
  lengths = {address: sorted({len(data) for _, data in stock[address]}) for address in KICK_LENGTHS}
  compatible = camera_scc and all(lengths[address] == [size] for address, size in KICK_LENGTHS.items())
  return {"kick_fingerprint_compatible": compatible, "camera_scc": camera_scc, "ecan_bus": ecan, "safety_param": safety_param,
          "ecan_lengths": {hex(address): sizes for address, sizes in lengths.items()},
          "stock_integrity": {hex(address): _summarize_stock(address, stock[address]) for address in KICK_LENGTHS},
          "aprk_diagnostics": diagnostics}


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlogs", type=Path, nargs="+", help="local EV6 raw log segments from one vehicle session")
  args = parser.parse_args()
  if not all(path.is_file() for path in args.rlogs):
    parser.error("provide local rlog files")
  try:
    events = chain.from_iterable(LogReader(str(path.resolve()), only_union_types=True) for path in args.rlogs)
    print(json.dumps(audit_kick_preflight(events), indent=2))
  except (OSError, ValueError) as exc:
    parser.error(str(exc))


if __name__ == "__main__":
  main()
