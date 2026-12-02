#!/usr/bin/env python3
"""Replay a parked EV6 recording through the compiled host Panda safety test library."""
import argparse
from bisect import bisect_left, bisect_right
from pathlib import Path
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.car.hyundai.hyundaicanfd import create_spas_messages, hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import CarParams, CarState
from openpilot.tools.lib.logreader import LogReader


STOCK_SPAS_LENGTHS = {0x165: 24, 0x16A: 32}
STOCK_FRESH_NS = 100_000_000
STATE_FRESH_NS = 250_000_000
PARKED_WINDOW_NS = 1_000_000_000


def _parked_windows(events, panda_index, config, alternative_experience):
  """Yield complete parked seconds with the recorded safety profile active."""
  start = previous = None
  last_panda_time = None
  last_window_end = None
  for event in events:
    now = event.logMonoTime
    if event.which() == "pandaStates":
      last_panda_time = None
      if event.valid and panda_index < len(event.pandaStates):
        panda = event.pandaStates[panda_index]
        if (panda.safetyModel == config.safetyModel and panda.safetyParam == config.safetyParam and
            panda.alternativeExperience == alternative_experience and
            not panda.controlsAllowed and not panda.safetyRxChecksInvalid):
          last_panda_time = now
      if last_panda_time is None:
        start = None
    elif event.which() == "carState":
      state = event.carState
      counters = (state.leftBlinkerStalkCount, state.rightBlinkerStalkCount)
      parked = (event.valid and state.canValid and not state.canTimeout and state.standstill and
                state.gearShifter == CarState.GearShifter.park and abs(state.vEgoRaw) < .01 and
                abs(state.vEgo) < .01 and not state.gasPressed and state.blinkerLever == 0 and
                state.blinkerLampMonitorAvailable and state.blinkerLampFeedbackValid and
                not (state.leftBlinkerLampRaw or state.rightBlinkerLampRaw) and
                last_panda_time is not None and now - last_panda_time <= STATE_FRESH_NS)
      if not parked:
        start = None
        continue
      if start is None or now - previous[0] > STOCK_FRESH_NS or counters != previous[1]:
        start = now
        last_window_end = None
      if now - start >= PARKED_WINDOW_NS and (last_window_end is None or now - last_window_end >= STOCK_FRESH_NS):
        last_window_end = now
        yield now - PARKED_WINDOW_NS, now
      previous = (now, counters)


def _stock_buses(frames, end):
  sequences = {}
  stalks = {}
  for now, msg in frames:
    if msg.address == 0x3C1:
      # The independent stalk carries separate full and tap bits. Its checksum definition is unknown.
      if len(msg.dat) != 8 or msg.dat[3] & 0x40 or msg.dat[4] & 0x51:
        stalks.pop(msg.src, None)
      else:
        stamp, count = stalks.get(msg.src, (now, 0))
        stalks[msg.src] = now, count + 1 if now - stamp < STATE_FRESH_NS else 1
    if msg.address in STOCK_SPAS_LENGTHS:
      key = msg.src, msg.address
      data = bytes(msg.dat)
      if (len(data) != STOCK_SPAS_LENGTHS[msg.address] or
          int.from_bytes(data[:2], "little") != hkg_can_fd_checksum(msg.address, None, data) or
          (msg.address == 0x16A and data[16] >> 5 != 0)):
        sequences.pop(key, None)
        continue
      stamp, counter, count = sequences.get(key, (now, -2, 0))
      advancing = now - stamp < STOCK_FRESH_NS and data[2] == (counter + 1) % 256
      sequences[key] = now, data[2], count + 1 if advancing else 1

  def ready(bus, address):
    stamp, _, count = sequences.get((bus, address), (0, 0, 0))
    return count >= 10 and end - stamp < STOCK_FRESH_NS

  return sorted(bus for bus, (stamp, count) in stalks.items() if count >= 3 and end - stamp < STATE_FRESH_NS and
                all(ready(bus, address) for address in STOCK_SPAS_LENGTHS))


def _probe(config, alternative_experience, panda_index, frames, end, buses):
  from opendbc.safety.tests.libsafety import libsafety_py

  safety = libsafety_py.libsafety
  probes = []
  try:
    for bus in buses:
      for direction in ("left", "right"):
        if safety.set_safety_hooks(config.safetyModel.raw, config.safetyParam) != 0:
          raise ValueError("native safety library cannot load the recorded Panda configuration")
        safety.init_tests()
        safety.set_alternative_experience(alternative_experience)
        for now, msg in frames:
          safety.set_timer((now // 1000) & 0xFFFFFFFF)
          safety.safety_rx_hook(libsafety_py.make_CANPacket(msg.address, msg.src - 4 * panda_index, bytes(msg.dat)))

        safety.set_timer((end // 1000) & 0xFFFFFFFF)
        if (safety.get_controls_allowed() or safety.get_vehicle_moving() or safety.get_gas_pressed_prev() or
            safety.get_relay_malfunction()):
          raise ValueError("native RX replay detected active controls, motion, accelerator input, or a relay fault in the Park window")
        safety.safety_tick_current_safety_config()
        rx_valid = bool(safety.safety_config_valid())
        allowed = [None, None]
        if rx_valid:
          messages = create_spas_messages(CANPacker("hyundai_canfd_generated"), SimpleNamespace(ECAN=bus), 0,
                                          direction == "left", direction == "right")
          allowed = [bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(address, src - 4 * panda_index, data)))
                     for address, data, src in messages]
        probes.append({"bus": bus, "direction": direction, "native_rx_valid": rx_valid,
                       "spas1_allowed": allowed[0], "spas2_allowed": allowed[1]})
  finally:
    safety.set_safety_hooks(CarParams.SafetyModel.noOutput, 0)
  return probes


def audit_capture(messages):
  events = sorted(messages, key=lambda event: event.logMonoTime)
  candidates = [event.carParams for event in events if event.which() == "carParams" and event.valid]
  if not candidates or any(cp.carFingerprint != "KIA_EV6" or not cp.flags & HyundaiFlags.CANFD for cp in candidates):
    raise ValueError("recording must include valid KIA_EV6 CAN-FD CarParams")
  cp = candidates[0]
  configs = [(i, cfg) for i, cfg in enumerate(cp.safetyConfigs) if cfg.safetyModel == CarParams.SafetyModel.hyundaiCanfd]
  signatures = {tuple((cfg.safetyModel.raw, cfg.safetyParam) for cfg in item.safetyConfigs) for item in candidates}
  if len(configs) != 1 or len(signatures) != 1 or len({item.alternativeExperience for item in candidates}) != 1:
    raise ValueError("recording must contain a single consistent Hyundai CAN-FD safety configuration")
  panda_index, config = configs[0]
  rx = [(event.logMonoTime, msg) for event in events if event.which() == "can" and event.valid
        for msg in event.can if 4 * panda_index <= msg.src < 4 * panda_index + 3]
  timestamps = [timestamp for timestamp, _ in rx]
  report = {"panda_index": panda_index, "safety_param": config.safetyParam, "stock_buses": [], "probes": []}
  parked = False
  for start, end in _parked_windows(events, panda_index, config, cp.alternativeExperience):
    parked = True
    frames = rx[bisect_left(timestamps, start):bisect_right(timestamps, end)]
    buses = _stock_buses(frames, end)
    if buses:
      report["stock_buses"] = buses
      report["probes"] = _probe(config, cp.alternativeExperience, panda_index, frames, end, buses)
      if any(probe["native_rx_valid"] for probe in report["probes"]):
        break
  if not parked:
    raise ValueError("recording lacks one continuous second of valid, neutral, lamps-off EV6 Park data with matching inactive Panda controls")
  return report


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlog", type=Path, help="local EV6 segment containing carParams, carState, pandaStates, and raw CAN")
  args = parser.parse_args()
  if not args.rlog.is_file():
    parser.error("provide a local rlog, rlog.bz2, or rlog.zst file")
  try:
    report = audit_capture(LogReader(str(args.rlog.resolve()), only_union_types=True))
  except ValueError as error:
    parser.error(str(error))
  print(f"Recorded Panda {report['panda_index']}, safetyParam {report['safety_param']:#x}")
  if not report["stock_buses"]:
    print("No evaluated Park window contained advancing stock SPAS1/SPAS2 and three recent neutral stalk frames on the same bus.")
  for probe in report["probes"]:
    if probe["native_rx_valid"]:
      print("Bus {bus}, {direction}: native RX valid=True, SPAS1 allowed={spas1_allowed}, SPAS2 allowed={spas2_allowed}".format_map(probe))
    else:
      print("Bus {bus}, {direction}: TX not evaluated because native RX was invalid".format_map(probe))
  print("Host safety-hook decisions only. Physical lamp feedback requires a separate hardware test.")


if __name__ == "__main__":
  main()
