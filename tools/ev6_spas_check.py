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
from openpilot.tools.lib.ev6_parked_blink_trial import observe_parked_blink_trial
from openpilot.tools.lib.ev6_spas_topology import STOCK_SPAS_LENGTHS, blinker_stalk_crc_valid, inspect_spas_return_matches, inspect_spas_sources
from openpilot.tools.lib.logreader import LogReader


STOCK_FRESH_NS = 100_000_000
STATE_FRESH_NS = 250_000_000
PARKED_WINDOW_NS = 1_000_000_000
SPAS2 = 0x16A
BLINKER_CONTROL = {"left": 3, "right": 4}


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
      data = bytes(msg.dat)
      # Require valid feedback with separate full and tap bits all neutral.
      if not blinker_stalk_crc_valid(data) or data[3] & 0x40 or data[4] & 0x51:
        stalks.pop(msg.src, None)
      else:
        stamp, count = stalks.get(msg.src, (now, 0))
        stalks[msg.src] = now, count + 1 if now - stamp < STATE_FRESH_NS else 1
    if msg.address in STOCK_SPAS_LENGTHS:
      key = msg.src, msg.address
      data = bytes(msg.dat)
      if (len(data) != STOCK_SPAS_LENGTHS[msg.address] or
          int.from_bytes(data[:2], "little") != hkg_can_fd_checksum(msg.address, None, data) or
          (msg.address == SPAS2 and data[16] >> 5 != 0)):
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


def _preview_spas2(stock, direction):
  """Model replacing one already-forwarded stock frame, preserving its counter."""
  candidate = bytearray(stock)
  candidate[16] = (candidate[16] & 0x1F) | (BLINKER_CONTROL[direction] << 5)
  candidate[:2] = hkg_can_fd_checksum(SPAS2, None, candidate).to_bytes(2, "little")
  return bytes(candidate)


def _parked_raw_inputs(frames, bus, end):
  # Stock-window checks already cover the stream. Require the latest native EV gear,
  # gas and all four raw wheel speeds too, as filtered standstill can hide motion.
  latest = {}
  for now, msg in frames:
    if msg.src == bus and msg.address in (0x35, 0xA0):
      latest[msg.address] = now, bytes(msg.dat)
  for address, length in ((0x35, 32), (0xA0, 24)):
    if address not in latest:
      return False
    now, data = latest[address]
    if (end - now >= STOCK_FRESH_NS or len(data) != length or
        int.from_bytes(data[:2], "little") != hkg_can_fd_checksum(address, None, data)):
      return False
  accelerator = latest[0x35][1]
  wheels = latest[0xA0][1]
  return (accelerator[24] & 7) == 0 and accelerator[5] == 0 and not any(wheels[8:16])


def _probe(config, alternative_experience, panda_index, frames, end, buses, preview_direction=None):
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
        probe = {"bus": bus, "direction": direction, "native_rx_valid": rx_valid,
                 "spas1_allowed": allowed[0], "spas2_allowed": allowed[1]}
        if direction == preview_direction:
          probe["one_shot"] = None
          if rx_valid and _parked_raw_inputs(frames, bus, end):
            stock = next(bytes(msg.dat) for _, msg in reversed(frames) if msg.src == bus and msg.address == SPAS2)
            local_bus = bus - 4 * panda_index
            stock_packet = libsafety_py.make_CANPacket(SPAS2, local_bus, stock)
            fwd_bus = safety.safety_fwd_hook(stock_packet)
            candidate = libsafety_py.make_CANPacket(SPAS2, local_bus, _preview_spas2(stock, direction))
            probe["one_shot"] = {"native_allowed": bool(safety.safety_tx_hook(candidate)),
                                 "stock_forward_bus": fwd_bus + 4 * panda_index if fwd_bus >= 0 else None}
        probes.append(probe)
  finally:
    safety.set_safety_hooks(CarParams.SafetyModel.noOutput, 0)
  return probes


def audit_capture(messages, preview_direction=None, report_return_matches=False):
  if preview_direction is not None and preview_direction not in BLINKER_CONTROL:
    raise ValueError("one-shot preview requires left or right")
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
  can_events = [event for event in events if event.which() == "can" and event.valid]
  rx = [(event.logMonoTime, msg) for event in can_events
        for msg in event.can if 4 * panda_index <= msg.src < 4 * panda_index + 3]
  timestamps = [timestamp for timestamp, _ in rx]
  report = {"panda_index": panda_index, "safety_param": config.safetyParam, "stock_buses": [], "probes": []}
  if preview_direction is not None or report_return_matches:
    report["stock_sources"] = inspect_spas_sources(((event.logMonoTime, msg) for event in can_events for msg in event.can), panda_index)
  if report_return_matches:
    report["return_matches"] = inspect_spas_return_matches(((event.logMonoTime, msg) for event in can_events for msg in event.can), panda_index)
  if preview_direction is not None:
    report["preview"] = None
  parked = False
  for start, end in _parked_windows(events, panda_index, config, cp.alternativeExperience):
    parked = True
    frames = rx[bisect_left(timestamps, start):bisect_right(timestamps, end)]
    buses = _stock_buses(frames, end)
    if buses:
      report["stock_buses"] = buses
      # Do not choose a preview source arbitrarily when multiple buses look alike.
      direction = preview_direction if len(buses) == 1 else None
      report["probes"] = _probe(config, cp.alternativeExperience, panda_index, frames, end, buses, direction)
      if preview_direction is not None:
        probe = next((probe for probe in report["probes"] if probe.get("one_shot") is not None), None)
        if probe is None:
          continue
        car_states = (event for event in events if event.logMonoTime >= end and event.which() == "carState")
        observed = observe_parked_blink_trial(car_states, end, preview_direction)
        report["preview"] = {"bus": probe["bus"], "direction": preview_direction, **probe["one_shot"],
                             "recorded_feedback": observed.reason, "elapsed_ms": (observed.ended_at_ns - end) / 1_000_000}
        break
      if any(probe["native_rx_valid"] for probe in report["probes"]):
        break
  if not parked:
    raise ValueError("recording lacks one continuous second of valid, neutral, lamps-off EV6 Park data with matching inactive Panda controls")
  return report


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlog", type=Path, help="local EV6 segment containing carParams, carState, pandaStates, and raw CAN")
  mode = parser.add_mutually_exclusive_group()
  mode.add_argument("--one-shot-preview", choices=BLINKER_CONTROL, help="model a single direction request offline")
  mode.add_argument("--observe-pulse", choices=BLINKER_CONTROL, help="verify an observed lamp pulse in recorded Park feedback")
  parser.add_argument("--start-at-ns", type=int, help="recorded trial start in logMonoTime nanoseconds, for --observe-pulse")
  parser.add_argument("--spas-return-matches", action="store_true", help="correlate native SPAS RX and queued returns across the recorded Panda buses")
  args = parser.parse_args()
  if not args.rlog.is_file():
    parser.error("provide a local rlog, rlog.bz2, or rlog.zst file")
  if args.observe_pulse is not None:
    if args.start_at_ns is None or args.start_at_ns <= 0 or args.spas_return_matches:
      parser.error("--observe-pulse requires a positive --start-at-ns and cannot be used with --spas-return-matches")
    try:
      events = list(LogReader(str(args.rlog.resolve()), only_union_types=True))
      if any(event.which() == "carParams" and event.valid and event.carParams.carFingerprint != "KIA_EV6" for event in events):
        raise ValueError("recording contains CarParams for another vehicle")
      car_states = sorted((event for event in events if event.which() == "carState" and event.logMonoTime >= args.start_at_ns),
                          key=lambda event: event.logMonoTime)
      trial = observe_parked_blink_trial(car_states, args.start_at_ns, args.observe_pulse, verify_full_pulse=True)
    except ValueError as error:
      parser.error(str(error))
    print(f"Observed {args.observe_pulse} pulse: {trial.reason}")
    for label, timestamp in (("lamp on", trial.on_at_ns), ("lamp off", trial.off_at_ns), ("result time", trial.ended_at_ns)):
      if timestamp is not None:
        print(f"  {label}: {(timestamp - args.start_at_ns) / 1_000_000:g} ms from start")
    print("Lamp feedback records the observed state. The command source and physical lamp output are not verified.")
    return
  if args.start_at_ns is not None:
    parser.error("--start-at-ns requires --observe-pulse")
  try:
    report = audit_capture(LogReader(str(args.rlog.resolve()), only_union_types=True), args.one_shot_preview, args.spas_return_matches)
  except ValueError as error:
    parser.error(str(error))
  print(f"Recorded Panda {report['panda_index']}, safetyParam {report['safety_param']:#x}")
  if not report["stock_buses"]:
    print("No evaluated Park window contained advancing stock SPAS1/SPAS2 and three recent CRC-valid neutral stalk frames on the same bus.")
  for probe in report["probes"]:
    if probe["native_rx_valid"]:
      print("Bus {bus}, {direction}: native RX valid=True, SPAS1 allowed={spas1_allowed}, SPAS2 allowed={spas2_allowed}".format_map(probe))
    else:
      print("Bus {bus}, {direction}: TX not evaluated because native RX was invalid".format_map(probe))
  if "stock_sources" in report:
    for source in report["stock_sources"]:
      if any(count for key, count in source.items() if key not in ("bus", "address")):
        line = ("Bus {bus}, ID {address:#x}: RX valid={rx_valid}, invalid={rx_invalid}, " +
                "identical RX on another bus in same batch={same_event_other_bus}, returned={returned}, rejected={rejected}")
        print(line.format_map(source))
  if args.spas_return_matches:
    for link in report["return_matches"]:
      line = ("ID {address:#x}, RX bus {native_bus} -> return bus {return_bus}: {valid_native} valid RX, " +
              "{matched}/{returns} unique matches, {ambiguous} ambiguous, {unmatched} unmatched")
      print(line.format_map(link))
    print("Return records come from Panda's TX queue. Physical transmitter attribution requires separately measured direction at the ECU branch.")
  if args.one_shot_preview is not None:
    if report["preview"] is None:
      print("One-shot preview: no Park window had a unique stock source bus and passed the native and raw Park checks.")
    else:
      line = ("One-shot {direction} on bus {bus}: native TX allowed={native_allowed}. Stock forward destination={stock_forward_bus}. " +
              "Unmodified recording feedback={recorded_feedback} at {elapsed_ms:g} ms.")
      print(line.format_map(report["preview"]))
    print("Live transmission stays disabled. This recording cannot establish a conflict-free path to the lamp controller.")
  print("Host safety-hook decisions only. Physical lamp feedback requires a separate hardware test.")


if __name__ == "__main__":
  main()
