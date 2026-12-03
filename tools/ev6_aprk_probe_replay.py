#!/usr/bin/env python3
"""Simulate an EV6 APRK session exchange and check intents against host Panda safety."""

import argparse

from opendbc.car.can_definitions import CanData
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety.libsafety_py import libsafety, make_CANPacket
from openpilot.selfdrive.car.aprk_session_probe import APRK_RESPONSE, AprkSessionProbe, RESPONSE_TIMEOUT_NS


SAFETY_PARAM = 0x1D
SCENARIOS = ("acknowledged", "silent", "park-exit")


def replay_probe(scenario):
  """Use synthetic ECU replies. Returned intents are only passed to in-process hooks."""
  if scenario not in SCENARIOS:
    raise ValueError("unknown APRK probe scenario")

  probe = AprkSessionProbe(bus=0)
  now = 1_000_000_000
  attempts = []
  model = CarParams.SafetyModel.hyundaiCanfd
  previous_alternative_experience = libsafety.get_alternative_experience()
  try:
    if libsafety.set_safety_hooks(model, SAFETY_PARAM) != 0:
      raise RuntimeError("could not load the recorded EV6 safety profile")
    libsafety.init_tests()
    libsafety.set_alternative_experience(1)

    def step(at, **kwargs):
      intent = probe.update(at, **kwargs)
      if intent is not None:
        name = "extended" if probe.phase == "await_extended" else "default"
        libsafety.set_timer(at // 1000)
        packet = make_CANPacket(intent.address, intent.src, intent.dat)
        attempts.append({"request": name, "native_tx_allowed": bool(libsafety.safety_tx_hook(packet))})

    def reply(at, session):
      packet = CanData(APRK_RESPONSE, bytes((6, 0x50, session, 0, 0x32, 1, 0xF4, 0)), 0)
      return [(at, packet)]

    step(now, permitted=True, trigger=True)
    if scenario == "acknowledged":
      step(now + 20_000_000, permitted=True, responses=reply(now + 20_000_000, 3))
      step(now + 40_000_000, permitted=True, responses=reply(now + 40_000_000, 1))
    elif scenario == "silent":
      step(now + RESPONSE_TIMEOUT_NS, permitted=True)
      step(now + 2 * RESPONSE_TIMEOUT_NS, permitted=True)
    else:
      step(now + 20_000_000, permitted=False)
  finally:
    libsafety.set_safety_hooks(CarParams.SafetyModel.noOutput, 0)
    libsafety.set_alternative_experience(previous_alternative_experience)

  return {"scenario": scenario, "safety_param": hex(SAFETY_PARAM), "simulated_intents": attempts,
          "simulated_extended_result": probe.extended_result, "simulated_default_result": probe.default_result,
          "simulated_recovery_unconfirmed": probe.recovery_required}


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("scenario", choices=(*SCENARIOS, "all"))
  args = parser.parse_args()
  cases = SCENARIOS if args.scenario == "all" else (args.scenario,)
  for case in cases:
    result = replay_probe(case)
    print(f"{case} under recorded EV6 safety {result['safety_param']}")
    print(f"  Simulated extended result = {result['simulated_extended_result']}")
    print(f"  Simulated default result = {result['simulated_default_result']}")
    print(f"  Simulated recovery unconfirmed = {result['simulated_recovery_unconfirmed']}")
    for intent in result["simulated_intents"]:
      print(f"  Native TX allows {intent['request']} intent = {intent['native_tx_allowed']}")


if __name__ == "__main__":
  main()
