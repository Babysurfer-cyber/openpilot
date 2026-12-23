import time

import pytest

from opendbc.can.packer import CANPacker
from opendbc.car import structs
from opendbc.car.hyundai import radar_interface
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.radar_interface import RadarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags


STEP_NS = 10_000_000  # card runs at 100 Hz
STARTUP_GRACE_S = 2.0  # CANParser waits this long for the first message


def radar_states(monkeypatch, enable_radar_tracks, frames_at, seconds):
  """Feed the EV6 HDA2 radar interface like card does; return (time, RadarData) for every answer."""
  class MemoryParams:
    def get_int(self, key):
      return enable_radar_tracks if key == "EnableRadarTracks" else 0

  monkeypatch.setattr(radar_interface, "Params", MemoryParams)
  CP = structs.CarParams.new_message(brand="hyundai", carFingerprint=CAR.KIA_EV6, radarTimeStep=0.05,
                                     flags=int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_HDA2 | HyundaiFlags.EV))
  CP.init("safetyConfigs", 1)
  start = time.monotonic_ns()
  interface = RadarInterface(CP)
  states = []
  for step in range(1, int(seconds * 100) + 1):
    now = start + step * STEP_NS
    state = interface.update_carrot(10.0, 0.0, now * 1e-9, [(now, frames_at(step, CP))])
    if state is not None:
      states.append((step * 0.01, state))
  return states


def scc_object(step, CP):
  # 50 Hz stock SCC object, 30 m ahead
  return [] if step % 2 else [CANPacker("hyundai_canfd_generated").make_can_msg(
    "SCC_CONTROL", CanBus(CP).ECAN, {"COUNTER": step // 2 % 256, "ACC_ObjDist": 30.0, "ACC_ObjRelSpd": -2.0})]


@pytest.mark.parametrize("enable_radar_tracks", [0, 1, 2, 3])
@pytest.mark.parametrize("frames", [[], [(0x7FF, b"\0" * 8, 1)]], ids=["silent", "unrelated"])
def test_radar_fault(monkeypatch, enable_radar_tracks, frames):
  # Without radar-related CAN traffic the interface must not respond, or respond with an error.
  states = radar_states(monkeypatch, enable_radar_tracks, lambda *_args: frames, seconds=3.0)
  assert not any(point.measured for _, state in states for point in state.points)
  settled = [state for now, state in states if now > STARTUP_GRACE_S + 0.3]
  assert all(state.errors.canError for state in settled)
  # The SCC-only setting keeps publishing, so the fault has to be visible there.
  assert bool(settled) == (enable_radar_tracks == 0)


def test_stock_scc_object_is_reported_until_its_message_is_lost(monkeypatch):
  states = radar_states(monkeypatch, 0, lambda step, CP: scc_object(step, CP) if step <= 100 else [], seconds=2.0)
  healthy = [state for now, state in states if now <= 1.0]
  assert healthy and not any(state.errors.canError for state in healthy)
  points = [point for point in healthy[-1].points if point.measured]
  assert [point.radarSource for point in points] == ["scc"]
  assert points[0].dRel == pytest.approx(30.0, abs=0.1) and points[0].vRel == pytest.approx(-2.0, abs=0.1)
  assert all(state.errors.canError for now, state in states if now > 1.5)
