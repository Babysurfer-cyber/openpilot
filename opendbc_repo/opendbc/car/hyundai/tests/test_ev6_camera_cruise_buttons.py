from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags


START_NS = 1_000_000_000
BUTTONS = "CRUISE_BUTTONS"
BUTTON_ADDRESS = 0x1CF


def ev6_inputs():
  dbc = DBC[CAR.KIA_EV6][Bus.pt]
  parser = CANParser(dbc, [(BUTTONS, 50)], 0)
  state = CarState.__new__(CarState)
  state.CP = SimpleNamespace(carFingerprint=CAR.KIA_EV6, flags=HyundaiFlags.CAMERA_SCC)
  state.cp = parser
  state.cruise_btns_msg_canfd = BUTTONS
  state.cruise_buttons_msg = parser.vl[BUTTONS]
  return state, parser, CANPacker(dbc)


def receive_button(parser, packer, now, counter, button=0):
  packet = packer.make_can_msg(BUTTONS, 0, {"COUNTER": counter, "CRUISE_BUTTONS": button})
  assert parser.update([(now, [packet])]) == {BUTTON_ADDRESS}
  assert parser.can_valid


def test_ev6_button_drop_stops_camera_forwarding_without_masking_can_error():
  state, parser, packer = ev6_inputs()
  bus = SimpleNamespace(CAM=2)
  assert state.camera_cruise_buttons(START_NS) is None

  receive_button(parser, packer, START_NS, 1, button=4)
  for age in (0, 20_000_000, 40_000_000):
    buttons = state.camera_cruise_buttons(START_NS + age)
    assert buttons is state.cruise_buttons_msg
    # A real driver button still wins over a generated command.
    assert hyundaicanfd.forward_button_message(packer, bus, state, buttons, 2, 0, 0) == [
      packer.make_can_msg(BUTTONS, bus.CAM, {"COUNTER": 1, "CRUISE_BUTTONS": 4}),
    ]

  # No new CAN batch arrives. Wall/control time still expires the old frame.
  assert state.camera_cruise_buttons(START_NS + 40_000_001) is None
  assert not hyundaicanfd.forward_button_message(packer, bus, state, None, 2, 0, 1)
  # Other traffic continues. Leave the independent 50 Hz parser check intact.
  for age in range(210_000_000, 260_000_000, 10_000_000):
    parser.update([(START_NS + age, [(0x1AA, bytes(16), 0)])])
    can_valid = parser.can_valid
  assert not can_valid
  assert not parser.bus_timeout
  assert state.camera_cruise_buttons(START_NS + 259_000_000) is None

  # A fresh accepted stock frame resumes forwarding immediately.
  receive_button(parser, packer, START_NS + 408_000_000, 2)
  buttons = state.camera_cruise_buttons(START_NS + 408_000_000)
  assert buttons is state.cruise_buttons_msg
  assert hyundaicanfd.forward_button_message(packer, bus, state, buttons, 2, 0, 0) == [
    packer.make_can_msg(BUTTONS, bus.CAM, {"COUNTER": 2, "CRUISE_BUTTONS": 2}),
  ]


def test_ccnc_keeps_other_hud_frames_during_ev6_button_gap():
  state, parser, packer = ev6_inputs()
  state.MD = state.scc_control = state.lfahda_cluster = state.adrv_0x161 = state.adrv_0x1ea = state.ccnc_0x162 = None
  state.adrv_0x200 = {"COUNTER": 3}
  cc = SimpleNamespace(enabled=False, latActive=False)
  hud = SimpleNamespace(leadDistanceBars=2)
  bus = SimpleNamespace(CAM=2, ECAN=0)
  receive_button(parser, packer, START_NS, 1)

  def messages(now):
    return hyundaicanfd.create_ccnc_messages(
      state.CP, CANPacker(DBC[CAR.KIA_EV6][Bus.pt]), bus, 20, cc, state, hud, 0, False, False, False, 0, False, 0,
      cruise_buttons_msg=state.camera_cruise_buttons(now),
    )

  fresh = messages(START_NS)
  assert [packet[0] for packet in fresh] == [BUTTON_ADDRESS, 0x200]
  assert messages(START_NS + 41_000_000) == fresh[1:]


@pytest.mark.parametrize(("platform", "message"), [(CAR.KIA_EV6, "CRUISE_BUTTONS_ALT"), (CAR.KIA_EV9, BUTTONS)])
def test_freshness_gate_does_not_change_other_button_paths(platform, message):
  state, _, _ = ev6_inputs()
  state.CP.carFingerprint = platform
  state.cruise_btns_msg_canfd = message
  assert state.camera_cruise_buttons(START_NS) is state.cruise_buttons_msg
