"""Camera-SCC steering takeover waits for real command and feedback samples."""

from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carstate, hyundaicanfd
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.values import CAR, HyundaiFlags


DBC = "hyundai_canfd_generated"
START = 2_000_000_000
BUSES = SimpleNamespace(ECAN=0, CAM=2, ACAN=1)
SAMPLES = {
  "MDPS": {"LKA_ACTIVE": 1, "LFA2_ACTIVE": 2, "STEERING_COL_TORQUE": 25},
  "LFA": {"LKA_MODE": 1, "LKA_ACTIVE": 3, "STEER_REQ": 1, "TORQUE_REQUEST": 25},
  "LFA_ALT": {"LKAS_ANGLE_ACTIVE": 2, "LKAS_ANGLE_CMD": 6.4, "LKAS_ANGLE_MAX_TORQUE": 51},
}


class Drive:
  def __init__(self, *, angle=False, registered=True, camera=True):
    flags = HyundaiFlags.CANFD | HyundaiFlags.CANFD_HDA2
    if camera:
      flags |= HyundaiFlags.CAMERA_SCC
    if angle:
      flags |= HyundaiFlags.ANGLE_CONTROL
    self.params = structs.CarParams.new_message(brand="hyundai", carFingerprint=CAR.KIA_EV6, flags=int(flags))
    self.params.init("safetyConfigs", 1)
    self.state = CarState.__new__(CarState)
    self.state.CP = self.params
    self.state.camera_scc_steering_ready = False
    self.state.mdps = self.state.lfa = self.state.lfa_alt = None
    self.state.adrv_0x161 = self.state.steer_touch_2af = None
    self.state.controls_ready_count = 201
    self.state.out = structs.CarState.new_message()
    self.state.MD_valid = True
    self.state.blinker_stalks = None
    self.state.MD = SimpleNamespace(meta=SimpleNamespace(
      clusterLaneIntentDirection=0,
    ))
    self.pt = CANParser(DBC, [("MDPS", 100)] if registered else [], BUSES.ECAN)
    commands = [("LFA_ALT", 100)] if angle else [("LFA", 100)]
    self.cam = CANParser(DBC, commands if registered else [], BUSES.CAM)
    self.pt.controls_ready = self.cam.controls_ready = True
    self.source_packer = CANPacker(DBC)
    self.output_packer = CANPacker(DBC)
    self.angle = angle

  def receive(self, name, *, timestamp=START, **values):
    parser = self.pt if name in ("MDPS", "STEER_TOUCH_2AF") else self.cam
    frame = self.source_packer.make_can_msg(name, parser.bus, {**SAMPLES.get(name, {}), **values})
    parser.update([(timestamp, [frame])])

  def admit(self):
    self.state._update_camera_scc_steering(self.pt, self.cam)

  def output(self, *, active=False, frame=50, enabled=None):
    enabled = active if enabled is None else enabled
    control = structs.CarControl.new_message(enabled=enabled, latActive=active, hudControl={"leadVisible": True})
    return hyundaicanfd.create_steering_messages_camera_scc(
      frame, self.output_packer, self.params, BUSES, control, active, 40 if active else 0,
      self.state, 5.2, 60, self.angle,
    )

  def ready(self):
    self.receive("MDPS")
    self.receive("LFA_ALT" if self.angle else "LFA")
    self.admit()


def decode(messages, name, bus):
  parser = CANParser(DBC, [(name, 100)], bus)
  parser.update([(START, messages)])
  assert parser.ts_nanos[name]["COUNTER"] == START
  return parser.vl[name]


@pytest.mark.parametrize("angle", (False, True))
@pytest.mark.parametrize("present", ("MDPS", "command", "neither"))
def test_a_single_input_cannot_start_a_partial_takeover(angle, present):
  drive = Drive(angle=angle)
  if present == "MDPS":
    drive.receive("MDPS")
  elif present == "command":
    drive.receive("LFA_ALT" if angle else "LFA")
  drive.admit()
  assert not drive.state.camera_scc_steering_ready
  assert drive.output(frame=20) == []


@pytest.mark.parametrize("angle", (False, True))
def test_registered_default_dictionaries_are_not_received_samples(angle):
  drive = Drive(angle=angle)
  assert "MDPS" in drive.pt.vl
  assert ("LFA_ALT" if angle else "LFA") in drive.cam.vl
  drive.pt.update([(START, [])])
  drive.cam.update([(START, [])])
  drive.admit()
  assert drive.state.mdps is None
  command = drive.state.lfa_alt if angle else drive.state.lfa
  assert command is None
  assert not drive.state.camera_scc_steering_ready
  assert drive.output(active=True) == []


@pytest.mark.parametrize("age,ready", ((0, True), (100_000_000, True), (100_000_001, False), (-1, False)))
def test_initial_admission_requires_recent_nonfuture_samples(age, ready):
  drive = Drive()
  drive.receive("MDPS")
  drive.receive("LFA")
  drive.pt.update([(START + age, [])])
  drive.cam.update([(START + age, [])])
  drive.admit()
  assert drive.state.camera_scc_steering_ready == ready
  assert bool(drive.output()) == ready


@pytest.mark.parametrize("old_source", ("MDPS", "LFA"))
def test_a_fresh_source_cannot_hide_the_other_sources_startup_gap(old_source):
  drive = Drive()
  drive.receive("MDPS")
  drive.receive("LFA")
  drive.receive("LFA" if old_source == "MDPS" else "MDPS", timestamp=START + 100_000_001)
  drive.admit()
  assert not drive.state.camera_scc_steering_ready
  assert drive.output() == []


@pytest.mark.parametrize("angle", (False, True))
@pytest.mark.parametrize("active", (False, True))
def test_first_eligible_batch_contains_command_and_matching_feedback(angle, active):
  drive = Drive(angle=angle)
  drive.ready()
  messages = drive.output(active=active)
  addresses = {(message[0], message[2]) for message in messages}
  assert (0xEA, BUSES.CAM) in addresses
  command = "LFA_ALT" if angle else "LFA"
  assert ((0xCB if angle else 0x12A), BUSES.ECAN) in addresses
  mdps = decode(messages, "MDPS", BUSES.CAM)
  output = decode(messages, command, BUSES.ECAN)
  if angle:
    assert mdps["LFA2_ACTIVE"] == 2
    assert output["LKAS_ANGLE_ACTIVE"] == (2 if active else 1)
    assert output["LKAS_ANGLE_CMD"] == pytest.approx(-5.2)
    assert output["LKAS_ANGLE_MAX_TORQUE"] == (60 if active else 0)
  else:
    assert mdps["LKA_ACTIVE"] == 1
    assert output["LKA_MODE"] == 2
    assert output["STEER_REQ"] == int(active)
    assert output["TORQUE_REQUEST"] == (40 if active else 0)


def test_angle_control_does_not_admit_a_torque_only_camera_sample():
  drive = Drive(angle=True)
  drive.cam.vl["LFA"]
  drive.receive("MDPS")
  drive.receive("LFA")
  drive.admit()
  assert not drive.state.camera_scc_steering_ready
  assert drive.output(active=True) == []


def test_angle_control_preserves_optional_legacy_lfa_and_emergency_commands():
  drive = Drive(angle=True)
  drive.cam.vl["LFA"]
  drive.receive("LFA")
  drive.ready()
  drive.state.adrv_0x161 = {"ALERTS_1": 11}
  messages = drive.output(active=True)
  angle = decode(messages, "LFA_ALT", BUSES.ECAN)
  torque = decode(messages, "LFA", BUSES.ECAN)
  assert angle["LKAS_ANGLE_ACTIVE"] == 2
  assert angle["LKAS_ANGLE_CMD"] == pytest.approx(6.4)
  assert angle["LKAS_ANGLE_MAX_TORQUE"] == 51
  assert torque["LKA_MODE"] == 1
  assert torque["STEER_REQ"] == 1
  assert torque["TORQUE_REQUEST"] == 25


def test_touch_forwarding_starts_with_the_pair_and_keeps_its_existing_checksum():
  drive = Drive()
  drive.pt.vl["STEER_TOUCH_2AF"]
  drive.receive("STEER_TOUCH_2AF", TOUCH_DETECT=1, TOUCH1=10, TOUCH2=20)
  drive.state.steer_touch_2af = drive.pt.vl["STEER_TOUCH_2AF"]
  assert drive.output(frame=20) == []
  drive.ready()
  messages = drive.output(frame=20)
  touch = next(message[1] for message in messages if message[0] == 0x2AF)
  assert touch[0] == hyundaicanfd.hyundai_crc8(touch[1:8])
  parser = CANParser(DBC, [("STEER_TOUCH_2AF", 10)], BUSES.CAM)
  parser.update([(START, messages)])
  assert parser.vl["STEER_TOUCH_2AF"]["TOUCH_DETECT"] == 3
  assert parser.vl["STEER_TOUCH_2AF"]["TOUCH1"] == 50
  assert parser.vl["STEER_TOUCH_2AF"]["TOUCH2"] == 50


def test_source_gap_after_admission_does_not_silently_hand_back_steering():
  drive = Drive()
  drive.ready()
  drive.pt.update([(START + 1_000_000_000, [])])
  drive.cam.update([(START + 1_000_000_000, [])])
  drive.admit()
  assert drive.state.camera_scc_steering_ready
  messages = drive.output(active=True)
  assert decode(messages, "LFA", BUSES.ECAN)["STEER_REQ"] == 1
  assert decode(messages, "MDPS", BUSES.CAM)["LKA_ACTIVE"] == 1


def test_existing_hda_warning_does_not_deadlock_the_coordinated_feedback_start():
  drive = Drive()
  drive.state.lfahda_cluster = {"HDA_OptUsmSta": 7, "HDA_InfoPUDis": 4}
  drive.state.ccnc_0x162 = {"FAULT_HDA": 1}
  drive.ready()
  messages = drive.output(active=False)
  assert decode(messages, "LFA", BUSES.ECAN)["STEER_REQ"] == 0
  assert decode(messages, "MDPS", BUSES.CAM)["LKA_ACTIVE"] == 1
  assert drive.state.lfahda_cluster == {"HDA_OptUsmSta": 7, "HDA_InfoPUDis": 4}
  assert drive.state.ccnc_0x162["FAULT_HDA"] == 1


def test_fresh_pair_is_bound_before_the_old_ready_count_121(monkeypatch):
  drive = Drive(registered=False)
  drive.state.controls_ready_count = 49
  monkeypatch.setattr(carstate, "Params", lambda: SimpleNamespace(get_bool=lambda _key: True))
  drive.receive("MDPS")
  drive.receive("LFA")
  drive.state.monitor_fingerprint({Bus.pt: drive.pt, Bus.cam: drive.cam}, canfd=True)
  assert drive.state.controls_ready_count == 50
  drive.admit()
  assert drive.output() == []
  drive.receive("MDPS", timestamp=START + 10_000_000)
  drive.receive("LFA", timestamp=START + 10_000_000)
  drive.admit()
  assert drive.state.controls_ready_count < 121
  assert drive.state.camera_scc_steering_ready
  assert decode(drive.output(), "MDPS", BUSES.CAM)["LKA_ACTIVE"] == 1


def test_late_camera_arrival_after_discovery_still_completes_the_pair():
  drive = Drive(registered=False)
  drive.state.controls_ready_count = 201
  drive.receive("MDPS")
  drive.admit()
  assert not drive.state.camera_scc_steering_ready
  assert drive.state.mdps is None
  drive.receive("MDPS", timestamp=START + 10_000_000)
  drive.receive("LFA", timestamp=START + 10_000_000)
  drive.admit()
  assert not drive.state.camera_scc_steering_ready
  drive.receive("MDPS", timestamp=START + 20_000_000)
  drive.receive("LFA", timestamp=START + 20_000_000)
  drive.admit()
  assert drive.state.camera_scc_steering_ready


@pytest.mark.parametrize("active", (False, True))
def test_non_camera_scc_command_generation_keeps_its_existing_behavior(active):
  drive = Drive(camera=False)
  drive.ready()
  assert not drive.state.camera_scc_steering_ready
  messages = hyundaicanfd.create_steering_messages(
    drive.output_packer, drive.params, BUSES, active, active, 40 if active else 0, 0, 0, False,
  )
  # On HDA2 without OP longitudinal control, this is the legacy LKAS path.
  parser = CANParser(DBC, [("LKAS", 100)], BUSES.ACAN)
  parser.update([(START, messages)])
  assert parser.vl["LKAS"]["STEER_REQ"] == int(active)
  assert parser.vl["LKAS"]["TORQUE_REQUEST"] == (40 if active else 0)


def lfa_payload(messages):
  return next(message[1] for message in messages if message[0] == 0x12A and message[2] == BUSES.ECAN)


def changed_bits(before, after):
  return {bit for bit in range(len(before) * 8) if (before[bit // 8] ^ after[bit // 8]) >> (bit % 8) & 1}


def lane_display(drive, frame, *, active=True, enabled=None):
  return decode(drive.output(active=active, enabled=enabled, frame=frame), "LFA", BUSES.ECAN)["LKA_ACTIVE"]


# The cluster lane lines (LKA_ACTIVE, 1 left, 2 right) are grey, and only the requested side turns white, in the rhythm
# of the turn signal: 35 frames grey, 35 frames white. Cruise engagement makes no difference.
GREY, WHITE = 34, 35


@pytest.mark.parametrize("active,enabled", ((False, False), (False, True), (True, True)))
def test_cluster_lane_lines_stay_grey_without_a_request(active, enabled):
  drive = Drive()
  drive.ready()
  for frame in (0, GREY, WHITE, 69):
    output = decode(drive.output(active=active, enabled=enabled, frame=frame), "LFA", BUSES.ECAN)
    assert output["LKA_ACTIVE"] == 0
    assert output["HAS_LANE_SAFETY"] == 0
    assert output["LKA_MODE"] == 2
    assert output["STEER_REQ"] == int(active)
    assert output["TORQUE_REQUEST"] == (40 if active else 0)


def test_cluster_lane_lines_change_only_display_bits_never_panda_checked_ones():
  # Same idle command with and without a request: only LKA_ACTIVE (and the checksum) may differ.
  payloads = []
  for side in (0, 1, 2):
    drive = Drive()
    drive.ready()
    drive.state.MD.meta.clusterLaneIntentDirection = side
    payloads.append(lfa_payload(drive.output(active=False, frame=WHITE)))
  for side, payload in enumerate(payloads):
    display_bits = {26 + side} if side else set()
    assert display_bits <= changed_bits(payloads[0], payload) <= set(range(16)) | display_bits
    # panda's steering check: TORQUE_REQUEST bits 41-51 and STEER_REQ bit 52
    assert (((payload[6] & 0xF) << 7) | (payload[5] >> 1)) - 1024 == 0
    assert payload[6] >> 4 & 1 == 0


@pytest.mark.parametrize("side", (1, 2))
@pytest.mark.parametrize("frame,white", ((0, False), (34, False), (35, True), (69, True), (70, False), (104, False), (105, True)))
def test_cluster_intended_side_uses_stock_indicator_period(side, frame, white):
  drive = Drive()
  drive.ready()
  drive.state.MD.meta.clusterLaneIntentDirection = side
  output = decode(drive.output(active=True, frame=frame), "LFA", BUSES.ECAN)
  assert output["LKA_ACTIVE"] == (side if white else 0)
  assert output["STEER_REQ"] == 1
  assert output["TORQUE_REQUEST"] == 40
  assert output["HAS_LANE_SAFETY"] == 0
  assert output["LKA_MODE"] == 2

  # Compare equally initialized packers; only display and checksum may change.
  reference = Drive()
  reference.ready()
  before = lfa_payload(reference.output(active=True, frame=frame))
  actual = Drive()
  actual.ready()
  actual.state.MD.meta.clusterLaneIntentDirection = side
  after = lfa_payload(actual.output(active=True, frame=frame))
  display_bits = {26 + side} if white else set()
  assert display_bits <= changed_bits(before, after) <= set(range(16)) | display_bits


@pytest.mark.parametrize("side,stalk", ((1, "LEFT_BLINKER_TAP"), (2, "RIGHT_BLINKER_TAP")))
def test_one_touch_blinks_before_model_update(side, stalk):
  drive = Drive()
  drive.ready()
  drive.state.out.blinkerLever = 1
  drive.state.blinker_stalks = {stalk: 1}
  assert lane_display(drive, GREY) == 0
  assert lane_display(drive, WHITE) == side
  drive.state.out.blinkerLever = 0
  drive.state.MD.meta.clusterLaneIntentDirection = side
  assert lane_display(drive, 70 + WHITE) == side
  drive.state.MD.meta.clusterLaneIntentDirection = 0
  assert lane_display(drive, 70 + WHITE) == 0


@pytest.mark.parametrize("raw_on", (False, True))
def test_blink_period_does_not_depend_on_lamp_feedback(raw_on):
  drive = Drive()
  drive.ready()
  drive.state.MD.meta.clusterLaneIntentDirection = 1
  drive.state.out.blinkerLampFeedbackValid = True
  drive.state.out.leftBlinkerLampRaw = raw_on
  assert lane_display(drive, GREY) == 0
  assert lane_display(drive, WHITE) == 1


@pytest.mark.parametrize("side,stalk", ((1, "LEFT_BLINKER"), (2, "RIGHT_BLINKER")))
def test_latched_lever_blinks_its_side_and_hazards_alone_do_not(side, stalk):
  drive = Drive()
  drive.ready()
  drive.state.out.blinkerLever = 2
  drive.state.blinker_stalks = {stalk: 1}
  # The lever takes priority over a model request for the other side.
  drive.state.MD.meta.clusterLaneIntentDirection = 3 - side
  assert lane_display(drive, GREY) == 0
  assert lane_display(drive, WHITE) == side
  drive.state.MD.meta.clusterLaneIntentDirection = 0
  drive.state.out.blinkerLever = 0
  drive.state.blinker_stalks = {}
  drive.state.out.leftBlinker = drive.state.out.rightBlinker = True
  assert lane_display(drive, WHITE) == 0


def test_stale_model_request_is_ignored_and_engagement_makes_no_difference():
  drive = Drive()
  drive.ready()
  drive.state.MD.meta.clusterLaneIntentDirection = 2
  drive.state.MD_valid = False
  assert lane_display(drive, WHITE) == 0
  drive.state.MD_valid = True
  assert lane_display(drive, WHITE) == 2
  assert lane_display(drive, WHITE, active=False, enabled=False) == 2
