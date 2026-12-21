from types import SimpleNamespace as NS

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.hyundai.hyundaicanfd import create_acc_control_scc2
from opendbc.car.hyundai.stop_object import SignalStopObject, signal_stop_object_requested
from opendbc.car.hyundai.values import HyundaiFlags


def make_cs():
  return NS(
    scc_control={"ACC_ObjRelSpd": 0.0, "InfoDisplay": 5, "ZEROS_7": 1, "AccelLimitBandLower": 1.26},
    softHoldActive=0, paddle_button_prev=0,
    out=NS(aEgo=0.0, vEgo=0.3, vEgoRaw=0.3,
           wheelSpeeds=NS(fl=0.3, fr=0.3, rl=0.3, rr=0.3),
           canValid=True, gearShifter="drive", brakePressed=False, gasPressed=False,
           brakeHoldActive=False, parkingBrake=False, cruiseState=NS(available=True, standstill=True)),
  )


def send(cs, controller, *, requested=True, stopping=True, enabled=True, override=False):
  hud = NS(leadDistanceBars=2, leadVisible=False, signalStopObject=requested)
  msg, _ = create_acc_control_scc2(
    CANPacker("hyundai_canfd_generated"),
    NS(ECAN=0),
    enabled,
    -0.5,
    -0.5,
    stopping,
    override,
    30.0,
    hud,
    NS(carrot_cruise=0, jerk_u=2.0, jerk_l=1.0),
    cs,
    controller,
  )
  parser = CANParser("hyundai_canfd_generated", [("SCC_CONTROL", 50)], 0)
  parser.update([1_000_000_000, [msg]])
  return dict(parser.vl["SCC_CONTROL"]), msg[1]


def test_final_stop_object_adds_only_object_fields_and_crc():
  cs = make_cs()
  before = dict(cs.scc_control)
  old, old_bytes = send(cs, SignalStopObject(), requested=False)
  controller = SignalStopObject()
  new, new_bytes = send(cs, controller)
  assert controller.active
  assert (new["ACCMode"], new["StopReq"], new["HUD_LEAD_INFO"]) == (1, 1, 2)
  assert new["ACC_ObjDist"] == 3.0
  assert new["ACC_ObjRelSpd"] == pytest.approx(-cs.out.vEgo)
  assert new["ACC_ObjLatPos"] == 0.0
  changed = {k for k in new if new[k] != old[k]}
  # Without a lead the ms-xy frame carries no controllable object, so the object also sets SCC_ObjSta (HUD_LEAD_INFO) 2.
  assert changed <= {"ACC_ObjDist", "ACC_ObjRelSpd", "HUD_LEAD_INFO", "CHECKSUM"}
  assert {"ACC_ObjDist", "ACC_ObjRelSpd"} <= changed
  assert old_bytes != new_bytes and cs.scc_control == before
  # The stop itself stays ms-xy's: the object adds no aReq change.
  assert (new["aReqRaw"], new["aReqValue"]) == (old["aReqRaw"], old["aReqValue"])


@pytest.mark.parametrize(
  "field,value",
  [
    ("gasPressed", True),
    ("brakePressed", True),
    ("parkingBrake", True),
    ("brakeHoldActive", True),
    ("canValid", False),
    ("gearShifter", "reverse"),
    ("vEgo", 1.0),
    ("vEgo", float("nan")),
  ],
)
def test_interlocks_do_not_emit_synthetic_object(field, value):
  cs = make_cs()
  setattr(cs.out, field, value)
  controller = SignalStopObject()
  values, _ = send(cs, controller)
  assert not controller.active
  assert values["ACC_ObjDist"] != 3.0


@pytest.mark.parametrize("kwargs", [{"requested": False}, {"stopping": False}, {"enabled": False}, {"override": True}])
def test_object_releases_without_latching(kwargs):
  cs = make_cs()
  controller = SignalStopObject()
  send(cs, controller)
  assert controller.active
  values, _ = send(cs, controller, **kwargs)
  assert not controller.active and values["ACC_ObjDist"] == pytest.approx(204.6)


@pytest.mark.parametrize("which", ["leadOne", "leadTwo"])
def test_real_lead_wins_and_input_is_never_modified(which):
  cs = make_cs()
  lead = NS(status=True, dRel=8.0, vRel=-0.4, yRel=0.2)
  cs.radarState = NS(leadOne=None, leadTwo=None)
  setattr(cs.radarState, which, lead)
  controller = SignalStopObject()
  values, _ = send(cs, controller)
  assert not controller.active
  assert values["ACC_ObjDist"] == 8.0 and values["ACC_ObjRelSpd"] == pytest.approx(-0.4)
  assert lead.dRel == 8.0 and lead.vRel == -0.4


def setup_request():
  cp = structs.CarParams(brand="hyundai", flags=int(HyundaiFlags.CANFD | HyundaiFlags.CAMERA_SCC), openpilotLongitudinalControl=True)
  cs = structs.CarState(canValid=True, gearShifter="drive")
  cc = structs.CarControl(enabled=True, longActive=True)
  plan = NS(shouldStop=True, xState=3, hasLead=False)
  radar = NS(leadOne=NS(status=False), leadTwo=NS(status=False))
  return cp, cs, cc, plan, radar


@pytest.mark.parametrize("xstate,expected", [(0, False), (1, False), (2, False), (3, True), (4, False), (5, True), (6, False)])
def test_request_only_for_signal_stopping_states(xstate, expected):
  cp, cs, cc, plan, radar = setup_request()
  plan.xState = xstate
  assert signal_stop_object_requested(cp, cs, cc, plan, radar, inputs_ready=True) == expected


@pytest.mark.parametrize("block", ["classic", "no_camera", "other_brand", "invalid", "lead", "off", "pedal", "no_stop"])
def test_request_admission_scope(block):
  cp, cs, cc, plan, radar = setup_request()
  ready = True
  if block == "classic":
    cp.flags = int(HyundaiFlags.CAMERA_SCC)
  elif block == "no_camera":
    cp.flags = int(HyundaiFlags.CANFD)
  elif block == "other_brand":
    cp.brand = "toyota"
  elif block == "invalid":
    ready = False
  elif block == "lead":
    radar.leadTwo.status = True
  elif block == "off":
    cc.longActive = False
  elif block == "pedal":
    cs.gasPressed = True
  elif block == "no_stop":
    plan.shouldStop = False
  assert not signal_stop_object_requested(cp, cs, cc, plan, radar, inputs_ready=ready)
