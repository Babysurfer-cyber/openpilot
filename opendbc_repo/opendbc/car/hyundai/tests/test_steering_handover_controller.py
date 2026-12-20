"""SteeringHandover wiring in the ms-xy CarController: angle control only, model input from the controller's SubMaster."""
from types import SimpleNamespace as NS

import pytest

from opendbc.car import Bus, structs
from opendbc.car.hyundai import carcontroller, hyundaicanfd
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from openpilot.cereal import messaging


class ModelSubMaster:
  """The controller reads radarState / modelV2 every frame; the model frame advances only when the test says so."""
  def __init__(self, services):
    self.msgs = {service: getattr(messaging.new_message(service), service) for service in services}
    self.seen = dict.fromkeys(services, False)
    self.valid = dict.fromkeys(services, False)
    self.alive = dict.fromkeys(services, False)
    self.recv_time = dict.fromkeys(services, 0.)
    self.msgs["modelV2"].position.yStd = [0.1] * 33

  def update(self, timeout=0):
    pass

  def __getitem__(self, service):
    return self.msgs[service]


def setup_controller(monkeypatch, *, angle=True, camera=True):
  params = NS(get_int=lambda key: 89 if key == "MaxAngleFrames" else 0, get_bool=lambda key: False,
              get=lambda key, *a, **kw: None, get_float=lambda key: 0.)
  monkeypatch.setattr(carcontroller, "Params", lambda: params)
  monkeypatch.setattr(hyundaicanfd, "Params", lambda: params)
  monkeypatch.setattr(carcontroller.messaging, "SubMaster", ModelSubMaster)
  # Keep the angle limits, the legacy ceiling and the steering packers; cluster/button paths are outside this fixture.
  monkeypatch.setattr(hyundaicanfd, "create_lfahda_cluster", lambda *a, **kw: [])
  monkeypatch.setattr(hyundaicanfd, "create_lfa_icon_non_camera_scc", lambda *a, **kw: [])
  monkeypatch.setattr(carcontroller.CarController, "create_button_messages", lambda *a, **kw: [])
  sent = []
  for name in ("create_steering_messages_camera_scc", "create_steering_messages"):
    original = getattr(hyundaicanfd, name)

    def capture(*args, _original=original, _name=name, **kwargs):
      # max_torque is the 10th positional argument of the camera packer and the 8th of the other one
      sent.append(args[9] if _name == "create_steering_messages_camera_scc" else args[7])
      return []
    monkeypatch.setattr(hyundaicanfd, name, capture)
  flags = HyundaiFlags.CANFD
  if angle:
    flags |= HyundaiFlags.ANGLE_CONTROL
  if camera:
    flags |= HyundaiFlags.CAMERA_SCC
  cp = structs.CarParams(carFingerprint=CAR.KIA_EV6, flags=int(flags), wheelbase=3.0, steerRatio=14.26)
  controller = carcontroller.CarController({Bus.pt: "hyundai_canfd_generated"}, cp)
  cs = NS(out=structs.CarState(canValid=True, steeringPressed=True, steeringTorque=300, vEgoRaw=15), is_metric=True,
          adrv_0x161=None, adrv_0x1ea=None, mdps=None, lfa_alt={}, lfa={}, camera_scc_steering_ready=False,
          camera_cruise_buttons=lambda now_nanos: None)
  cc = structs.CarControl(enabled=True, latActive=True)
  cc.actuators.steeringAngleDeg = 0.5
  return controller, cs, cc, sent


def step(controller, cs, cc, *, fresh=True):
  if fresh:
    controller.sm.msgs["modelV2"].frameId = controller.frame // 5 + 1
  return controller.update(cc.as_reader(), cs, (controller.frame + 1) * 10_000_000)


@pytest.mark.parametrize("camera", [False, True])
def test_handover_output_reaches_can_without_mutating_legacy(monkeypatch, camera):
  controller, cs, cc, sent = setup_controller(monkeypatch, camera=camera)
  calls = []

  def fake_update(**kwargs):
    calls.append(kwargs)
    return 123.0
  monkeypatch.setattr(controller.steer_handover, "update", fake_update)
  step(controller, cs, cc)
  assert sent == [123.0]
  assert calls[0]["mode"] == 3 and calls[0]["baseline"] == controller.lkas_max_torque != 123.0
  assert calls[0]["valid"]


@pytest.mark.parametrize("camera", [False, True])
def test_torque_control_does_not_call_handover(monkeypatch, camera):
  controller, cs, cc, sent = setup_controller(monkeypatch, angle=False, camera=camera)
  monkeypatch.setattr(controller.steer_handover, "update", lambda **kwargs: pytest.fail("torque control called the handover"))
  for _ in range(5):
    step(controller, cs, cc)
    assert sent[-1] == controller.lkas_max_torque  # torque control keeps the legacy ceiling


def test_stale_or_missing_model_input_is_invalid(monkeypatch):
  controller, cs, cc, sent = setup_controller(monkeypatch)
  calls = []

  def fake_update(**kwargs):
    calls.append(kwargs)
    return kwargs["baseline"]
  monkeypatch.setattr(controller.steer_handover, "update", fake_update)
  step(controller, cs, cc)
  assert calls[-1]["valid"]
  for _ in range(20):  # 200 ms without a new model frame
    step(controller, cs, cc, fresh=False)
  assert not calls[-1]["valid"]
  step(controller, cs, cc)
  controller.sm.msgs["modelV2"].position.yStd = [0.5] * 33  # uncertain model
  step(controller, cs, cc)
  assert not calls[-1]["valid"]


def test_disengagement_clears_authority(monkeypatch):
  controller, cs, cc, sent = setup_controller(monkeypatch)
  for _ in range(10):
    step(controller, cs, cc)
  cc.latActive = False
  step(controller, cs, cc)
  assert sent[-1] == 0
  assert controller.steer_handover.state == "waiting"
