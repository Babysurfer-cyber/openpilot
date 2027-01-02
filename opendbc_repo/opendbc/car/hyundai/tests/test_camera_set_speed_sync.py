"""CameraSetSpeedSync: the camera's stock set speed follows openpilot's so a device drop-out keeps the speed."""
from types import SimpleNamespace
from opendbc.car.hyundai.hyundaicanfd import CameraSetSpeedSync

PRESS = 12  # inside the 10 < frame % 30 <= 16 pulse window
IDLE = 20


def test_presses_toward_the_target_only_inside_the_pulse_window():
  s = CameraSetSpeedSync()
  assert s.button(87.4, 80, PRESS) == 1  # + (RES_ACCEL)
  assert s.button(87.4, 81, IDLE) == 0
  assert s.button(70, 81, PRESS) == 2  # - (SET_DECEL) for a new target


def test_equal_or_unknown_camera_speed_sends_nothing():
  s = CameraSetSpeedSync()
  assert s.button(87, 87, PRESS) == 0
  assert s.button(87, 0, PRESS) == 0


def test_overshoot_stops_for_that_target_but_not_the_next():
  s = CameraSetSpeedSync()
  assert s.button(87, 85, PRESS) == 1
  assert s.button(87, 90, PRESS) == 0  # stepped past (5/10 km/h steps): do not toggle
  assert s.button(87, 90, PRESS) == 0
  assert s.button(95, 90, PRESS) == 1


def test_reaching_the_target_resets_the_direction():
  s = CameraSetSpeedSync()
  assert s.button(87, 86, PRESS) == 1
  assert s.button(87, 87, PRESS) == 0
  assert s.button(87, 88, PRESS) == 2  # camera moved later (e.g. driver): approach again, not an overshoot


def test_target_outside_the_stock_range_is_left_alone():
  s = CameraSetSpeedSync()
  assert s.button(20, 30, PRESS) == 0 and not s.busy
  assert s.button(250, 180, PRESS) == 0 and not s.busy
  assert s.button(25, 25, PRESS) == 0 and s.button(25, 30, PRESS) == 0  # 25 mph: never pushed up to the 30 floor


GAP_PRESS = 112  # inside the 10 < frame % 100 <= 16 window (one press per second)


def test_gap_presses_until_the_camera_matches_the_target():
  from opendbc.car.hyundai.hyundaicanfd import CameraGapSync
  s = CameraGapSync()
  assert s.button(1, 4, GAP_PRESS) == 3  # GAP_DIST
  assert s.button(1, 4, GAP_PRESS + 50) == 0  # outside the window
  assert s.button(1, 1, GAP_PRESS + 100) == 0
  assert s.button(1, 0, GAP_PRESS) == 0  # camera gap unknown


def test_gap_sync_gives_up_when_the_camera_does_not_follow():
  from opendbc.car.hyundai.hyundaicanfd import CameraGapSync
  s = CameraGapSync()
  sent = sum(s.button(2, 4, GAP_PRESS + 100 * i) == 3 for i in range(20))
  assert sent == CameraGapSync.MAX_PRESSES
  assert s.button(3, 4, GAP_PRESS + 3000) == 3  # a new target tries again


class StyleCamera:
  """The EV6 stock SCC gap: a 1.1 s hold switches the driving style (14) on or off, a short press moves one gap."""
  def __init__(self, gap, leaves_to=3):
    self.gap, self.leaves_to, self.pressed, self.held = gap, leaves_to, None, False

  def rx(self, button, frame):
    if button == 3:
      if self.pressed is None:
        self.pressed, self.held = frame, False
      elif not self.held and frame - self.pressed >= 110:
        self.gap, self.held = self.leaves_to if self.gap == 14 else 14, True
    elif self.pressed is not None:
      if not self.held and self.gap != 14:
        self.gap = self.gap % 4 + 1
      self.pressed = None


def _run(sync, camera, target, frames, gate=lambda frame: True):
  sent = []
  for frame in frames:
    button = sync.button(target, camera.gap, frame) if gate(frame) else 0
    camera.rx(button, frame)
    sent.append(button)
  return sent


def test_gap_sync_leaves_the_driving_style_and_then_matches():
  from opendbc.car.hyundai.hyundaicanfd import CameraGapSync
  # ms-xy1.0 drives e4b-e88: the camera at 14 (driving style) all the way
  for target in (1, 2, 3, 4):
    for leaves_to in (3, 4):
      camera = StyleCamera(14, leaves_to)
      _run(CameraGapSync(), camera, target, range(0, 1000, 2))
      assert camera.gap == target


def test_the_hold_ends_as_soon_as_the_camera_leaves_the_driving_style():
  from opendbc.car.hyundai.hyundaicanfd import CameraGapSync
  camera = StyleCamera(14, 3)
  sent = _run(CameraGapSync(), camera, 3, range(0, 1000, 2))
  assert sent.count(3) == 56 and sent[:56] == [3] * 56  # 1.1 s, one press, nothing after it


def test_a_hold_that_was_cut_short_starts_again():
  from opendbc.car.hyundai.hyundaicanfd import CameraGapSync
  camera = StyleCamera(14, 3)
  sync = CameraGapSync()
  _run(sync, camera, 3, range(0, 500, 2), gate=lambda frame: not 50 <= frame < 100)
  assert camera.gap == 3  # accelerator at 0.5 s: released, 2 s of rest, then a whole hold
  camera = StyleCamera(14, 3)
  _run(CameraGapSync(), camera, 3, range(0, 3000, 2), gate=lambda frame: frame % 300 < 60 or frame > 2400)
  assert camera.gap == 3  # many short attempts do not use up the full holds


def test_the_hold_gives_up_when_the_camera_stays_in_the_driving_style():
  from opendbc.car.hyundai.hyundaicanfd import CameraGapSync
  sync = CameraGapSync()
  sent = [sync.button(3, 14, frame) for frame in range(0, 6000, 2)]
  holds = sum(1 for before, now in zip([0] + sent, sent, strict=False) if now == 3 and before == 0)
  assert holds == CameraGapSync.MAX_HOLDS and sent[-1] == 0
  assert sync.button(4, 14, 6000) == 3  # a new target tries again
  assert CameraGapSync().button(0, 14, 0) == 0  # no gap of our own


def test_the_set_speed_waits_while_gap_is_held():
  from opendbc.car.hyundai.hyundaicanfd import CameraSync
  s = CameraSync()
  assert s.button(_cs(vset=90, gap=14), 300) == 3
  assert all(s.button(_cs(vset=80, gap=14), frame) == 3 for frame in range(302, 400, 2))


def test_jump_guard_waits_while_faster_than_the_camera():
  # faster than VSetDis, a stock press SETS VSetDis to the current speed (route 89 seg20: 81 -> 127)
  s = CameraSetSpeedSync()
  assert s.button(100, 80, PRESS, v_ego=95) == 1     # + jump lands at 95, still under the target
  s = CameraSetSpeedSync()
  assert s.button(100, 80, PRESS, v_ego=101) == 0 and s.busy  # + jump would land past 100: wait
  assert s.button(100, 80, PRESS, v_ego=100.4) == 1  # at the target (cluster speed rounds to 100): press
  s = CameraSetSpeedSync()
  assert s.button(70, 80, PRESS, v_ego=81) == 0 and s.busy    # - would jump UP to 81: wait
  assert s.button(70, 80, PRESS, v_ego=80) == 2


def test_busy_only_while_working_toward_a_valid_target():
  s = CameraSetSpeedSync()
  assert s.button(87, 80, IDLE) == 0 and s.busy       # outside the press window but not there yet
  assert s.button(87, 87, PRESS) == 0 and not s.busy
  assert s.button(87, 255, PRESS) == 0 and not s.busy  # 255 = MAIN off: no valid set speed
  assert s.button(87, 85, PRESS) == 1 and s.busy
  assert s.button(87, 90, PRESS) == 0 and not s.busy   # overshoot: done for this target


def _cs(acc_mode=1, vset=80, gap=2, kph=80., set_kph=90.):
  return SimpleNamespace(scc_control={"VSetDis": vset, "DISTANCE_SETTING": gap}, ACCMode=acc_mode, is_metric=True,
                         out=SimpleNamespace(vEgo=kph / 3.6, vEgoCluster=kph / 3.6, vCruiseCluster=set_kph))


def test_sync_runs_only_while_the_stock_scc_plainly_cruises():
  from opendbc.car.hyundai.hyundaicanfd import CameraSync
  assert CameraSync().button(_cs(), PRESS) == 1
  assert CameraSync().button(_cs(acc_mode=2), PRESS) == 0  # gas override: a press sets VSetDis to the speed
  assert CameraSync().button(_cs(acc_mode=3), PRESS) == 0
  assert CameraSync().button(_cs(vset=255), PRESS) == 0    # MAIN off
  assert CameraSync().button(_cs(set_kph=255), PRESS) == 0  # no cruise set speed
  assert CameraSync().button(_cs(kph=2.), PRESS) == 0      # standstill: + would resume from hold
  cs = _cs()
  cs.scc_control = None
  assert CameraSync().button(cs, PRESS) == 0


def test_target_is_the_cruise_set_speed_not_the_displayed_speed():
  from opendbc.car.hyundai.hyundaicanfd import CameraSync
  # at a red light the displayed speed follows the plan down; the camera keeps the driver's 80
  assert CameraSync().button(_cs(vset=80, gap=3, set_kph=80, kph=60), PRESS) == 0


def test_driver_press_holds_the_sync_for_a_second():
  from opendbc.car.hyundai.hyundaicanfd import SYNC_DRIVER_HOLD_FRAMES, CameraSync
  s = CameraSync()
  s.note_driver(PRESS, True)
  assert s.button(_cs(), PRESS + 2 * 30) == 0       # 0.6 s later: still waiting
  s.note_driver(PRESS + 2 * 30, False)
  assert s.button(_cs(), PRESS + 4 * 30) == 1       # 1.2 s later: sync again
  assert PRESS + 4 * 30 - PRESS > SYNC_DRIVER_HOLD_FRAMES


def test_gap_waits_until_the_set_speed_is_done():
  from opendbc.car.hyundai.hyundaicanfd import CameraSync
  s = CameraSync()
  assert GAP_PRESS % 30 > 16  # a frame where the speed sync has no press of its own
  assert s.button(_cs(vset=80, gap=2), GAP_PRESS) == 0   # speed still busy
  assert s.button(_cs(vset=90, gap=2), GAP_PRESS) == 3   # now the gap
  # waiting on the jump guard also holds the gap back
  assert CameraSync().button(_cs(vset=80, gap=2, kph=100), GAP_PRESS) == 0


def test_a_different_button_waits_for_a_release():
  from opendbc.car.hyundai.hyundaicanfd import SYNC_SWITCH_FRAMES, CameraSync
  s = CameraSync()
  assert [s.button(_cs(vset=90, gap=2), f) for f in (312, 314, 316)] == [3, 3, 3]  # one GAP press (60 ms)
  assert s.button(_cs(vset=91, gap=2), 342) == 0          # - inside SYNC_SWITCH_FRAMES after it: not yet
  assert 372 - 316 > SYNC_SWITCH_FRAMES
  assert s.button(_cs(vset=91, gap=2), 372) == 2          # next speed window: -
  s = CameraSync()
  assert s.button(_cs(vset=89, gap=2), 312) == 1          # +
  assert s.button(_cs(vset=90, gap=2), 314) == 0          # GAP right after +: not yet
  assert s.button(_cs(vset=90, gap=2), 412) == 3          # next gap window


def _buttons_to_camera(monkeypatch, bars=3, gap=2):
  """button_at(frame, pressed): the CRUISE_BUTTONS create_ccnc_messages sends to the camera; plus the cs and cc used."""
  from opendbc.car import structs
  from opendbc.car.hyundai import hyundaicanfd
  from opendbc.car.hyundai.values import HyundaiFlags
  monkeypatch.setattr(hyundaicanfd, 'Params', lambda: SimpleNamespace(get_int=lambda key: 1, get=lambda key: '0'))
  for attr in ('_camera_sync', '_lane_line_check', '_blink_hold'):
    monkeypatch.delattr(hyundaicanfd.create_ccnc_messages, attr, raising=False)
  sent = []
  packer = SimpleNamespace(make_can_msg=lambda name, bus, values, **kw: sent.append((name, dict(values))) or (0, b'', bus))
  cs = SimpleNamespace(out=structs.CarState(vEgo=22., vEgoCluster=22., vCruiseCluster=80., canValid=True, gearShifter="drive"),
                       MD=None, lfahda_cluster=None, cruise_btns_msg_canfd="CRUISE_BUTTONS", MainMode_ACC=True, ACCMode=1,
                       adrv_0x1ea=None, adrv_0x161=None, adrv_0x200=None, ccnc_0x162=None, is_metric=True,
                       scc_control={"InfoDisplay": 0, "VSetDis": 80, "DISTANCE_SETTING": gap})
  cc = structs.CarControl(enabled=True)
  cc.hudControl.leadDistanceBars = bars

  def button_at(frame, pressed=0):
    sent.clear()
    buttons = {"LFA_BTN": 0, "CRUISE_BUTTONS": pressed}
    hyundaicanfd.create_ccnc_messages(SimpleNamespace(flags=HyundaiFlags.CAMERA_SCC, openpilotLongitudinalControl=True),
                                      packer, SimpleNamespace(ECAN=0, CAM=2), frame, cc, cs, cc.hudControl, 0, 0, 0,
                                      False, 0, False, 0, cruise_buttons_msg=buttons)
    assert buttons["CRUISE_BUTTONS"] == pressed  # the message openpilot itself reads is not touched
    return [v["CRUISE_BUTTONS"] for name, v in sent if name == "CRUISE_BUTTONS"][0]

  return button_at, cs, cc


def test_create_ccnc_messages_notes_every_driver_press(monkeypatch):
  button_at, _, _ = _buttons_to_camera(monkeypatch)
  assert button_at(22, pressed=3) == 0  # the driver's own GAP is for openpilot only
  assert button_at(112) == 0            # 0.9 s later: the gap sync still waits
  assert button_at(212) == 3            # over 1 s: the sync presses GAP (camera 2 -> 3)


def test_the_drivers_gap_button_never_reaches_the_camera(monkeypatch):
  button_at, _, cc = _buttons_to_camera(monkeypatch, gap=3)
  for enabled in (True, False):
    cc.enabled = enabled
    assert all(button_at(frame, pressed=3) == 0 for frame in range(1000, 1200, 2))  # a long press: driving mode
    assert [button_at(1300, pressed=button) for button in (1, 2, 4)] == [1, 2, 4]


def test_the_camera_ends_at_gap_3_whatever_gap_openpilot_has(monkeypatch):
  for bars in (1, 2, 3, 4):
    for start in (1, 2, 3, 4, 14):
      button_at, cs, cc = _buttons_to_camera(monkeypatch, bars=bars, gap=start)
      camera = StyleCamera(start, leaves_to=4)
      moves = []
      for frame in range(0, 3000, 2):
        # the driver steps openpilot's gap at 12 s and holds GAP for the driving mode at 20 s
        pressed = 3 if 1200 <= frame < 1210 or 2000 <= frame < 2150 else 0
        if frame == 1210:
          cc.hudControl.leadDistanceBars = bars % 4 + 1
        before = camera.gap
        camera.rx(button_at(frame, pressed), frame)
        cs.scc_control["DISTANCE_SETTING"] = camera.gap
        if camera.gap != before:
          moves.append(frame)
      assert camera.gap == 3
      assert all(frame < 1000 for frame in moves)  # once there it stays, through both driver presses


def test_create_ccnc_messages_sends_no_sync_press_while_auto_hold_holds(monkeypatch):
  from opendbc.car import structs
  from opendbc.car.hyundai import hyundaicanfd
  from opendbc.car.hyundai.values import HyundaiFlags
  monkeypatch.setattr(hyundaicanfd, 'Params', lambda: SimpleNamespace(get_int=lambda key: 1, get=lambda key: '0'))
  for attr in ('_camera_sync', '_lane_line_check', '_blink_hold'):
    monkeypatch.delattr(hyundaicanfd.create_ccnc_messages, attr, raising=False)
  sent = []
  packer = SimpleNamespace(make_can_msg=lambda name, bus, values, **kw: sent.append((name, dict(values))) or (0, b'', bus))
  out = structs.CarState(vEgo=22., vEgoCluster=22., vCruiseCluster=90., canValid=True, gearShifter="drive", brakeHoldActive=True)
  cs = SimpleNamespace(out=out, MD=None, lfahda_cluster=None, cruise_btns_msg_canfd="CRUISE_BUTTONS", MainMode_ACC=False,
                       ACCMode=1, adrv_0x1ea=None, adrv_0x161=None, adrv_0x200=None, ccnc_0x162=None, is_metric=True,
                       scc_control={"InfoDisplay": 0, "VSetDis": 80, "DISTANCE_SETTING": 2})
  cc = structs.CarControl(enabled=True)
  cc.hudControl.leadDistanceBars = 3
  for frame in range(0, 400, 2):
    sent.clear()
    hyundaicanfd.create_ccnc_messages(SimpleNamespace(flags=HyundaiFlags.CAMERA_SCC, openpilotLongitudinalControl=True),
                                      packer, SimpleNamespace(ECAN=0, CAM=2), frame, cc, cs, cc.hudControl, 0, 0, 0,
                                      False, 1, False, 0, cruise_buttons_msg={"LFA_BTN": 0, "CRUISE_BUTTONS": 0})
    buttons = [v for name, v in sent if name == "CRUISE_BUTTONS"][0]
    assert buttons["CRUISE_BUTTONS"] == 0 and buttons.get("ADAPTIVE_CRUISE_MAIN_BTN", 0) == 0
