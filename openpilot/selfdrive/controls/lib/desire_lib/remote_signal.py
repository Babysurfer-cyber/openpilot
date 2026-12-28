"""Turn-signal and lane-change buttons of a Carrot Bluetooth remote.

Carrot Web > Tools > Bluetooth maps remote buttons to these actions (carrot/bluetooth/model.py):

  blinkerLeft / blinkerRight  the turn signal only: FLASHES flashes, like a lever tap. Never a lane change.
  laneLeft / laneRight        a one-touch lane change: the turn signal comes on first. Once the lamp is seen lit,
                              DesireHelper gets the same one-touch request as from the lever, so torque, BSD, lane
                              lines, LaneChangeDelay and the opposite-torque cancel all apply unchanged.

The lamp request goes to the car as modelV2.meta.remoteBlinker (CanfdBlinkerKick), apart from ATC's own request.
A lamp that does not come on within LAMP_TIMEOUT_S ends the request: no lane change without a visible signal.
Buttons are heard only while openpilot is engaged. A lane change that has not started ends with the engagement; one
that is under way keeps its turn signal, and a signal button finishes its flashes.
The lever, the hazard lamps, lost CAN data or leaving D end a remote request at once.
"""
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.carrot.bluetooth.model import CommandReader
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT

# From the request to the lit lamp: another side's lamp must go dark first (0.5 s debounce), then the parking ECU is
# asked to go quiet (two replies of up to 0.4 s) before the first SPAS frame (blinker_kick.py).
LAMP_TIMEOUT_S = 3.0
FLASHES = 3
FLASH_TIMEOUT_S = 4.0
# A one-touch request that DesireHelper did not take up, or that ended there, releases the lamp after this long.
IDLE_TIMEOUT_S = 0.3

LANE_ACTIONS = {"laneLeft": BLINKER_LEFT, "laneRight": BLINKER_RIGHT}
BLINKER_ACTIONS = {"blinkerLeft": BLINKER_LEFT, "blinkerRight": BLINKER_RIGHT}


class RemoteSignal:
  def __init__(self):
    self.lane_commands = CommandReader('lane')
    self.blinker_commands = CommandReader('blinker')
    self._clear()
    self.tapped = False      # a button was accepted on this frame
    self.one_touch = False   # this frame starts the one-touch request of a lane button (the lamp is lit)
    self.log_event = ""

  def _clear(self):
    self.side = BLINKER_NONE  # the lamp the car is asked to light
    self.lane = False         # a lane button; False: the lamp only
    self.pending = False      # lane button: still waiting for the lamp
    self.started = False      # lane button: DesireHelper has the one-touch request
    self.timer = 0.0
    self.idle = 0.0
    self.lit = False
    self.lit_timer = 0.0
    self.flashes = 0

  def _end(self, reason: str):
    name = "left" if self.side == BLINKER_LEFT else "right"
    self.log_event = f"Bluetooth {name} {'lane change' if self.lane else 'signal'}: {reason}"
    self._clear()

  def update(self, carstate, *, engaged: bool, lateral_active: bool, lane_change_allowed: bool, lever_used: bool):
    """Reads the remote and advances the request. Runs once per model frame, before the lane-change FSM."""
    self.tapped = self.one_touch = False
    self.log_event = ""
    drive = bool(carstate.canValid) and str(carstate.gearShifter) == "drive"
    lane = LANE_ACTIONS.get(self.lane_commands.read(allowed=engaged and drive and lane_change_allowed), BLINKER_NONE)
    blinker = BLINKER_ACTIONS.get(self.blinker_commands.read(allowed=engaged and drive), BLINKER_NONE)
    left_on, right_on = bool(carstate.leftBlinker), bool(carstate.rightBlinker)
    stop = ("lever" if lever_used else "hazard" if left_on and right_on else "no CAN or not in D" if not drive else
            "steering off" if self.lane and not lateral_active else "cruise off" if self.pending and not (self.started or engaged) else "")
    if stop:
      if self.side != BLINKER_NONE:
        self._end(f"ended ({stop})")
      return

    command = lane or blinker
    # A signal button toward a lane change that already runs changes nothing.
    if command != BLINKER_NONE and not (command == self.side and self.lane and lane == BLINKER_NONE):
      started = self.started and command == self.side and lane != BLINKER_NONE
      self._clear()
      self.side, self.lane, self.pending, self.started = command, lane != BLINKER_NONE, lane != BLINKER_NONE, started
      self.tapped = True
    if self.side == BLINKER_NONE:
      return

    own, opposite = (left_on, right_on) if self.side == BLINKER_LEFT else (right_on, left_on)
    self.timer += DT_MDL
    if self.lane:
      if self.pending:
        if own and not opposite:
          self.pending, self.started, self.one_touch = False, True, True
        elif self.timer >= LAMP_TIMEOUT_S:
          self._end("canceled, the turn signal did not light")
      return

    feedback = bool(getattr(carstate, "blinkerLampFeedbackValid", False))
    if feedback:
      own = bool(carstate.leftBlinkerLampRaw if self.side == BLINKER_LEFT else carstate.rightBlinkerLampRaw)
    if self.lit and not own:
      self.flashes += 1
    if own or self.lit_timer > 0.0:
      self.lit_timer += DT_MDL
    self.lit = own
    if (feedback and self.flashes >= FLASHES) or self.lit_timer >= FLASH_TIMEOUT_S:
      self._clear()
    elif self.lit_timer == 0.0 and self.timer >= LAMP_TIMEOUT_S:
      self._end("the turn signal did not light")

  def finish(self, *, requested: bool, canceled: bool) -> bool:
    """After the FSM: ends a lane button whose one-touch request is over. requested: the FSM still holds or runs it.
    True when it ended here."""
    if not self.started or self.pending:
      return False
    self.idle = 0.0 if requested else self.idle + DT_MDL
    if not canceled and self.idle < IDLE_TIMEOUT_S:
      return False
    self._clear()
    return True
