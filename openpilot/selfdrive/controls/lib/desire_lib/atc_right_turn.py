"""When the driving model is told about an ATC right turn (AtcRightTurnAssist), and a slightly earlier steering command.

The driving model gets the turn as a pulse and remembers it for about 5 s. DesireHelper sends that pulse once, when the
road edge about 38 m ahead opens (maneuver_classifier edge_far). A right turn is driven along the kerb, so that edge often
stays close until the car is nearly turning: in the logged drives about half of the pulses came less than 2 s before the
turn. Others came so early that the model had dropped them again by the time the car turned, mostly after a stop.

With AtcRightTurnAssist 1 or 2 the pulse is sent about LEAD_S before the turn, estimated from the guidance distance and the
speed, unless DesireHelper sent it before. It is sent again only when the model has forgotten it (older than MEMORY_S and
the model's own turn state is gone), the car moves and has not started turning. A second pulse while the first one is alive
makes the model start the turn over: its steering was 20 to 40 % weaker for the next second or so in the offline runs, so
DesireHelper's own later pulse is left out too in that time. Only the model input changes (DesireHelper.model_desire, read
by modeld): modelV2.meta.desire, the lamp, the speed, BSD and the lane change state machine do not.

With 2 the steering command is also taken from up to STEER_LEAD_S further along the model's path while that asks for more
right curvature, so that the steering starts earlier; the end of the turn does not move. This needs a model that steers
from its path: the ones with their own steering output (Scarab) keep it.

Logs and offline runs of the SC model only; not validated on the vehicle.
"""
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

MODE_OFF = 0
MODE_SIGNAL = 1
MODE_SIGNAL_AND_STEER = 2

LEAD_S = 3.5             # first pulse this long before the turn
MEMORY_S = 5.0           # the model's desire history: a pulse is gone after this
TURN_PROB_KNOWN = 0.5    # the model still reports the turn itself
TURN_BEFORE_POINT_M = 17.0  # the logged right turns began about this far before the guidance point (median)
MIN_SPEED = 2.0          # m/s, for the time estimate only
MOVING_SPEED = 0.8       # m/s: no pulse while stopped (a red light, a pedestrian)
PASSED_M = -20.0         # past the point without having turned: no more pulses for this turn

STEER_LEAD_S = 0.3
STEER_LEAD_SPEED_KPH = (25.0, 30.0)  # full lead up to the first, none from the second
STEER_LEAD_RATE = 0.6    # s/s: a change of the lead is spread over 0.5 s

TURN_RIGHT = log.Desire.turnRight
NONE = log.Desire.none
# Replaced by the held turn request. Any other request (a lane change) goes to the model unchanged.
REPLACED = (NONE, log.Desire.keepRight)


class AtcRightTurnAssist:
  def __init__(self):
    self.model_desire = NONE   # what the model is told; equals DesireHelper.desire unless a turn is being signaled
    self.steer_lead = False    # read by modeld (SteerLead)
    self.event = ""            # kept until DesireHelper logs it
    self.prev_base = NONE
    self.pulse_age = MEMORY_S
    self.pulse_pending = False
    self.signaled = 0          # pulses requested here for the current approach

  def take_event(self) -> str:
    event, self.event = self.event, ""
    return event

  def _release(self, base):
    self.model_desire = base
    self.steer_lead = False
    self.pulse_pending = False
    self.signaled = 0

  def update(self, *, mode: int, active: bool, turning: bool, driver_against: bool, remaining: float, v_ego: float,
             turn_prob: float, base, dt: float = DT_MDL) -> None:
    """active: ATC's own right turn request leads this frame. turning: the car has started to turn (wheel or heading).
    remaining: m to the guidance point. turn_prob: the model's own right turn state (modelV2.meta.desireState).
    base: DesireHelper.desire of this frame."""
    base_pulse = base == TURN_RIGHT and self.prev_base != TURN_RIGHT
    self.prev_base = base
    self.pulse_age += dt

    if mode <= MODE_OFF or not active or base not in (*REPLACED, TURN_RIGHT):
      if base_pulse:
        self.pulse_age = 0.0
      self._release(base)
      return

    holding = self.model_desire == TURN_RIGHT
    remembered = self.pulse_age < MEMORY_S or turn_prob >= TURN_PROB_KNOWN
    if base_pulse:
      self.pulse_pending = not (holding and remembered)
    elif (not remembered and not turning and not driver_against and v_ego >= MOVING_SPEED and remaining >= PASSED_M
          and (self.signaled > 0 or base == TURN_RIGHT
               or (remaining - TURN_BEFORE_POINT_M) / max(v_ego, MIN_SPEED) <= LEAD_S)):
      self.pulse_pending = True
      self.signaled += 1
      self.event = f"ATC right turn: model signal {self.signaled} remaining={remaining:.0f}m v={v_ego * 3.6:.0f}"
    if self.pulse_pending:
      self.pulse_age = 0.0

    if self.pulse_pending and holding:
      self.model_desire = NONE  # the model reads rising edges only: one empty frame before the next pulse
    elif self.pulse_pending:
      self.model_desire = TURN_RIGHT
      self.pulse_pending = False
    elif not holding:
      self.model_desire = base
    self.steer_lead = mode >= MODE_SIGNAL_AND_STEER and not driver_against and (self.model_desire == TURN_RIGHT or self.pulse_pending)


class SteerLead:
  """Seconds by which the steering command looks further along the model's path (modeld)."""

  def __init__(self):
    self.lead_s = 0.0

  def update(self, active: bool, v_ego: float, dt: float = DT_MDL) -> float:
    low, high = STEER_LEAD_SPEED_KPH
    share = min(max((high - v_ego * CV.MS_TO_KPH) / (high - low), 0.0), 1.0)
    target = STEER_LEAD_S * share if active else 0.0
    step = STEER_LEAD_RATE * dt
    self.lead_s += min(max(target - self.lead_s, -step), step)
    return self.lead_s
