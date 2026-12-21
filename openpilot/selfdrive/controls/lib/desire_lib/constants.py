from openpilot.cereal import log
from openpilot.common.constants import CV

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = log.Desire

LANE_CHANGE_SPEED_MIN = 25 * CV.KPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.0

BLINKER_NONE = 0
BLINKER_LEFT = 1
BLINKER_RIGHT = 2
BLINKER_BOTH = 3

# modelV2.meta.autoOvertakeAccelState: longitudinal permission, independent of the HUD.
OVERTAKE_ACCEL_IDLE = 0       # ordinary ramp-out (mode 1 behavior)
OVERTAKE_ACCEL_ACTIVE = 1     # approved/active overtake; ramp in
OVERTAKE_ACCEL_INHIBIT = 2    # mode 2 without a valid left overtake: no residual boost

# modelV2.meta.laneChangeWaitReason: why a pending (preLaneChange) request is not allowed to start.
# selfdrived shows the alert from this, so the HUD never invites a start that the start gate refuses.
LANE_CHANGE_WAIT_NONE = 0
LANE_CHANGE_WAIT_BSD = 1        # BSD detected or in its hold, and torque cannot override it
LANE_CHANGE_WAIT_BSD_DATA = 2   # the blind-spot sensors of that side cannot report a clear lane
LANE_CHANGE_WAIT_LAMP = 3       # ATC: LaneChangeDelay or the physical turn-signal confirmation is still pending
LANE_CHANGE_WAIT_NOT_READY = 4  # another start condition is not met (LaneChangeDelay, target lane, side object,
                                # one-touch lamp guard, overtake readiness): torque toward the change would not start it

DESIRES = {
  LaneChangeDirection.none: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.none,
    LaneChangeState.laneChangeFinishing: log.Desire.none,
  },
  LaneChangeDirection.left: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeLeft,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeLeft,
  },
  LaneChangeDirection.right: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeRight,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeRight,
  },
}

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}
