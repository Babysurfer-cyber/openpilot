#!/usr/bin/env python3
"""Driving model daemon for the built-in Chronos 1.1 model.

Chronos 1.1 is the only driving model on this branch. It runs on the pinned
tinygrad in tinygrad_scarab/ (see scarab_runtime.py); custom models in
/data/models are not used. Everything after inference (action, DesireHelper,
carrot meta fields, message filling) is the same as on the base branch.
"""
import os
import sys
import time
import numpy as np
import cereal.messaging as messaging
from cereal import car, log
from cereal.messaging import PubMaster, SubMaster
from msgq.visionipc import VisionIpcClient, VisionStreamType
from opendbc.car.car_helpers import get_demo_car_params
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.common.gps import get_gps_location_service
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import config_realtime_process, DT_MDL
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.common.transformations.model import get_warp_matrix, medmodel_intrinsics
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.desire_lib.bus_lane_schedule import GPS_MAX_AGE_S
from openpilot.selfdrive.controls.lib.desire_lib.side_state import car_state_receipt_fresh
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, smooth_value, get_curvature_from_plan
from openpilot.selfdrive.modeld.fill_model_msg import fill_model_msg, fill_pose_msg, PublishState
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.selfdrive.modeld import scarab_runtime


PROCESS_NAME = "selfdrive.modeld.modeld"
SEND_RAW_PRED = os.getenv('SEND_RAW_PRED')
FRESH_INTERPRETER_ENV = 'CHRONOS_MODELD_FRESH'

LAT_SMOOTH_SECONDS = 0.13
LONG_SMOOTH_SECONDS = 0.3
MIN_LAT_CONTROL_SPEED = 0.3


def get_action_from_model(model_output: dict[str, np.ndarray], prev_action: log.ModelDataV2.Action,
                          lat_action_t: float, long_action_t: float, v_ego: float, lat_smooth_seconds: float, vEgoStopping: float) -> log.ModelDataV2.Action:
    plan = model_output['plan'][0]
    plan_accel, should_stop, _, desired_velocity_now = get_accel_from_plan(plan[:,Plan.VELOCITY][:,0],
                                                     plan[:,Plan.ACCELERATION][:,0],
                                                     ModelConstants.T_IDXS,
                                                     action_t=long_action_t,
                                                     vEgoStopping=vEgoStopping)
    if 'action' in model_output:
      # Chronos 1.1 outputs the lateral acceleration and acceleration for the requested action_t, as upstream reads them
      desired_accel = float(model_output['action'][0, 1])
      desired_curvature = float(model_output['action'][0, 0]) / max(2.5, v_ego) ** 2
    else:
      desired_accel = plan_accel
      desired_curvature = get_curvature_from_plan(plan[:,Plan.T_FROM_CURRENT_EULER][:,2],
                                                  plan[:,Plan.ORIENTATION_RATE][:,2],
                                                  ModelConstants.T_IDXS,
                                                  v_ego,
                                                  lat_action_t)
    desired_accel = smooth_value(desired_accel, prev_action.desiredAcceleration, LONG_SMOOTH_SECONDS)
    desired_velocity_now = smooth_value(desired_velocity_now, prev_action.desiredVelocity, LONG_SMOOTH_SECONDS)

    if v_ego > MIN_LAT_CONTROL_SPEED:
      desired_curvature = smooth_value(desired_curvature, prev_action.desiredCurvature, lat_smooth_seconds)
    else:
      desired_curvature = prev_action.desiredCurvature

    return log.ModelDataV2.Action(desiredCurvature=float(desired_curvature),
                                  desiredAcceleration=float(desired_accel),
                                  shouldStop=bool(should_stop),
                                  desiredVelocity=float(desired_velocity_now))

class FrameMeta:
  frame_id: int = 0
  timestamp_sof: int = 0
  timestamp_eof: int = 0

  def __init__(self, vipc=None):
    if vipc is not None:
      self.frame_id, self.timestamp_sof, self.timestamp_eof = vipc.frame_id, vipc.timestamp_sof, vipc.timestamp_eof


def ensure_fresh_interpreter(demo: bool) -> None:
  """Restart modeld in an interpreter that never imported the legacy tinygrad.

  The manager preimports every process module (driver monitoring imports the
  legacy tinygrad_repo runtime) and forks its children from that state. exec
  keeps the pid the manager tracks and starts from clean modules.
  """
  if os.environ.get(FRESH_INTERPRETER_ENV) == '1':
    if loaded := scarab_runtime.loaded_tinygrad():
      raise RuntimeError(f"tinygrad already imported in the fresh modeld interpreter: {loaded[:3]}")
    return
  os.environ[FRESH_INTERPRETER_ENV] = '1'
  sys.stdout.flush()
  sys.stderr.flush()
  os.execv(sys.executable, [sys.executable, '-m', 'openpilot.selfdrive.modeld.modeld'] + (['--demo'] if demo else []))


def _receipt_fresh(sm, now: float, service: str, max_age: float) -> bool:
  return sm.all_valid([service]) and 0.0 < sm.recv_time[service] <= now < sm.recv_time[service] + max_age


def _auto_overtake_inputs_valid(sm, now: float, car_state_fresh: bool) -> bool:
  # Check receipt times after inference as well. CarrotMan publishes at 20 Hz,
  # but is declared on-demand, so SubMaster does not age out its last route.
  max_ages = {"carControl": 0.1, "radarState": 10 * DT_MDL, "carrotMan": 10 * DT_MDL}
  return car_state_fresh and sm.all_valid(list(max_ages)) and all(
    0.0 < sm.recv_time[service] <= now < sm.recv_time[service] + max_age
    for service, max_age in max_ages.items()
  )


def main(demo=False):
  ensure_fresh_interpreter(demo)
  cloudlog.warning("modeld init")
  scarab_runtime.activate()
  from openpilot.selfdrive.modeld.scarab_model import ChronosModelState  # needs the pinned tinygrad

  # visionipc clients
  while True:
    available_streams = VisionIpcClient.available_streams("camerad", block=False)
    if available_streams:
      use_extra_client = VisionStreamType.VISION_STREAM_WIDE_ROAD in available_streams and VisionStreamType.VISION_STREAM_ROAD in available_streams
      main_wide_camera = VisionStreamType.VISION_STREAM_ROAD not in available_streams
      break
    time.sleep(.1)

  vipc_client_main_stream = VisionStreamType.VISION_STREAM_WIDE_ROAD if main_wide_camera else VisionStreamType.VISION_STREAM_ROAD
  vipc_client_main = VisionIpcClient("camerad", vipc_client_main_stream, True)
  vipc_client_extra = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD, False)
  cloudlog.warning(f"vision stream set up, main_wide_camera: {main_wide_camera}, use_extra_client: {use_extra_client}")

  while not vipc_client_main.connect(False):
    time.sleep(0.1)
  while use_extra_client and not vipc_client_extra.connect(False):
    time.sleep(0.1)

  cloudlog.warning(f"connected main cam with buffer size: {vipc_client_main.buffer_len} ({vipc_client_main.width} x {vipc_client_main.height})")
  if use_extra_client:
    cloudlog.warning(f"connected extra cam with buffer size: {vipc_client_extra.buffer_len} ({vipc_client_extra.width} x {vipc_client_extra.height})")

  # the warp is compiled per camera resolution, so the model loads after the cameras connect
  cam_w, cam_h = vipc_client_main.width, vipc_client_main.height
  st = time.monotonic()
  cloudlog.warning("loading model")
  model = ChronosModelState(cam_w, cam_h)
  model.warmup()
  cloudlog.warning(f"Chronos 1.1 {model.model_checkpoint} loaded in {time.monotonic() - st:.1f}s " +
                   f"(tinygrad {scarab_runtime.REVISION[:8]}), modeld starting")

  config_realtime_process(7, 54)

  # messaging
  pm = PubMaster(["modelV2", "drivingModelData", "cameraOdometry"])
  # comma GNSS for the Gyeongbu bus-lane section and the clock cross-check (bus_lane_schedule.py)
  gps_service = get_gps_location_service(Params())
  sm = SubMaster(["deviceState", "carState", "roadCameraState", "liveCalibration", "driverMonitoringState", "carControl", "liveDelay", "carrotMan",
                  "radarState", "controlsState", gps_service])

  publish_state = PublishState()
  params = Params()

  # setup filter to track dropped frames
  frame_dropped_filter = FirstOrderFilter(0., 10., 1. / ModelConstants.MODEL_RUN_FREQ)
  frame_id = 0
  last_vipc_frame_id = 0
  run_count = 0

  # Chronos light camera (sunnypilot modeld_v2/light_frame.py), same calibrated road camera.
  light_to_med = medmodel_intrinsics @ np.linalg.inv([[1000., 0., 256.], [0., 1000., 200.], [0., 0., 1.]])
  model_transform_light = np.zeros((3, 3), dtype=np.float32)
  model_transform_main = np.zeros((3, 3), dtype=np.float32)
  model_transform_extra = np.zeros((3, 3), dtype=np.float32)
  live_calib_seen = False
  buf_main, buf_extra = None, None
  meta_main = FrameMeta()
  meta_extra = FrameMeta()


  if demo:
    CP = get_demo_car_params()
  else:
    CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("modeld got CarParams: %s", CP.brand)

  # TODO this needs more thought, use .2s extra for now to estimate other delays
  # TODO Move smooth seconds to action function
  lat_delay = CP.steerActuatorDelay + .2 + LAT_SMOOTH_SECONDS
  long_delay = CP.longitudinalActuatorDelay + LONG_SMOOTH_SECONDS
  prev_action = log.ModelDataV2.Action()

  DH = DesireHelper()

  frame = 0
  custom_lat_delay = 0.0
  lat_smooth_seconds = LAT_SMOOTH_SECONDS
  vEgoStopping = params.get_float("VEgoStopping") * 0.01
  camera_yaw_trim_deg = params.get_float("CameraYawTrimDeg") * 0.01
  while True:
    frame += 1
    if frame % 100 == 0:
      custom_lat_delay = params.get_float("SteerActuatorDelay") * 0.01
      lat_smooth_seconds = params.get_float("LatSmoothSec") * 0.01
      long_delay = params.get_float("LongActuatorDelay")*0.01
      vEgoStopping = params.get_float("VEgoStopping") * 0.01
      camera_yaw_trim_deg = params.get_float("CameraYawTrimDeg") * 0.01

    if custom_lat_delay > 0.0:
      lat_delay = custom_lat_delay + lat_smooth_seconds
    else:
      lat_delay = sm["liveDelay"].lateralDelay + lat_smooth_seconds

    # Keep receiving frames until we are at least 1 frame ahead of previous extra frame
    while meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
      buf_main = vipc_client_main.recv()
      meta_main = FrameMeta(vipc_client_main)
      if buf_main is None:
        break

    if buf_main is None:
      cloudlog.debug("vipc_client_main no frame")
      continue

    if use_extra_client:
      # Keep receiving extra frames until frame id matches main camera
      while True:
        buf_extra = vipc_client_extra.recv()
        meta_extra = FrameMeta(vipc_client_extra)
        if buf_extra is None or meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
          break

      if buf_extra is None:
        cloudlog.debug("vipc_client_extra no frame")
        continue

      if abs(meta_main.timestamp_sof - meta_extra.timestamp_sof) > 10000000:
        cloudlog.error(f"frames out of sync! main: {meta_main.frame_id} ({meta_main.timestamp_sof / 1e9:.5f}),\
                         extra: {meta_extra.frame_id} ({meta_extra.timestamp_sof / 1e9:.5f})")

    else:
      # Use single camera
      buf_extra = buf_main
      meta_extra = meta_main

    sm.update(0)
    desire = DH.desire
    is_rhd = sm["driverMonitoringState"].isRHD
    frame_id = sm["roadCameraState"].frameId
    v_ego = max(sm["carState"].vEgo, 0.)
    #lateral_control_params = np.array([v_ego, lat_delay], dtype=np.float32)
    if sm.updated["liveCalibration"] and sm.seen['roadCameraState'] and sm.seen['deviceState']:
      device_from_calib_euler = np.array(sm["liveCalibration"].rpyCalib, dtype=np.float32)

      calib_done = sm["liveCalibration"].calStatus == log.LiveCalibrationData.Status.calibrated
      applied_yaw_trim_deg = camera_yaw_trim_deg if calib_done else 0.0

      if applied_yaw_trim_deg != 0.0:
        device_from_calib_euler[2] -= np.radians(applied_yaw_trim_deg)

      dc = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['roadCameraState'].sensor))]
      model_transform_main = get_warp_matrix(device_from_calib_euler, dc.ecam.intrinsics if main_wide_camera else dc.fcam.intrinsics, False).astype(np.float32)
      model_transform_light = (model_transform_main @ light_to_med).astype(np.float32)
      model_transform_extra = get_warp_matrix(device_from_calib_euler, dc.ecam.intrinsics, True).astype(np.float32)
      live_calib_seen = True

    traffic_convention = np.zeros(2)
    traffic_convention[int(is_rhd)] = 1

    vec_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
    if desire >= 0 and desire < ModelConstants.DESIRE_LEN:
      vec_desire[desire] = 1

    # tracked dropped frames
    vipc_dropped_frames = max(0, meta_main.frame_id - last_vipc_frame_id - 1)
    frames_dropped = frame_dropped_filter.update(min(vipc_dropped_frames, 10))
    if run_count < 10: # let frame drops warm up
      frame_dropped_filter.x = 0.
      frames_dropped = 0.
    run_count = run_count + 1

    frame_drop_ratio = frames_dropped / (1 + frames_dropped)
    if vipc_dropped_frames > 0:
      # the graph advances its own image/feature history, so it runs on every received frame
      cloudlog.error(f"dropped {vipc_dropped_frames} frames")

    bufs = {name: buf_extra if 'big' in name else buf_main for name in model.vision_input_names}
    transforms = {name: model_transform_extra if 'big' in name else model_transform_main for name in model.vision_input_names}
    transforms['light'] = model_transform_light
    frame_delay = DT_MDL  # compensate for time passed since the frame was captured
    action_delay = DT_MDL / 2  # middle of the interval between model output and the next frame
    lat_action_t = lat_delay + frame_delay + action_delay
    long_action_t = long_delay + frame_delay + action_delay
    inputs: dict[str, np.ndarray] = {
      'desire_pulse': vec_desire,
      'traffic_convention': traffic_convention,
      'action_t': np.array([lat_action_t, long_action_t], dtype=np.float32),
    }

    mt1 = time.perf_counter()
    model_output = model.run(bufs, transforms, inputs, raw_pred=bool(SEND_RAW_PRED))
    mt2 = time.perf_counter()
    model_execution_time = mt2 - mt1

    if model_output is not None:
      modelv2_send = messaging.new_message('modelV2')
      drivingdata_send = messaging.new_message('drivingModelData')
      posenet_send = messaging.new_message('cameraOdometry')

      if not sm['carControl'].latActive:
        # as upstream: the curvature smoothing starts from the car's curvature when lateral control engages
        prev_action.desiredCurvature = sm['controlsState'].curvature
      action = get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego, lat_smooth_seconds, vEgoStopping)
      prev_action = action
      fill_model_msg(drivingdata_send, modelv2_send, model_output, action,
                     publish_state, meta_main.frame_id, meta_extra.frame_id, frame_id,
                     frame_drop_ratio, meta_main.timestamp_eof, model_execution_time, live_calib_seen)

      desire_state = modelv2_send.modelV2.meta.desireState
      l_lane_change_prob = desire_state[log.Desire.laneChangeLeft]
      r_lane_change_prob = desire_state[log.Desire.laneChangeRight]
      lane_change_prob = l_lane_change_prob + r_lane_change_prob
      now = time.monotonic()
      car_state_fresh = car_state_receipt_fresh(sm, now)
      DH.update(sm['carState'], modelv2_send.modelV2, sm['carControl'].latActive, lane_change_prob, sm['carrotMan'], sm['radarState'],
                overtake_inputs_valid=_auto_overtake_inputs_valid(sm, now, car_state_fresh),
                bsd_car_state_fresh=car_state_fresh,
                radar_state_fresh=_receipt_fresh(sm, now, "radarState", 10 * DT_MDL),
                # carrotMan is on-demand: SubMaster keeps the last guidance after carrot_serv stops publishing.
                carrot_man_fresh=_receipt_fresh(sm, now, "carrotMan", 10 * DT_MDL),
                gps_location=sm[gps_service], gps_fresh=_receipt_fresh(sm, now, gps_service, GPS_MAX_AGE_S))
      modelv2_send.modelV2.meta.laneChangeState = DH.lane_change_state
      modelv2_send.modelV2.meta.laneChangeDirection = DH.lane_change_direction
      modelv2_send.modelV2.meta.laneChangeBlocked = DH.lane_change_blocked
      modelv2_send.modelV2.meta.oneTouchObstacleDirection = DH.one_touch_obstacle_direction
      modelv2_send.modelV2.meta.clusterLaneIntentDirection = DH.cluster_lane_intent_direction
      modelv2_send.modelV2.meta.atcBlinker = DH.atc_blinker
      modelv2_send.modelV2.meta.autoOvertakeState = DH.auto_overtake_state
      modelv2_send.modelV2.meta.autoOvertakeAccelState = DH.auto_overtake_accel_state
      modelv2_send.modelV2.meta.laneChangeWaitReason = DH.lane_change_wait_reason
      modelv2_send.modelV2.meta.atcTurnDone = DH.atc_turn_done_side
      modelv2_send.modelV2.meta.desireLog = DH.desireLog #carrot
      drivingdata_send.drivingModelData.meta.laneChangeState = DH.lane_change_state
      drivingdata_send.drivingModelData.meta.laneChangeDirection = DH.lane_change_direction

      modelv2_send.modelV2.meta.laneWidthLeft = float(DH.left.lane_width)
      modelv2_send.modelV2.meta.laneWidthRight = float(DH.right.lane_width)
      modelv2_send.modelV2.meta.distanceToRoadEdgeLeft = float(DH.left.dist_to_edge)
      modelv2_send.modelV2.meta.distanceToRoadEdgeRight = float(DH.right.dist_to_edge)
      modelv2_send.modelV2.meta.desire = DH.desire
      modelv2_send.modelV2.meta.laneChangeProb = DH.lane_change_ll_prob
      modelv2_send.modelV2.meta.modelTurnSpeed = float(DH.model_turn_speed)
      modelv2_send.modelV2.meta.laneChangeAvailableLeft = DH.lane_change_available_left
      modelv2_send.modelV2.meta.laneChangeAvailableRight = DH.lane_change_available_right
      mt3 = time.perf_counter()
      drivingdata_send.drivingModelData.modelExecutionTime = mt3 - mt1

      fill_pose_msg(posenet_send, model_output, meta_main.frame_id, vipc_dropped_frames, meta_main.timestamp_eof, live_calib_seen)
      pm.send('modelV2', modelv2_send)
      pm.send('drivingModelData', drivingdata_send)
      pm.send('cameraOdometry', posenet_send)
    last_vipc_frame_id = meta_main.frame_id


if __name__ == "__main__":
  try:
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--demo', action='store_true', help='A boolean for demo mode.')
    args = parser.parse_args()
    if os.environ.get(FRESH_INTERPRETER_ENV) == '1':
      # started by ensure_fresh_interpreter(): restore what the manager's launcher set up
      from setproctitle import setproctitle
      setproctitle(PROCESS_NAME)
      cloudlog.bind(daemon="modeld")
    main(demo=args.demo)
  except KeyboardInterrupt:
    cloudlog.warning("got SIGINT")
  except Exception:
    # after the exec the manager's launcher no longer reports the crash
    cloudlog.exception("modeld: Chronos 1.1 model failed")
    raise
