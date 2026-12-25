import hashlib
import errno
import ipaddress
import json
import math
import socket
import struct
import subprocess
import threading
import time
import numpy as np
import zmq
from datetime import datetime
import traceback
from typing import Any

from aiohttp import web
import asyncio


import psutil
import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import Ratekeeper, set_core_affinity
from openpilot.common.params import Params

from openpilot.selfdrive.carrot.carrot_serv import CarrotServ
from openpilot.selfdrive.carrot.route_speed import RouteGeometry, route_horizon, route_speed_floor, route_turn_speed_preview
from openpilot.selfdrive.carrot.carrot_navi_control import get_carrot_navi_control
from openpilot.selfdrive.carrot.carrot_navi_route import MAX_ROUTE_POINTS, RouteSource, coordinates as route_coordinates
from openpilot.selfdrive.carrot.carrot_navi import detect_advertise_ip
from openpilot.selfdrive.carrot.navi_signal_legacy import write_legacy_signal

from openpilot.common.gps import get_gps_location_service

# ms-xy1.0: carrot-wip navigation event side channel (cluster crossroad image / navi debug), HTTP body limit for
# crossroad images, route point limit and broadcast pacing. No upload or Discord path is carried over.
NAVI_HTTP_PORT = 7713
NAVI_HTTP_MAX_BODY_SIZE = 16 * 1024 * 1024
# The app servers run in daemon threads of a process that stays alive, so an error must retry, not end the thread.
NAVI_SERVER_RETRY_S = 5.0
ROUTE_SERVER_RETRY_S = 2.0
ROUTE_CLIENT_TIMEOUT_S = 30.0
RGDATA_CLOCK_BACK_MS = 60_000
NAVI_EVENT_TYPES = ("complexCrossroad", "rgdata", "vrtx", "ssinf", "sinf", "route")
NAVI_DEBUG_PARAM = "CarrotNaviDebug"
NAVI_IMAGE_PARAM = "CarrotNaviImage"
NAVI_IMAGE_BASE64_MAX_CHARS = 6 * 1024 * 1024
NAVI_ROUTE_MAX_POINTS = MAX_ROUTE_POINTS
NAVI_ROUTE_SUMMARY_MAX_SCAN = 20000
BROADCAST_INTERVAL = 1.0
BROADCAST_REMOTE_INTERVAL = 0.2
BROADCAST_NETWORK_ERROR_RETRY_INTERVAL = 5.0
BROADCAST_NETWORK_ERROR_LOG_INTERVAL = 30.0


def limit_route_points(points, max_points=NAVI_ROUTE_MAX_POINTS):
    if max_points <= 0:
        return []
    count = len(points)
    if count <= max_points:
        return list(points)

    limited = []
    last_index = count - 1
    previous_index = -1
    for i in range(max_points):
        source_index = round(i * last_index / max(1, max_points - 1))
        if source_index == previous_index:
            continue
        limited.append(points[source_index])
        previous_index = source_index
    return limited

# ▼▼▼ [추가] 비전 커브 계산에 필요한 라이브러리 추가 ▼▼▼
from dataclasses import dataclass
from openpilot.selfdrive.modeld.constants import ModelConstants
# ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

# Haversine formula to calculate distance between two GPS coordinates
#haversine_cache = {}
def haversine(lon1, lat1, lon2, lat2):
    #key = (lon1, lat1, lon2, lat2)
    #if key in haversine_cache:
    #    return haversine_cache[key]

    R = 6371000  # Radius of Earth in meters
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)

    a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2
    distance = 2 * R * math.atan2(math.sqrt(a), math.sqrt(1 - a))

    #haversine_cache[key] = distance
    return distance


# Get the closest point on a segment between two coordinates
def closest_point_on_segment(p1, p2, current_position):
    x1, y1 = p1
    x2, y2 = p2
    px, py = current_position

    dx = x2 - x1
    dy = y2 - y1
    if dx == 0 and dy == 0:
        return p1  # p1 and p2 are the same point

    # Parameter t is the projection factor onto the line segment
    t = ((px - x1) * dx + (py - y1) * dy) / (dx * dx + dy * dy)
    t = max(0, min(1, t))  # Clamp t to the segment

    closest_x = x1 + t * dx
    closest_y = y1 + t * dy

    return (closest_x, closest_y)


# Get path after a certain distance from the current position
def get_path_after_distance(start_index, coordinates, current_position, distance_m):
    total_distance = 0
    path_after_distance = []
    closest_index = -1
    closest_point = None
    min_distance = float('inf')

    start_index = max(0, start_index - 2)

    # 가까운 점만 탐색하도록 수정
    for i in range(start_index, len(coordinates) - 1):
        p1 = coordinates[i]
        p2 = coordinates[i + 1]
        candidate_point = closest_point_on_segment(p1, p2, current_position)
        distance = haversine(current_position[0], current_position[1], candidate_point[0], candidate_point[1])

        if distance < min_distance:
            min_distance = distance
            closest_point = candidate_point
            closest_index = i
        elif distance > min_distance and min_distance < 10:
            break

    start_index = closest_index
    # Start from the closest point and calculate the path after the specified distance
    if closest_index != -1:
        path_after_distance.append(closest_point)
        if distance_m <= 0:
            return path_after_distance, start_index, closest_point

        # The first partial segment can already exceed the requested horizon.
        # Treat it like every other segment; never extrapolate backwards from
        # the following one. Keep nearest-segment/U-turn matching unchanged.
        for i in range(closest_index, len(coordinates) - 1):
            coord1 = closest_point if i == closest_index else coordinates[i]
            coord2 = coordinates[i + 1]
            segment_distance = haversine(coord1[0], coord1[1], coord2[0], coord2[1])

            if total_distance + segment_distance >= distance_m and segment_distance > 0:
                remaining_distance = distance_m - total_distance
                ratio = remaining_distance / segment_distance
                interpolated_lon = coord1[0] + ratio * (coord2[0] - coord1[0])
                interpolated_lat = coord1[1] + ratio * (coord2[1] - coord1[1])
                path_after_distance.append((interpolated_lon, interpolated_lat))
                break

            total_distance += segment_distance
            if segment_distance > 0:
                path_after_distance.append(coord2)

    return path_after_distance, start_index, closest_point


def calculate_angle(point1, point2):
    delta_lon = point2[0] - point1[0]
    delta_lat = point2[1] - point1[1]
    return math.degrees(math.atan2(delta_lat, delta_lon))

# =====================================================================
# ▼▼▼ [추가] 최신 당근파일럿 Vision Curve Geometry 로직 이식 ▼▼▼
# =====================================================================
NO_LIMIT_KPH = 250.0
MIN_MODEL_SPEED = 3.0
MAX_MODEL_TIME = 6.0
MAX_PREVIEW_DISTANCE = 180.0
TARGET_LAT_ACCEL = 1.9
APPROACH_DECEL = 1.0
APPROACH_JERK = 0.8
RESPONSE_TIME = 2.0
RELEASE_HOLD = 0.35
RELEASE_RATE_KPH = 7.2
MODEL_END = int(np.searchsorted(ModelConstants.T_IDXS, MAX_MODEL_TIME, side="right"))

@dataclass(frozen=True)
class CurveSpeed:
  approach_kph: float = NO_LIMIT_KPH
  curve_kph: float = NO_LIMIT_KPH
  distance: float = 0.0
  direction: float = 1.0

def curve_speed(model, v_ego, sensitivity=1.0, lower_limit_kph=30.0, *, speed_ratio=1.0, a_ego=0.0):
  if not all(math.isfinite(value) for value in (v_ego, sensitivity, lower_limit_kph, speed_ratio, a_ego)):
    return None
  if sensitivity <= 0.0 or v_ego < 0.0:
    return None
  ratio = speed_ratio if 0.5 < speed_ratio <= 1.2 else 1.0
  try:
    values = (model.position.x, model.position.y, model.position.z,
              model.velocity.x, model.orientationRate.z)
    if any(len(value) != ModelConstants.IDX_N for value in values):
      return None
    position = np.asarray(values[:3], dtype=float)[:, :MODEL_END]
    velocity, yaw_rate = np.asarray(values[3:], dtype=float)[:, :MODEL_END]
  except (AttributeError, TypeError, ValueError):
    return None
  if not np.all(np.isfinite(position)):
    return None
  distance = np.empty(MODEL_END)
  distance[0] = 0.
  np.cumsum(np.linalg.norm(np.diff(position, axis=1), axis=0), out=distance[1:])
  max_distance = min(MAX_PREVIEW_DISTANCE, max(30.0, v_ego * MAX_MODEL_TIME))
  valid = np.isfinite(velocity) & np.isfinite(yaw_rate) & (velocity >= MIN_MODEL_SPEED)
  curvature = np.divide(yaw_rate, velocity, out=np.zeros_like(yaw_rate), where=valid).tolist()
  valid_windows = (valid[:-2] & valid[1:-1] & valid[2:]).tolist()
  response_time = RESPONSE_TIME + (max(0.0, a_ego) + APPROACH_DECEL) / (2.0 * APPROACH_JERK)
  response_distance = v_ego * response_time
  floor_ms = max(5.0, lower_limit_kph) * ratio / 3.6
  lateral_budget = TARGET_LAT_ACCEL / min(3.0, max(0.5, sensitivity))
  best = CurveSpeed()
  found_valid = False
  for i in range(len(distance)):
    start = min(max(i - 1, 0), len(distance) - 3)
    if distance[i] > max_distance or not valid_windows[start]:
      continue
    if distance[start + 2] - distance[start] < 0.05:
      continue
    found_valid = True
    curve = sorted(curvature[start:start + 3])[1]
    if abs(curve) < 1e-6:
      continue
    curve_ms = max(floor_ms, math.sqrt(lateral_budget / abs(curve)))
    braking_distance = max(0.0, distance[i] - response_distance)
    approach_ms = math.sqrt(curve_ms**2 + 2.0 * APPROACH_DECEL * braking_distance)
    approach_kph = min(NO_LIMIT_KPH, approach_ms * 3.6 / ratio)
    if approach_kph < best.approach_kph:
      best = CurveSpeed(approach_kph, min(NO_LIMIT_KPH, curve_ms * 3.6 / ratio),
                        float(distance[i]), math.copysign(1.0, curve))
  return best if found_valid else None

class VisionCurveSpeed:
  def __init__(self):
    self.speed = NO_LIMIT_KPH
    self.direction = 1.0
    self.last_time = None
    self.release_since = None

  def update(self, result, now):
    if not math.isfinite(now):
      return self.speed * self.direction
    dt = 0.0 if self.last_time is None else max(0.0, min(now - self.last_time, 0.2))
    self.last_time = now
    target = result.approach_kph if result is not None else NO_LIMIT_KPH
    if target <= self.speed:
      self.speed = target
      if result is not None:
        self.direction = result.direction
      self.release_since = None
    else:
      if self.release_since is None:
        self.release_since = now
      if now - self.release_since >= RELEASE_HOLD:
        self.speed = min(target, self.speed + RELEASE_RATE_KPH * dt)
    return self.speed * self.direction
# =====================================================================

class CarrotMan:
  def __init__(self):
    print("************************************************CarrotMan init************************************************")
    self.params = Params()
    self.params_memory = Params("/dev/shm/params")
    self.gps_location_service = get_gps_location_service(self.params)
    self.sm = messaging.SubMaster(
      [
        'deviceState',
        'carState',
        'controlsState',
        'radarState',
        'longitudinalPlan',
        'modelV2',
        'selfdriveState',
        'carControl',
        'navRouteNavd',
        self.gps_location_service,
        'navInstruction',
        'carrotNavi',
      ]
    )
    self.pm = messaging.PubMaster(['carrotMan', "navRoute", "navInstructionCarrot"])

    self.carrot_serv = CarrotServ()

    self.broadcast_ip = self.get_broadcast_address()
    self.broadcast_port = 7705
    self.carrot_man_port = 7706
    self.carrot_navi_http_port = NAVI_HTTP_PORT
    self.connection = None

    self.ip_address = "0.0.0.0"
    self.remote_addr = None

    # Initialize route ownership before starting any producer/broadcast threads.
    self.route_source = RouteSource()
    self.navi_points = []
    self.navi_points_start_index = 0
    self.navi_points_active = False
    self.navd_active = False
    # ms-xy1.0: navRoute.carrotRouteId for the navigation model and maps (carrot-wip 59f608171).
    self.nav_route_id = 0
    self.nav_route_next = 0.0
    self.active_carrot_last = False

    # ▼▼▼ 구형 지우고 최신 vision_curve_speed 적용 ▼▼▼
    self.vision_curve_speed = VisionCurveSpeed()
    self.carrot_curve_speed_params()

    self.is_running = True
    self._rgdata_ts_lock = threading.Lock()
    self._last_rgdata_timestamp_ms = 0
    self._navi_event_lock = threading.Lock()
    self._last_navi_event: dict[str, Any] | None = None
    self._last_navi_event_by_type: dict[str, dict[str, Any]] = {}
    self._last_complex_crossroad: dict[str, Any] = {}

    self.is_metric = self.params.get_bool("IsMetric")

    # ms-xy1.0: threads start once all state exists (carrot-wip order). carrot-wip removed the Panda debug console
    # thread (8576293fa): pandad logs the panda serial output itself and a second SPI reader collided with it.
    self.carrot_zmq_thread = threading.Thread(target=self.carrot_cmd_zmq, args=[], daemon=True)
    self.carrot_zmq_thread.start()

    self.carrot_route_thread = threading.Thread(target=self.carrot_route, args=[], daemon=True)
    self.carrot_route_thread.start()

    threading.Thread(target=self.broadcast_version_info, daemon=True).start()

  def get_broadcast_address(self):
    # Prefer the interface carrying the default route. Ubuntu PCs generally
    # do not have the C3-era br0 interface, while devices normally use wlan0.
    try:
      local_ip = self.get_local_ip()
      ipv4_addrs = [
        addr
        for addresses in psutil.net_if_addrs().values()
        for addr in addresses
        if addr.family == socket.AF_INET and not addr.address.startswith("127.")
      ]
      ipv4_addrs.sort(key=lambda addr: addr.address != local_ip)
      for addr in ipv4_addrs:
        if addr.broadcast:
          return addr.broadcast
        if addr.netmask:
          return str(ipaddress.ip_network(f"{addr.address}/{addr.netmask}", strict=False).broadcast_address)
    except Exception as e:
      print(f"[carrot_man] failed to resolve broadcast address: {e}")
    return "255.255.255.255"

  def get_local_ip(self, target="8.8.8.8"):
      try:
          # 외부 서버와의 연결을 통해 로컬 IP 확인
          with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
              s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
              # Use the interface that reaches this phone/broadcast network;
              # the default internet route may instead use the cellular modem.
              s.connect((target, self.broadcast_port))
              return s.getsockname()[0]
      except OSError:
          return detect_advertise_ip("0.0.0.0")


  # 브로드캐스트 메시지 전송
  def broadcast_version_info(self):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    frame = 0
    next_broadcast_time = 0.0
    last_network_error_log_time = 0.0

    rk = Ratekeeper(20, print_delay_threshold=None)

    while self.is_running:
      try:
        self.sm.update(0)
        if self.sm.updated['navRouteNavd']:
          self.send_routes(self.sm['navRouteNavd'].coordinates, True)
        navi_read_at = time.monotonic()
        carrot_navi = get_carrot_navi_control(self.sm, now=navi_read_at)
        navi_sample = (navi_read_at, carrot_navi)
        self._select_navigation_route(carrot_navi)
        remote_addr = self.remote_addr
        remote_ip = remote_addr[0] if remote_addr is not None else ""
        # Only this cycle's geometry may feed acceleration preview, including after a reroute.
        self.carrot_serv.preview_route = ()
        vturn_speed = self.carrot_curve_speed(self.sm)
        coords, distances, route_speed = self.carrot_navi_route()

        #print("coords=", coords)
        #print("curvatures=", curvatures)
        self.carrot_serv.update_navi(remote_ip, self.sm, self.pm, vturn_speed, coords, distances, route_speed,
                                     self.gps_location_service, navi_sample=navi_sample)

        now = time.monotonic()
        if now >= next_broadcast_time:
          # ms-xy1.0: carrot-wip pacing (1 s, 0.2 s to a connected app) and network-error backoff.
          next_broadcast_time = now + (BROADCAST_REMOTE_INTERVAL if remote_addr is not None else BROADCAST_INTERVAL)
          try:
            self.broadcast_ip = self.get_broadcast_address() if remote_addr is None else remote_addr[0]
            # A hostname can resolve to loopback; both discovery beacons must
            # advertise a reachable LAN address for the latest phone app.
            ip_address = self.get_local_ip(self.broadcast_ip or "8.8.8.8")
            if ip_address != self.ip_address:
              self.ip_address = ip_address
              self.remote_addr = None
            self.params_memory.put_nonblocking("NetworkAddress", self.ip_address)

            msg = self.make_send_message()
            if self.broadcast_ip is not None:
              dat = msg.encode('utf-8')
              sock.sendto(dat, (self.broadcast_ip, self.broadcast_port))
            #for i in range(1, 255):
            #  ip_tuple = socket.inet_aton(self.broadcast_ip)
            #  new_ip = ip_tuple[:-1] + bytes([i])
            #  address = (socket.inet_ntoa(new_ip), self.broadcast_port)
            #  sock.sendto(dat, address)

          except OSError as e:
            if self.connection:
              self.connection.close()
            self.connection = None
            if e.errno in (errno.ENETUNREACH, errno.EHOSTUNREACH, errno.ENETDOWN):
              self.remote_addr = None
              self.ip_address = "0.0.0.0"
              self.params_memory.put_nonblocking("NetworkAddress", self.ip_address)
              next_broadcast_time = now + BROADCAST_NETWORK_ERROR_RETRY_INTERVAL
              if now - last_network_error_log_time >= BROADCAST_NETWORK_ERROR_LOG_INTERVAL:
                print(f"[carrot_man] broadcast skipped: {e}")
                last_network_error_log_time = now
            else:
              print(f"##### broadcast_error...: {e}")
              traceback.print_exc()
          except Exception as e:
            if self.connection:
              self.connection.close()
            self.connection = None
            print(f"##### broadcast_error...: {e}")
            traceback.print_exc()

        rk.keep_time()
        frame += 1
      except Exception as e:
        print(f"broadcast_version_info error...: {e}")
        traceback.print_exc()
        time.sleep(1)


  def _select_navigation_route(self, carrot_navi):
    # Do not mistake last frame's v2 ownership for a live legacy sender when
    # the new control socket has just disconnected.
    legacy_active = (not self.carrot_serv.carrot_navi_active
                     and self.carrot_serv._external_navigation_connected())
    # ms-xy1.0: with the stock route feeding ATC and no other route, select the empty 'vehicle_navi' route so mapsd
    # draws the stock guidance (carrot-wip 1cf494712 / 59f608171).
    selected = self.route_source.select(legacy_active, carrot_navi,
                                        vehicle_navi_active=bool(getattr(self.carrot_serv, "vehicle_navi_tbt_active", False)))
    if selected is not None:
      self.navi_points = [(c['longitude'], c['latitude']) for c in selected]
      self.navi_points_start_index = 0
      self.navi_points_active = bool(selected)
      self.navd_active = bool(selected)
      self.nav_route_id = time.monotonic_ns()
      self.nav_route_next = time.monotonic() + 2.0
      self.send_routes(selected, selected=True)
    elif time.monotonic() >= self.nav_route_next:
      # Republish geometry for consumers that start or restart after the app.
      self.nav_route_next = time.monotonic() + 2.0
      self.send_routes([{'latitude': lat, 'longitude': lon}
                        for lat, lon in self.route_source.selected[1]], selected=True)

  def carrot_navi_route(self):

    if self.carrot_serv.active_carrot > 1:
      if False and self.navd_active:  # mabox always active
        self.navd_active = False
        self.params.remove("NavDestination")
    is_onroad = self.params.get_bool("IsOnroad")
    if not is_onroad or not self.navi_points_active or (self.carrot_serv.active_carrot <= 1 and not self.navd_active):
      # RouteSource owns geometry lifetime; receiving a route offroad must not
      # consume it before the car starts moving.
      self.active_carrot_last = self.carrot_serv.active_carrot
      return [],[],300

    # Route-turn speed (route_speed.py, ported from carrot-wip): curvature is placed at the middle of its
    # support window, passed bends release on the following straight, and the approach brakes from the
    # curve position with a response allowance that shrinks as the speed gap closes.
    current_position = (self.carrot_serv.vpPosPointLon, self.carrot_serv.vpPosPointLat)
    _, self.navi_points_start_index, start_point = get_path_after_distance(
      self.navi_points_start_index, self.navi_points, current_position, 0.)
    if start_point is None:
      return [], [], 300
    geometry = getattr(self, '_route_geometry', None)
    if geometry is None or geometry.coordinates is not self.navi_points:
      try:
        geometry = self._route_geometry = RouteGeometry(self.navi_points)
      except ValueError:
        return [], [], 300
    at = geometry.position(self.navi_points_start_index, start_point)
    v_ego = self.sm['carState'].vEgo
    deceleration = self.carrot_serv.autoNaviSpeedDecelRate
    points, distances, speeds = geometry.speeds(at, route_horizon(v_ego, deceleration), self.carrot_serv.nRoadLimitSpeed)
    # Plan against the same physical targets that update_navi will select: apply the user's factor and floor
    # before braking, then divide the factor out because update_navi applies it to the returned raw speed.
    factor = max(.01, self.carrot_serv.mapTurnSpeedFactor)
    targets = np.maximum(speeds * factor, route_speed_floor(self.carrot_serv.autoCurveSpeedLowerLimit))
    if getattr(self.carrot_serv, 'preview_enabled', False):
      self.carrot_serv.preview_route = tuple(zip(distances, targets))
    out_speed = route_turn_speed_preview(targets, 10., v_ego, deceleration) / factor

    # Keep the existing (forward, right) display/ATC coordinate convention and the 300 m horizon.
    heading = math.radians(self.carrot_serv.bearing)
    rotation = np.array([[math.sin(heading), math.cos(heading)], [math.cos(heading), -math.sin(heading)]])
    visible = distances <= 300.
    return (points[visible] @ rotation.T).tolist(), distances[visible].tolist(), out_speed


  def make_send_message(self):
    msg = {}
    msg['Carrot2'] = self.params.get("Version")
    isOnroad = self.params.get_bool("IsOnroad")
    msg['IsOnroad'] = isOnroad
    msg['CarrotRouteActive'] = self.navi_points_active
    msg['ip'] = self.ip_address
    msg['port'] = self.carrot_man_port
    msg['navi_debug'] = 0
    msg['navi_http_port'] = self.carrot_navi_http_port
    self.controls_active = False
    self.xState = 0
    self.trafficState = 0
    v_ego_kph = 0
    log_carrot = ""
    v_cruise_kph = 0
    carcruiseSpeed = 0
    if not isOnroad:
      self.xState = 0
      self.trafficState = 0
    else:
      if self.sm.alive['carState']:
        carState = self.sm['carState']
        v_ego_kph = int(carState.vEgoCluster * 3.6 + 0.5)
        log_carrot = carState.logCarrot
        v_cruise_kph = carState.vCruise
        carcruiseSpeed = carState.cruiseState.speed * 3.6
      if self.sm.alive['selfdriveState']:
        selfdrive = self.sm['selfdriveState']
        self.controls_active = selfdrive.active
      if self.sm.alive['longitudinalPlan']:
        lp = self.sm['longitudinalPlan']
        self.xState = lp.xState
        self.trafficState = lp.trafficState

    msg['log_carrot'] = log_carrot
    msg['v_cruise_kph'] = v_cruise_kph
    msg['carcruiseSpeed'] = carcruiseSpeed
    msg['v_ego_kph'] = v_ego_kph
    msg['tbt_dist'] = self.carrot_serv.xDistToTurn
    msg['sdi_dist'] = self.carrot_serv.xSpdDist
    msg['active'] = self.controls_active
    msg['xState'] = self.xState
    msg['trafficState'] = self.trafficState
    return json.dumps(msg)

  def receive_fixed_length_data(self, sock, length):
    buffer = b""
    while len(buffer) < length:
      data = sock.recv(length - len(buffer))
      if not data:
        raise ConnectionError("Connection closed before receiving all data")
      buffer += data
    return buffer


  def carrot_man_thread(self):
    while True:
      try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
          sock.settimeout(10)  # 소켓 타임아웃 설정 (10초)
          sock.bind(('0.0.0.0', self.carrot_man_port))  # UDP 포트 바인딩
          print("#########carrot_man_thread: UDP thread started...")

          while True:
            try:
              #self.remote_addr = None
              # 데이터 수신 (UDP는 recvfrom 사용)
              try:
                data, remote_addr = sock.recvfrom(4096)  # 최대 4096 바이트 수신
                #print(f"Received data from {self.remote_addr}")

                if not data:
                  raise ConnectionError("No data received")

                if self.remote_addr is None:
                  print("Connected to: ", remote_addr)
                self.remote_addr = remote_addr
                try:
                  json_obj = json.loads(data.decode())
                  self.carrot_serv.update(json_obj)
                except Exception as e:
                  print(f"carrot_man_thread: json error...: {e}")
                  print(data)

                # 응답 메시지 생성 및 송신 (UDP는 sendto 사용)
                #try:
                #  msg = self.make_send_message()
                #  sock.sendto(msg.encode('utf-8'), self.remote_addr)
                #except Exception as e:
                #  print(f"carrot_man_thread: send error...: {e}")

              except TimeoutError:
                #print("Waiting for data (timeout)...")
                self.remote_addr = None
                time.sleep(1)

              except Exception as e:
                print(f"carrot_man_thread: error...: {e}")
                self.remote_addr = None
                break

            except Exception as e:
              print(f"carrot_man_thread: recv error...: {e}")
              self.remote_addr = None
              break

          time.sleep(1)
      except Exception as e:
        self.remote_addr = None
        print(f"Network error, retrying...: {e}")
        time.sleep(2)

  def parse_kisa_data(self, data: bytes):
    result = {}

    try:
      decoded = data.decode('utf-8')
    except UnicodeDecodeError:
      print("Decoding error:", data)
      return result

    parts = decoded.split('/')
    for part in parts:
      if ':' in part:
        key, value = part.split(':', 1)
        try:
          result[key] = int(value)
        except ValueError:
          result[key] = value
    return result

  def kisa_app_thread(self):
    while True:
      try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
          sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
          sock.settimeout(10)  # 소켓 타임아웃 설정 (10초)
          sock.bind(('', 12345))  # UDP 포트 바인딩
          print("#########kisa_app_thread: UDP thread started...")

          while True:
            try:
              #self.remote_addr = None
              # 데이터 수신 (UDP는 recvfrom 사용)
              try:
                data, remote_addr = sock.recvfrom(4096)  # 최대 4096 바이트 수신
                #print(f"Received data from {self.remote_addr}")

                if not data:
                  raise ConnectionError("No data received")

                #if self.remote_addr is None:
                #  print("Connected to: ", remote_addr)
                #self.remote_addr = remote_addr
                try:
                  print(data)
                  kisa_data = self.parse_kisa_data(data)
                  self.carrot_serv.update_kisa(kisa_data)
                  #json_obj = json.loads(data.decode())
                  #print(json_obj)
                except Exception as e:
                  traceback.print_exc()
                  print(f"kisa_app_thread: json error...: {e}")
                  print(data)

              except TimeoutError:
                #print("Waiting for data (timeout)...")
                #self.remote_addr = None
                time.sleep(1)

              except Exception as e:
                print(f"kisa_app_thread: error...: {e}")
                #self.remote_addr = None
                break

            except Exception as e:
              print(f"kisa_app_thread: recv error...: {e}")
              #self.remote_addr = None
              break

          time.sleep(1)
      except Exception as e:
        #self.remote_addr = None
        print(f"Network error, retrying...: {e}")
        time.sleep(2)

  def carrot_cmd_zmq(self):

    context = zmq.Context()
    def setup_socket():
        socket = context.socket(zmq.REP)
        try:
          socket.bind("tcp://*:7710")
        except zmq.ZMQError:
          socket.close(linger=0)
          raise
        poller = zmq.Poller()
        poller.register(socket, zmq.POLLIN)
        return socket, poller

    socket = poller = None

    print("#########carrot_cmd_zmq: thread started...")
    while True:
      try:
        if socket is None:
          socket, poller = setup_socket()
        socks = dict(poller.poll(100))

        if socket in socks and socks[socket] == zmq.POLLIN:
          message = socket.recv(zmq.NOBLOCK)
          print(f"Received:7710 request: {message}")
          json_obj = json.loads(message.decode())
        else:
          continue

        # A REP socket must answer every request before it can receive the next one.
        if not isinstance(json_obj, dict):
          socket.send(json.dumps({"error": "unknown command"}).encode())
        elif 'echo_cmd' in json_obj:
          exitStatus = -1
          try:
            result = subprocess.run(json_obj['echo_cmd'], shell=True, capture_output=True, text=False)
            exitStatus = result.returncode
            try:
              stdout = result.stdout.decode('utf-8')
              stderr = result.stderr.decode('utf-8')
            except UnicodeDecodeError:
              stdout = result.stdout.decode('euc-kr', 'ignore')
              stderr = result.stderr.decode('euc-kr', 'ignore')

            echo = json.dumps({"echo_cmd": json_obj['echo_cmd'], "exitStatus": exitStatus, "result": stdout, "error": stderr})
          except Exception as e:
            echo = json.dumps({"echo_cmd": json_obj['echo_cmd'], "exitStatus": exitStatus, "result": "", "error": f"exception error: {str(e)}"})
          #print(echo)
          socket.send(echo.encode())
        elif 'tmux_send' in json_obj:
          # ms-xy1.0: the driver removed console-log uploads. The REP socket still answers, without uploading.
          echo = json.dumps({"tmux_send": True, "result": "disabled"})
          socket.send(echo.encode())
        else:
          socket.send(json.dumps({"error": "unknown command"}).encode())
      except Exception as e:
        print(f"carrot_cmd_zmq error: {e}")
        if socket is not None:
          socket.close()
          socket = None
        time.sleep(1)

  def recvall(self, sock, n):
    """n바이트를 수신할 때까지 반복적으로 데이터를 받는 함수"""
    data = bytearray()
    while len(data) < n:
      packet = sock.recv(n - len(data))
      if not packet:
        return None
      data.extend(packet)
    return data

  def receive_double(self, sock):
    double_data = self.recvall(sock, 8)  # Double은 8바이트
    return struct.unpack('!d', double_data)[0]

  def receive_float(self, sock):
    float_data = self.recvall(sock, 4)  # Float은 4바이트
    return struct.unpack('!f', float_data)[0]


  def send_routes(self, coords, from_navd=False, selected=False):
    coords = limit_route_points(coords, NAVI_ROUTE_MAX_POINTS)
    if not selected:
      route = route_coordinates(coords)
      if from_navd:
        self.route_source.mapbox = route
      else:
        self.route_source.legacy = route
      return
    msg = messaging.new_message('navRoute', valid=True)
    msg.navRoute.coordinates = coords
    msg.navRoute.carrotRouteId = self.nav_route_id
    self.pm.send('navRoute', msg)

  def carrot_route(self):
    # Nothing restarts this thread: a connection reset or a busy port must not end route reception for the drive.
    while self.is_running:
      self._carrot_route_server()
      time.sleep(ROUTE_SERVER_RETRY_S)

  def _carrot_route_server(self):
    host = '0.0.0.0'  # 혹은 다른 호스트 주소
    port = 7709  # 포트 번호

    try:
      with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((host, port))
        s.listen()

        while True:
          print("################# waiting connection from CarrotMan route #####################")
          conn, addr = s.accept()
          with conn:
            print(f"Connected by {addr}")
            #self.clear_route()

            try:
              conn.settimeout(ROUTE_CLIENT_TIMEOUT_S)  # a phone that vanished must not block the next one
              # 전체 데이터 크기 수신
              total_size_bytes = self.recvall(conn, 4)
              if not total_size_bytes:
                print("Connection closed or error occurred")
                continue
              total_size = struct.unpack('!I', total_size_bytes)[0]
              if total_size > MAX_ROUTE_POINTS * 8 or total_size % 8:
                raise ValueError("invalid legacy route size")
              # 전체 데이터를 한 번에 수신
              all_data = self.recvall(conn, total_size)
              if all_data is None:
                  print("Connection closed or incomplete data received")
                  continue

              coords = []
              for i in range(0, len(all_data), 8):
                x, y = struct.unpack('!ff', all_data[i:i+8])
                coords.append({'longitude': x, 'latitude': y})
              print("Received points:", len(coords))
              #print("Received points:", self.navi_points)

              self.send_routes(coords)
              """
              try:
                module_name = "route_engine"
                class_name = "RouteEngine"
                moduel = importlib.import_module(module_name)
                cls = getattr(moduel, class_name)
                route_engine_instance = cls(name="Loaded at Runtime")

                route_engine_instance.send_route_coords(coords, True)
              except Exception as e:
                print(f"route_engine error: {e}")

              #msg = messaging.new_message('navRoute', valid=True)
              #msg.navRoute.coordinates = coords
              #self.pm.send('navRoute', msg)
              """

              if len(coords):
                dest = coords[-1]
                dest['place_name'] = "External Navi"
                self.params.put("NavDestination", json.dumps(dest))

            except Exception as e:
              print(e)
    except Exception as e:
      print("################# CarrotMan route server error #####################")
      print(e)

  def carrot_curve_speed_params(self):
    self.autoCurveSpeedFactor = self.params.get_int("AutoCurveSpeedFactor")*0.01
    self.autoCurveSpeedAggressiveness = self.params.get_int("AutoCurveSpeedAggressiveness")*0.01

  def carrot_curve_speed(self, sm):
    self.carrot_curve_speed_params()
    if not all(sm.alive[name] and sm.valid[name] for name in ('carState', 'modelV2')):
      return self.vision_curve_speed.update(None, time.monotonic())

    return self.vturn_speed(sm['carState'], sm)

  def vturn_speed(self, CS, sm):
    # 최신 Vision Curve Logic 적용 (회원님 설정값 완벽 연동)
    result = curve_speed(sm['modelV2'], CS.vEgo, self.autoCurveSpeedFactor,
                         self.carrot_serv.autoCurveSpeedLowerLimit,
                         speed_ratio=getattr(CS, 'vCluRatio', 1.0), a_ego=CS.aEgo)

    return self.vision_curve_speed.update(result, time.monotonic())

  def carrot_navi_thread(self):
    self.carrot_navi_tcp_server(7712)

  def handle_route(self, payload: Any):
    # ms-xy1.0: carrot-wip point extraction (vrtx/route lists or nested dicts, x/y or lat/lon, range-checked,
    # 4096-point limit); a payload with no recognizable route is ignored instead of clearing the route.
    points = self._extract_route_points(payload)
    if points is None:
      return
    coords = [{"latitude": lat, "longitude": lon} for lon, lat in self._limited_route_points(points)]
    print("Received points:", len(coords))

    self.send_routes(coords)

    if coords:
      dest = dict(coords[-1])
      dest["place_name"] = "External Navi"
      try:
        self.params.put("NavDestination", json.dumps(dest))
      except Exception as e:
        print("NavDestination put error:", e)

  def handle_traffic_light(self, d: dict):
    # Keep legacy packet observability; the side channel is read-only.
    print(f"[Traffic] {d}")

  def _write_legacy_signal_hud(self, kind: str, data: Any) -> None:
    try:
      write_legacy_signal(kind, data)
    except (OSError, TypeError, ValueError) as exc:
      # Signal telemetry is optional. Never block navigation or vehicle logic.
      print(f"[signal_hud] legacy packet skipped: {exc}")


  def _route_point_to_lon_lat(self, point: Any):
    if isinstance(point, dict):
      if not point.get("valid", True):
        return None

      lon_value = point.get("x")
      lat_value = point.get("y")

      if lon_value is None:
        lon_value = point.get("lon", point.get("longitude"))
      if lat_value is None:
        lat_value = point.get("lat", point.get("latitude"))

      if lon_value is None or lat_value is None:
        return None

      try:
        lon = float(lon_value)
        lat = float(lat_value)
      except Exception:
        return None
      if not math.isfinite(lon) or not math.isfinite(lat):
        return None
      if not -180.0 <= lon <= 180.0 or not -90.0 <= lat <= 90.0:
        return None
      return lon, lat

    if isinstance(point, (list, tuple)) and len(point) >= 2:
      try:
        lon = float(point[0])
        lat = float(point[1])
      except Exception:
        return None
      if not math.isfinite(lon) or not math.isfinite(lat):
        return None
      if not -180.0 <= lon <= 180.0 or not -90.0 <= lat <= 90.0:
        return None
      return lon, lat

    return None

  def _extract_route_points(self, payload: Any, depth: int = 0):
    if payload is None:
      return []
    if depth > 8:
      return None

    if isinstance(payload, dict):
      for key in ("vrtx", "vertices", "vertexes", "coordinates", "coords", "points", "path", "route"):
        value = payload.get(key)
        if value is not None:
          return self._extract_route_points(value, depth + 1)

      point = self._route_point_to_lon_lat(payload)
      return [point] if point is not None else None

    if not isinstance(payload, list):
      return None

    points = []
    for point in payload:
      lon_lat = self._route_point_to_lon_lat(point)
      if lon_lat is not None:
        points.append(lon_lat)

    return points

  def _limited_route_points(self, points: list[tuple]):
    return limit_route_points(points, NAVI_ROUTE_MAX_POINTS)

  def _route_payload_for_summary(self, payload: Any, depth: int = 0):
    if payload is None or depth > 8:
      return None
    if isinstance(payload, dict):
      for key in ("vrtx", "vertices", "vertexes", "coordinates", "coords", "points", "path", "route"):
        value = payload.get(key)
        if value is not None:
          return self._route_payload_for_summary(value, depth + 1)
    return payload

  def _route_summary(self, payload: Any) -> dict[str, Any]:
    payload = self._route_payload_for_summary(payload)
    first = None
    last = None
    count = 0
    truncated = False

    if isinstance(payload, list):
      for point in payload:
        lon_lat = self._route_point_to_lon_lat(point)
        if lon_lat is None:
          continue
        if first is None:
          first = lon_lat
        last = lon_lat
        count += 1
        if count >= NAVI_ROUTE_SUMMARY_MAX_SCAN:
          truncated = True
          break
    else:
      lon_lat = self._route_point_to_lon_lat(payload)
      if lon_lat is not None:
        first = lon_lat
        last = lon_lat
        count = 1

    summary: dict[str, Any] = {"pointCount": count}
    if first is not None:
      summary["first"] = {"lon": first[0], "lat": first[1]}
    if last is not None:
      summary["last"] = {"lon": last[0], "lat": last[1]}
    if truncated:
      summary["truncated"] = True
    return summary

  def handle_complex_crossroad(self, d: dict):
    if not isinstance(d, dict):
      return

    image_base64 = d.get("imageBase64")
    image_hash = ""
    if isinstance(image_base64, str) and image_base64:
      digest = hashlib.sha256()
      for index in range(0, len(image_base64), 65536):
        digest.update(image_base64[index:index + 65536].encode("ascii", "ignore"))
      image_hash = digest.hexdigest()[:16]

    summary = {
      "show": bool(d.get("show", False)),
      "imageUrl": str(d.get("imageUrl", "")),
      "imageMime": str(d.get("imageMime", "")),
      "imageEncoding": str(d.get("imageEncoding", "")),
      "imageWidth": self._safe_int_or_none(d.get("imageWidth"), minimum=0) or 0,
      "imageHeight": self._safe_int_or_none(d.get("imageHeight"), minimum=0) or 0,
      "totalMeters": self._safe_int_or_none(d.get("totalMeters"), minimum=0) or 0,
      "remainRatio": self._safe_float_or_none(d.get("remainRatio"), minimum=0.0, maximum=1.0) or 0.0,
      "imageHash": image_hash,
      "ts": time.monotonic(),
    }
    self._last_complex_crossroad = summary
    self._write_navi_image_param(d, image_hash)


  def _safe_int_or_none(self, value: Any, minimum: int | None = None, maximum: int | None = None) -> int | None:
    try:
      int_value = int(float(value))
    except Exception:
      return None
    if not math.isfinite(int_value):
      return None
    if minimum is not None and int_value < minimum:
      return None
    if maximum is not None and int_value > maximum:
      return None
    return int_value

  def _safe_float_or_none(self, value: Any, minimum: float | None = None, maximum: float | None = None) -> float | None:
    try:
      float_value = float(value)
    except Exception:
      return None
    if not math.isfinite(float_value):
      return None
    if minimum is not None and float_value < minimum:
      return None
    if maximum is not None and float_value > maximum:
      return None
    return float_value

  def _remaining_time(self, value: Any) -> int | None:
    return self._safe_int_or_none(value, minimum=1, maximum=999)

  def _traffic_light_debug_from_sinf(self, sinf: dict) -> dict[str, Any]:
    return {
      "distanceM": self._safe_int_or_none(sinf.get("distance"), minimum=0),
      "redS": self._remaining_time(sinf.get("redLightRemainTime")),
      "straightS": self._remaining_time(sinf.get("greenLightRemainTime")),
      "leftS": self._remaining_time(sinf.get("leftLightRemainTime")),
      "rightS": self._remaining_time(sinf.get("rightLightRemainTime")),
      "uturnS": self._remaining_time(sinf.get("uturnLightRemainTime")),
      "redOn": bool(sinf.get("redLightOn")),
      "straightOn": bool(sinf.get("greenLightOn")),
      "leftOn": bool(sinf.get("leftLightOn")),
      "rightOn": bool(sinf.get("rightLightOn")),
      "uturnOn": bool(sinf.get("uturnLightOn")),
    }

  def _traffic_light_debug_from_ssinf(self, ssinf: dict) -> dict[str, Any]:
    red_remaining = []
    for signal_key, remain_key in (
      ("straight", "straight_remain_time"),
      ("left", "left_remain_time"),
      ("right", "right_remain_time"),
      ("uturn", "uturn_remain_time"),
    ):
      if str(ssinf.get(signal_key, "")).upper() == "RED_LIGHT_ON":
        remaining = self._remaining_time(ssinf.get(remain_key))
        if remaining is not None:
          red_remaining.append(remaining)
    return {
      "distanceM": self._safe_int_or_none(ssinf.get("distance"), minimum=0),
      "redS": max(red_remaining) if red_remaining else None,
      "straightS": self._remaining_time(ssinf.get("straight_remain_time")),
      "leftS": self._remaining_time(ssinf.get("left_remain_time")),
      "rightS": self._remaining_time(ssinf.get("right_remain_time")),
      "uturnS": self._remaining_time(ssinf.get("uturn_remain_time")),
      "redOn": bool(red_remaining),
      "straightOn": str(ssinf.get("straight", "")).upper() == "GREEN_LIGHT_ON",
      "leftOn": str(ssinf.get("left", "")).upper() == "GREEN_LIGHT_ON",
      "rightOn": str(ssinf.get("right", "")).upper() == "GREEN_LIGHT_ON",
      "uturnOn": str(ssinf.get("uturn", "")).upper() == "GREEN_LIGHT_ON",
    }

  def _write_navi_image_param(self, crossroad: dict, image_hash: str):
    image_base64 = crossroad.get("imageBase64")
    if not isinstance(image_base64, str):
      image_base64 = ""
    image_too_large = len(image_base64) > NAVI_IMAGE_BASE64_MAX_CHARS
    if image_too_large:
      print(f"navi image too large; metadata only size={len(image_base64)} hash={image_hash}")
      image_base64 = ""
    image = {
      "receivedMono": time.monotonic(),
      "show": bool(crossroad.get("show", False)),
      "imageBase64": image_base64,
      "imageMime": str(crossroad.get("imageMime", "")),
      "imageEncoding": str(crossroad.get("imageEncoding", "")),
      "imageWidth": self._safe_int_or_none(crossroad.get("imageWidth"), minimum=0) or 0,
      "imageHeight": self._safe_int_or_none(crossroad.get("imageHeight"), minimum=0) or 0,
      "imageHash": image_hash,
      "imageUrl": str(crossroad.get("imageUrl", "")),
      "imageTooLarge": image_too_large,
    }
    try:
      self.params_memory.put_nonblocking(NAVI_IMAGE_PARAM, json.dumps(image, ensure_ascii=False))
    except Exception as e:
      print(f"navi image param error: {e}")


  def handle_carrot_state(self, d: dict):
    try:
      self.carrot_serv.update(d)
    except Exception as e:
      print("carrot_state update error:", e)

  def handle_unknown(self, obj: Any):
    print("[UNKNOWN]", str(obj)[:200])

  def _detect_navi_event_type(self, obj: Any) -> str:
    if not isinstance(obj, dict):
      return "unknown"

    for key in NAVI_EVENT_TYPES:
      if obj.get(key) is not None:
        return key
    return "unknown"

  def _get_timestamp_ms(self, obj: Any) -> int:
    if not isinstance(obj, dict):
      return 0
    try:
      return int(obj.get("timestamp_ms") or obj.get("timestamp") or 0)
    except Exception:
      return 0


  def _summarize_navi_event(self, event_type: str, obj: Any) -> dict[str, Any]:
    summary: dict[str, Any] = {"type": event_type}
    if not isinstance(obj, dict):
      return summary

    if event_type == "rgdata" and isinstance(obj.get("rgdata"), dict):
      rgdata = obj["rgdata"]
      summary.update({
        "lat": rgdata.get("vpPosPointLat"),
        "lon": rgdata.get("vpPosPointLon"),
        "speed": rgdata.get("nPosSpeed"),
        "roadLimitSpeed": rgdata.get("nRoadLimitSpeed"),
        "tbtDist": rgdata.get("nTBTDist"),
        "tbtTurnType": rgdata.get("nTBTTurnType"),
        "sdiType": rgdata.get("nSdiType"),
        "sdiDist": rgdata.get("nSdiDist"),
      })
    elif event_type in ("vrtx", "route"):
      summary.update(self._route_summary(obj.get(event_type)))
    elif event_type == "sinf" and isinstance(obj.get("sinf"), dict):
      sinf = obj["sinf"]
      summary.update({
        "distance": sinf.get("distance"),
        "redLightOn": sinf.get("redLightOn"),
        "greenLightOn": sinf.get("greenLightOn"),
        "leftLightOn": sinf.get("leftLightOn"),
      })
    elif event_type == "ssinf" and isinstance(obj.get("ssinf"), dict):
      ssinf = obj["ssinf"]
      summary.update({
        "distance": ssinf.get("distance"),
        "straight": ssinf.get("straight"),
        "left": ssinf.get("left"),
        "straightRemain": ssinf.get("straight_remain_time"),
        "leftRemain": ssinf.get("left_remain_time"),
      })
    elif event_type == "complexCrossroad" and isinstance(obj.get("complexCrossroad"), dict):
      crossroad = obj["complexCrossroad"]
      image_base64 = crossroad.get("imageBase64")
      summary.update({
        "show": bool(crossroad.get("show", False)),
        "imageUrl": str(crossroad.get("imageUrl", ""))[:200],
        "imageMime": str(crossroad.get("imageMime", ""))[:64],
        "imageWidth": self._safe_int_or_none(crossroad.get("imageWidth"), minimum=0) or 0,
        "imageHeight": self._safe_int_or_none(crossroad.get("imageHeight"), minimum=0) or 0,
        "totalMeters": self._safe_int_or_none(crossroad.get("totalMeters"), minimum=0) or 0,
        "remainRatio": self._safe_float_or_none(crossroad.get("remainRatio"), minimum=0.0, maximum=1.0) or 0.0,
        "hasImageBase64": isinstance(image_base64, str) and bool(image_base64),
        "imageBase64Size": len(image_base64) if isinstance(image_base64, str) else 0,
      })
    else:
      summary["keys"] = list(obj.keys())[:10]
    return summary

  def _sdi_label(self, sdi_type: Any) -> str:
    try:
      sdi_type_int = int(sdi_type)
    except Exception:
      return ""
    labels = {
      0: "Signal speed enforcement",
      1: "Fixed speed camera",
      2: "Section control start",
      3: "Section control end",
      4: "Section control",
      7: "Mobile speed camera",
      8: "Speed camera zone",
      13: "Traffic data",
      17: "Parking enforcement",
      20: "School zone start",
      21: "School zone end",
      22: "Speed bump",
      29: "Accident-prone section",
      30: "Sharp curve",
      38: "Frequent speeding",
      63: "Drowsy rest area",
      84: "Road caution",
    }
    return labels.get(sdi_type_int, f"SDI type {sdi_type_int}")

  def _navi_debug_line(self, label: str, value: Any) -> str:
    text = "" if value is None else str(value)
    return f"{label}: {text}"[:120]

  def _navi_debug_from_event(self, obj: Any, event_type: str, event_time_ms: int) -> dict[str, Any]:
    title = f"NAVI {event_type}"
    severity = "normal"
    lines: list[str] = []
    speed_limit_kph: int | None = None
    traffic_light: dict[str, Any] | None = None

    if isinstance(obj, dict) and event_type == "rgdata" and isinstance(obj.get("rgdata"), dict):
      rgdata = self._normalize_rgdata(obj["rgdata"])
      sdi_type = rgdata.get("nSdiType")
      sdi_plus_type = rgdata.get("nSdiPlusType")
      if sdi_type in (0, 1, 2, 3, 4, 7, 8, 75, 76):
        severity = "warning"
      if sdi_type == 22 or sdi_plus_type == 22:
        severity = "caution"

      road_name = rgdata.get("szPosRoadName") or rgdata.get("szNearDirName") or ""
      tbt_text = rgdata.get("szTBTMainText") or rgdata.get("szNearDirName") or ""
      speed_limit_kph = self._safe_int_or_none(rgdata.get("nRoadLimitSpeed"), minimum=1, maximum=300)
      title = "NAVI rgdata"
      lines.extend((
        self._navi_debug_line("Road", road_name),
        self._navi_debug_line("Speed", f"{rgdata.get('nPosSpeed', '--')} / limit {rgdata.get('nRoadLimitSpeed', '--')} km/h"),
        self._navi_debug_line("TBT", f"{tbt_text}  {rgdata.get('nTBTDist', '--')}m type {rgdata.get('nTBTTurnType', '--')}"),
        self._navi_debug_line("SDI", f"{self._sdi_label(sdi_type)}  {rgdata.get('nSdiDist', '--')}m limit {rgdata.get('nSdiSpeedLimit', '--')}"),
      ))
      if sdi_plus_type not in (None, 0, -1):
        lines.append(self._navi_debug_line("SDI+", f"{self._sdi_label(sdi_plus_type)}  {rgdata.get('nSdiPlusDist', '--')}m"))
      if rgdata.get("nLaneCount") is not None or rgdata.get("currentLane") is not None:
        lines.append(self._navi_debug_line("Lane", f"{rgdata.get('currentLane', '--')}/{rgdata.get('nLaneCount', '--')} rec {rgdata.get('recommendedLaneNumbers', '--')}"))

    elif isinstance(obj, dict) and event_type in ("vrtx", "route"):
      points = self._extract_route_points(obj.get(event_type))
      title = "NAVI route"
      if points:
        lines.extend((
          self._navi_debug_line("Route points", len(points)),
          self._navi_debug_line("First", f"{points[0][1]:.6f}, {points[0][0]:.6f}"),
          self._navi_debug_line("Last", f"{points[-1][1]:.6f}, {points[-1][0]:.6f}"),
        ))
      else:
        lines.append("Route points: 0")

    elif isinstance(obj, dict) and event_type == "sinf" and isinstance(obj.get("sinf"), dict):
      sinf = obj["sinf"]
      title = "Traffic light"
      traffic_light = self._traffic_light_debug_from_sinf(sinf)
      if sinf.get("redLightOn"):
        severity = "stop"
      elif sinf.get("leftLightOn") or sinf.get("greenLightOn"):
        severity = "go"
      lines.extend((
        self._navi_debug_line("Distance", f"{sinf.get('distance', '--')}m"),
        self._navi_debug_line("Red", f"{sinf.get('redLightOn')} {sinf.get('redLightRemainTime', '--')}s"),
        self._navi_debug_line("Green", f"{sinf.get('greenLightOn')} {sinf.get('greenLightRemainTime', '--')}s"),
        self._navi_debug_line("Left", f"{sinf.get('leftLightOn')} {sinf.get('leftLightRemainTime', '--')}s"),
      ))

    elif isinstance(obj, dict) and event_type == "ssinf" and isinstance(obj.get("ssinf"), dict):
      ssinf = obj["ssinf"]
      title = "Traffic light detail"
      traffic_light = self._traffic_light_debug_from_ssinf(ssinf)
      red_active = any(str(ssinf.get(key, "")).upper() == "RED_LIGHT_ON" for key in ("straight", "left", "right", "uturn"))
      green_active = any(str(ssinf.get(key, "")).upper() == "GREEN_LIGHT_ON" for key in ("straight", "left", "right", "uturn"))
      severity = "stop" if red_active else "go" if green_active else "normal"
      lines.extend((
        self._navi_debug_line("Distance", f"{ssinf.get('distance', '--')}m"),
        self._navi_debug_line("Straight", f"{ssinf.get('straight', '--')} {ssinf.get('straight_remain_time', '--')}s"),
        self._navi_debug_line("Left", f"{ssinf.get('left', '--')} {ssinf.get('left_remain_time', '--')}s"),
        self._navi_debug_line("Right", f"{ssinf.get('right', '--')} {ssinf.get('right_remain_time', '--')}s"),
      ))

    elif isinstance(obj, dict) and event_type == "complexCrossroad" and isinstance(obj.get("complexCrossroad"), dict):
      crossroad = obj["complexCrossroad"]
      title = "Complex crossroad"
      severity = "caution" if crossroad.get("show") else "normal"
      lines.extend((
        self._navi_debug_line("Show", crossroad.get("show")),
        self._navi_debug_line("Image", f"{crossroad.get('imageWidth', '--')}x{crossroad.get('imageHeight', '--')} {crossroad.get('imageMime', '')}"),
        self._navi_debug_line("Progress", f"{crossroad.get('totalMeters', '--')}m ratio {crossroad.get('remainRatio', '--')}"),
        self._navi_debug_line("URL", crossroad.get("imageUrl", "")),
      ))

    else:
      keys = list(obj.keys())[:10] if isinstance(obj, dict) else []
      lines.append(self._navi_debug_line("Keys", ", ".join(keys)))

    return {
      "receivedMono": time.monotonic(),
      "eventTimeMs": event_time_ms,
      "type": event_type,
      "title": title,
      "severity": severity,
      "lines": [line for line in lines if line],
      "speedLimitKph": speed_limit_kph,
      "trafficLight": traffic_light,
    }

  def _write_navi_debug_param(self, obj: Any, event_type: str, event_time_ms: int):
    try:
      debug = self._navi_debug_from_event(obj, event_type, event_time_ms)
      self.params_memory.put_nonblocking(NAVI_DEBUG_PARAM, json.dumps(debug, ensure_ascii=False))
    except Exception as e:
      print(f"navi debug param error: {e}")

  def _store_navi_event(self, obj: Any, event_type: str, event_time_ms: int):
    event = {
      "receivedAt": datetime.now().astimezone().isoformat(timespec="milliseconds"),
      "eventTimeMs": event_time_ms,
      "type": event_type,
      "summary": self._summarize_navi_event(event_type, obj),
    }
    with self._navi_event_lock:
      self._last_navi_event = event
      self._last_navi_event_by_type[event_type] = event

  def _normalize_rgdata(self, rgdata: Any):
    if not isinstance(rgdata, dict):
      return rgdata

    merged = dict(rgdata)
    for group_key in ("guidance", "sdi", "lane"):
      group = rgdata.get(group_key)
      if isinstance(group, dict):
        for key, value in group.items():
          merged.setdefault(key, value)
    return merged


  def _is_stale_rgdata(self, timestamp_ms: int):
    if timestamp_ms <= 0:
      return False, 0

    with self._rgdata_ts_lock:
      last_ts = self._last_rgdata_timestamp_ms
      # Further back than any late packet: the phone clock was corrected or another phone connected.
      if last_ts - RGDATA_CLOCK_BACK_MS <= timestamp_ms <= last_ts:
        return True, last_ts

      self._last_rgdata_timestamp_ms = timestamp_ms
      return False, last_ts

  def _dispatch_obj(self, obj: Any):
    if obj is None:
      return

    # obj가 str이면 여기서 JSON 파싱
    if isinstance(obj, str):
      s = obj.strip()
      if not s:
        return
      try:
        obj = json.loads(s)
      except Exception:
        # JSON 아니면 unknown 처리
        return self.handle_unknown(s[:200])

    if not isinstance(obj, dict):
      return self.handle_unknown(obj)

    # ms-xy1.0: carrot-wip event bookkeeping (cluster navi debug / crossroad image); ms-xy keeps the route,
    # rgdata and signal handling below.
    event_type = self._detect_navi_event_type(obj)
    event_time_ms = self._get_timestamp_ms(obj)
    try:
      self._store_navi_event(obj, event_type, event_time_ms)
    except Exception as e:
      print(f"navi event store error: {e}")
    handled = False

    if "complexCrossroad" in obj:
      self._safe_dispatch_handler("complexCrossroad", self.handle_complex_crossroad, obj["complexCrossroad"])
      handled = True

    if "vrtx" in obj:
      self.handle_route(obj["vrtx"])
      handled = True

    if "route" in obj:
      # carrot-wip: newer apps send the route under "route" (same point formats as vrtx).
      self._safe_dispatch_handler("route", self.handle_route, obj["route"])
      handled = True

    if "rgdata" in obj:
      stale, last_ts = self._is_stale_rgdata(event_time_ms)
      if stale:
        print(f"[STALE DROP] rgdata ts={event_time_ms} <= last={last_ts}")
      else:
        # carrot-wip: newer apps group guidance/sdi/lane fields; flatten them for CarrotServ.update.
        self.handle_carrot_state(self._normalize_rgdata(obj["rgdata"]))
      handled = True

    if "ssinf" in obj:
      self._write_legacy_signal_hud("ssinf", obj["ssinf"])
      handled = True

    if "sinf" in obj:
      self.handle_traffic_light(obj["sinf"])
      # If both arrive in one packet, retain the more precise per-direction
      # ssinf observation instead of overwriting it with the generic sinf.
      if "ssinf" not in obj:
        self._write_legacy_signal_hud("sinf", obj["sinf"])
      handled = True

    if handled:
      self._write_navi_debug_param(obj, event_type, event_time_ms)
    else:
      self.handle_unknown({"type": event_type, "keys": list(obj.keys())[:10]})

  def _safe_dispatch_handler(self, label: str, handler: Any, *args: Any):
    try:
      return handler(*args)
    except Exception as e:
      print(f"navi {label} handler error: {e}")
      traceback.print_exc()
      return None

  def carrot_navi_http_thread(self):
    while self.is_running:
      try:
        asyncio.run(self.carrot_navi_http_server(self.carrot_navi_http_port))
      except Exception as e:
        print("HTTP server error:", e)
      time.sleep(NAVI_SERVER_RETRY_S)

  def carrot_navi_tcp_server(self, port: int = 7712):
    while self.is_running:
      try:
        self._carrot_navi_tcp_server(port)
      except Exception as e:
        print("TCP server error:", e)
      time.sleep(NAVI_SERVER_RETRY_S)

  @staticmethod
  def _enable_keepalive(conn):
    """The app may stay silent for minutes, so there is no read timeout. Probes find a phone that left the network;
    with the kernel default (2 h) it would hold the only connection for the rest of the drive."""
    conn.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
    for name, value in (("TCP_KEEPIDLE", 30), ("TCP_KEEPINTVL", 10), ("TCP_KEEPCNT", 6)):
      option = getattr(socket, name, None)
      if option is not None:
        conn.setsockopt(socket.IPPROTO_TCP, option, value)

  def _carrot_navi_tcp_server(self, port: int):
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
      server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
      server.bind(("0.0.0.0", port))
      server.listen(5)
      print("TCP server listening", port)
      while True:
        self._serve_navi_tcp_client(*server.accept())

  def _serve_navi_tcp_client(self, conn, addr):
    self.remote_addr = addr
    print("Connected:", addr)
    f = None
    try:
      self._enable_keepalive(conn)
      f = conn.makefile("r", encoding="utf-8", errors="ignore")
      while True:
        try:
          line = f.readline()
        except TimeoutError:
          print("TCP timeout: closing connection", addr)
          break

        if not line:
          break

        s = line.strip()
        if not s:
          continue

        try:
          obj = json.loads(s)
        except Exception:
          obj = s

        try:
          self._dispatch_obj(obj)
        except Exception as e:
          print("dispatch error:", e, "raw:", repr(s[:200]))

    except Exception as e:
      print("TCP error:", e)

    finally:
      for resource in (f, conn):  # the descriptor stays open until the file object is closed too
        try:
          if resource is not None:
            resource.close()
        except Exception:
          pass
      self.remote_addr = None

  async def carrot_http_post(self, request: web.Request):
    tmap_version = request.match_info.get("tmap_version", "")

    try:
      peer = request.transport.get_extra_info("peername")
    except Exception:
      peer = None

    #print(f"[HTTP] request from={peer} version={tmap_version}")

    try:
      obj = await request.json()
      #if isinstance(obj, dict):
      #  print(f"[HTTP] json keys={list(obj.keys())[:10]}")
      #else:
      #  print(f"[HTTP] json type={type(obj).__name__}")
    except Exception as e:
      print(f"[HTTP] json parse error: {e}")
      return web.json_response({
        "ok": False,
        "error": f"invalid json: {e}"
      }, status=400)

    if isinstance(obj, dict):
      obj["_tmap_version"] = tmap_version

    try:
      self._dispatch_obj(obj)
      #print(f"[HTTP] dispatch ok version={tmap_version}")
      #print(obj)
      return web.json_response({
        "ok": True,
        "tmap_version": tmap_version
      })
    except Exception as e:
      print(f"[HTTP] dispatch error: {e}")
      traceback.print_exc()
      return web.json_response({
        "ok": False,
        "error": str(e),
        "tmap_version": tmap_version
      }, status=500)

  async def carrot_http_health(self, request: web.Request):
    return web.json_response({
      "ok": True,
      "service": "carrot_navi_http"
    })

  async def carrot_navi_http_server(self, port: int = 7713):
    app = web.Application(client_max_size=NAVI_HTTP_MAX_BODY_SIZE)

    app.router.add_post("/api/navi/{tmap_version}", self.carrot_http_post)
    app.router.add_get("/health", self.carrot_http_health)

    runner = web.AppRunner(app, access_log=None)
    await runner.setup()

    site = web.TCPSite(runner, "0.0.0.0", port)
    await site.start()

    print("HTTP server listening", port)

    while True:
      await asyncio.sleep(3600)

def main():
  try:
    # ms-xy1.0: carrot-wip #617 core layout (driving processes elsewhere).
    set_core_affinity([0, 1, 2])
  except Exception:
    print("[carrot_man] failed to set core affinity")

  print("CarrotManager Started")
  #print("Carrot GitBranch = {}, {}".format(Params().get("GitBranch"), Params().get("GitCommitDate")))
  carrot_man = CarrotMan()

  print(f"CarrotMan {carrot_man}")
  threading.Thread(target=carrot_man.kisa_app_thread, daemon=True).start()
  threading.Thread(target=carrot_man.carrot_navi_thread, daemon=True).start()
  threading.Thread(target=carrot_man.carrot_navi_http_thread, daemon=True).start()

  while True:
    try:
      carrot_man.carrot_man_thread()
    except Exception as e:
      print(f"carrot_man error...: {e}")
      traceback.print_exc()
      time.sleep(10)


if __name__ == "__main__":
  main()
