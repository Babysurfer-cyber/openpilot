"""Road speed limit for the on-screen LIMIT/CAM box, from the car's own navigation (display only).

Priority, all of it only while 0x4A3 is current (navDataValid):
  1. CAM: a 0x4BE camera within range, else a 0x4A3 camera/section (MapSource 2) with the 0x4A3 limit
  2. the 0x4A3 road limit
  3. the last 0x4BE speed limit zone, received at most ZONE_HOLD_M ago
  0 is unknown: the UI then shows the app's limit, or "-".

Zone frames (type 16, kind 7) always come with offset 0 and only when the limit changes, so the last one
holds for the road the car is on. On IC/JC links it is often still the mainline's, which is why 0x4A3 comes
first. This never feeds speed control: ret.speedLimit, the VehicleNaviCanControl queue and auto mode do not
read it, and it does not depend on either setting.
"""

CAMERA_RANGE_M = 50.0  # the camera windows of the speed-control queue (carstate._update_vehicle_navi_events)
CAMERA_RANGE_FAST_M = 100.0
CAMERA_FAST_KPH = 80
CAMERA_MERGE_M = 20.0
MAX_CAMERAS = 32
ZONE_HOLD_M = 5000.0  # recorded drives: past 1 km a held zone matched 0x4A3 wherever both existed (to 5 km)
MAP_SOURCE_CAMERA = 2


class SpeedLimitDisplay:
  def __init__(self):
    self.seen = {}  # address -> last processed receipt, ns (carstate._update_speed_limit_display)
    self.route_reset_time = 0
    self.cameras = []  # [target odometer m, limit kph], ascending target
    self.zone = None  # (limit kph, odometer m at receipt)

  def route_reset(self, timestamp):
    # Camera offsets run along the old route, and a camera received at or before the reset belongs to it.
    # A zone is where the car is and stays.
    self.route_reset_time = timestamp
    self.cameras = []

  def add(self, timestamp, event_type, limit, offset, odometer):
    """A classified 0x4BE type-16 event (carstate._classify_vehicle_navi_profile)."""
    if event_type == "speed_limit_zone":
      self.zone = (limit, odometer)
    elif event_type == "camera" and timestamp > self.route_reset_time:
      target = odometer + offset
      for camera in self.cameras:
        if abs(camera[0] - target) < CAMERA_MERGE_M:
          camera[0], camera[1] = target, limit
          break
      else:
        self.cameras.append([target, limit])
      self.cameras.sort(key=lambda camera: camera[0])
      del self.cameras[MAX_CAMERAS:]

  def update(self, odometer, nav_valid, nav_limit, map_source):
    """(limit kph, camera) for this frame; (0, False) unknown."""
    self.cameras = [camera for camera in self.cameras if camera[0] > odometer]
    if self.zone is not None and odometer - self.zone[1] > ZONE_HOLD_M:
      self.zone = None
    if not nav_valid:
      return 0.0, False

    for target, limit in self.cameras:
      if target - odometer <= (CAMERA_RANGE_FAST_M if limit >= CAMERA_FAST_KPH else CAMERA_RANGE_M):
        return float(limit), True
    if nav_limit > 0:
      return float(nav_limit), map_source == MAP_SOURCE_CAMERA
    if self.zone is not None:
      return float(self.zone[0]), False
    return 0.0, False
