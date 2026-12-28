"""Validated mapping storage, HID decoding and short-lived local commands."""
from collections import deque
import json
import os
from pathlib import Path
import re
import time
import uuid

CONFIG_PATH = Path('/data/carrot/bluetooth.json')
RUNTIME = Path('/dev/shm/carrot-bluetooth')
REMOTE_BUTTONS = ('accelCruise', 'decelCruise', 'gapAdjustCruise', 'lfaButton', 'cancel')
ACTIONS = ('none', *REMOTE_BUTTONS, *(button + 'Long' for button in REMOTE_BUTTONS),
           'laneLeft', 'laneRight', 'blinkerLeft', 'blinkerRight', 'paddleDecel', 'carrotCruise')
DOUBLE_SECONDS = 0.35
LONG_SECONDS = 0.7
REPEAT_SECONDS = 0.5
MAX_HOLD_SECONDS = 10
REPEAT_ACTIONS = ('accelCruise', 'decelCruise', 'accelCruiseLong', 'decelCruiseLong')
COMMAND_TTL = 0.4
REMOTE_LOCKED_FILE = '/dev/shm/carrot_remote_locked'  # one-shot marker: CarrotPlanner raises the alert
# Linux input codes. A wheel step and a D-pad (hat axis) are stored as the key codes Linux has for them.
WHEEL_AXES, SCROLL_UP, SCROLL_DOWN = (8, 11), 177, 178  # REL_WHEEL and its high-resolution twin
DPAD_AXES = {16: (546, 547), 17: (544, 545)}  # ABS_HAT0X: left/right, ABS_HAT0Y: up/down
BLUETOOTH_CANCEL = -3  # Explicit driver cancel, including PCM cruise; -1/-2 retain their existing meanings.
DEFAULT_MAPPING = {'up': 'accelCruise', 'down': 'decelCruise', 'left': 'laneLeft', 'right': 'laneRight',
                   'center': 'paddleDecel', '1': 'gapAdjustCruise', '2': 'none'}
MAC = re.compile(r'^(?:[0-9A-F]{2}:){5}[0-9A-F]{2}$')
TOKEN = re.compile(r'^(?:up|down|left|right|center|1|2|key:[0-9]{1,4}|swipe:[xy][+-]|tap:[0-9]{1,5}:[0-9]{1,5})(?:@double|@long)?$')


def address(value):
  value = str(value).upper()
  if not MAC.fullmatch(value):
    raise ValueError('invalid Bluetooth address')
  return value


def is_button(code):
  """Keys, mouse and gamepad buttons. 320-335 (BTN_DIGI) are the contact states of a touch surface."""
  return not 320 <= code < 336


def read_json(path, default=None):
  try:
    with open(path, 'rb') as stream:
      return json.loads(stream.read().decode('utf-8'))
  except (OSError, ValueError):
    return default


def atomic_json(path, value, mode=0o600):
  path = Path(path)
  path.parent.mkdir(parents=True, exist_ok=True)
  temporary = path.with_name(path.name + '.' + uuid.uuid4().hex + '.tmp')
  try:
    with temporary.open('x', encoding='utf-8') as f:
      os.chmod(temporary, mode)
      json.dump(value, f, ensure_ascii=False)
      f.flush()
    os.replace(temporary, path)
  finally:
    temporary.unlink(missing_ok=True)


def validate_config(data):
  if not isinstance(data, dict) or not isinstance(data.get('devices', {}), dict):
    raise ValueError('devices must be an object')
  if len(data.get('devices', {})) > 16:
    raise ValueError('at most 16 remotes')
  result = {'version': 1, 'devices': {}}
  for mac, device in data.get('devices', {}).items():
    mac = address(mac)
    if not isinstance(device, dict) or device.get('profile') not in ('yiser-j6', 'generic'):
      raise ValueError('unknown input profile')
    mapping = device.get('mapping', {})
    if not isinstance(mapping, dict) or len(mapping) > 192 or len({k.split('@')[0] for k in mapping}) > 64:
      raise ValueError('invalid mapping')
    for key, action in mapping.items():
      if not TOKEN.fullmatch(key) or action not in ACTIONS:
        raise ValueError('invalid button or action')
      if key.startswith('key:') and not 0 <= int(key.split('@')[0][4:]) <= 767:
        raise ValueError('invalid Linux key code')
    if type(device.get('enabled', False)) is not bool:
      raise ValueError('enabled must be boolean')
    gestures = device.get('gestures', {kind: any(k.endswith('@' + kind) and v != 'none' for k, v in mapping.items())
                                       for kind in ('double', 'long')})
    if not isinstance(gestures, dict) or set(gestures) != {'double', 'long'} or any(type(v) is not bool for v in gestures.values()):
      raise ValueError('gesture options must be double/long booleans')
    result['devices'][mac] = {'name': str(device.get('name', mac))[:80], 'profile': device['profile'],
                              'enabled': device.get('enabled', False), 'mapping': dict(mapping), 'gestures': dict(gestures)}
  return result


def config(path=CONFIG_PATH):
  try:
    return validate_config(read_json(path, {}))
  except (ValueError, TypeError):
    return {'version': 1, 'devices': {}}


class Clicks:
  """Release-triggered gestures. Single clicks wait only when double is assigned."""
  def __init__(self, mapping=None, learning=False, gestures=None):
    self.mapping = mapping or {}
    self.learning = learning
    self.gestures = gestures
    self.pending = {}

  def assigned(self, token, gesture):
    return self.learning or ((self.gestures is None or self.gestures.get(gesture, False)) and
                             self.mapping.get(token + '@' + gesture, 'none') != 'none')

  def flush(self, now):
    result = []
    for token, released in list(self.pending.items()):
      if now - released >= DOUBLE_SECONDS:
        del self.pending[token]
        if now - released <= COMMAND_TTL:
          result.append(token)
    return result

  def release(self, token, duration, now):
    result = self.flush(now)
    if not 0 <= duration <= 10:
      return result
    if duration >= LONG_SECONDS and self.assigned(token, 'long'):
      # A preceding short click is separate from this long press.
      if token in self.pending:
        del self.pending[token]
        result.append(token)
      return result + [token + '@long']
    if self.assigned(token, 'double'):
      if token in self.pending:
        del self.pending[token]
        return result + [token + '@double']
      self.pending[token] = now
      return result
    return result + [token]


class Decoder:
  """Decode complete SYN_REPORT frames; dropped/incomplete gestures never fire."""
  def __init__(self, profile='generic', mapping=None, learning=False, gestures=None):
    self.profile = profile
    self.x = self.y = 0
    self.touch = False
    self.start = None
    self.last = None
    self.started = 0.0
    self.down = {}
    self.pending_keys = []
    self.dropped = False
    self.clicks = Clicks(mapping, learning, gestures)
    self.fast = gestures is not None and not learning
    self.holds = {}
    self.frame_open = False
    self.repeated = set()
    self.pressed = False  # a button or a touch went down since the reader looked; not the steps of a wheel
    self.frame_ignored = self.ignored = None  # (type, code) of a completed frame that no mapping can use
    self.frame_used = False

  @property
  def active_longs(self):
    return {hold['token'] + '@long' for hold in self.holds.values() if hold['fired'] and not hold['expired']}

  def cancel_holds(self):
    for hold in self.holds.values():
      hold['expired'] = True

  def hold(self, source, token, started):
    previous = self.holds.get(source)
    if previous and previous['token'] != token:
      if previous['fired'] or previous['expired'] or previous.get('short_fired'):
        previous['expired'] = True  # Changing direction cannot resume a cancelled or already fired hold.
        return
      self.holds.pop(source, None)
      previous = None
    if not previous and token:
      self.holds[source] = {'token': token, 'started': started, 'last': None, 'fired': False, 'expired': False}

  def key_token(self, key):
    return '1' if self.profile == 'yiser-j6' and key == 115 else f'key:{key}'

  def immediate(self, token):
    return self.fast and not any(self.clicks.assigned(token, kind) for kind in ('double', 'long'))

  def synchronize_pressed(self, keys, now):
    """A held key at connect/config reload must be released before fast input."""
    self.down = {key: now for key in keys if is_button(key)}
    self.touch = 330 in keys
    self.dropped = bool(self.down or self.touch)

  def touch_token(self):
    dx, dy = self.last[0] - self.start[0], self.last[1] - self.start[1]
    if max(abs(dx), abs(dy)) >= 120:
      axis, delta = ('x', dx) if abs(dx) > abs(dy) else ('y', dy)
      token = f'swipe:{axis}{"+" if delta > 0 else "-"}'
      return {'swipe:y+': 'up', 'swipe:y-': 'down', 'swipe:x+': 'left', 'swipe:x-': 'right'}[token] if self.profile == 'yiser-j6' else token
    if self.profile == 'yiser-j6':
      if abs(self.last[0] - 300) <= 65 and abs(self.last[1] - 500) <= 65:
        return 'center'
      if abs(self.last[0] - 420) <= 65 and abs(self.last[1] - 850) <= 65:
        return '2'
      return None
    return f'tap:{round(self.last[0] / 25) * 25}:{round(self.last[1] / 25) * 25}'

  def flush(self, now):
    self.repeated.clear()
    if self.dropped or self.frame_open:
      return []
    result = self.clicks.flush(now)
    for source, hold in self.holds.items():
      duration = now - hold['started']
      age = now - self.started if source == 'touch' else duration
      if not 0 <= age <= MAX_HOLD_SECONDS:
        hold['expired'] = True
      token = hold['token']
      if hold['expired'] or duration < LONG_SECONDS or not self.clicks.assigned(token, 'long'):
        continue
      long_token = token + '@long'
      repeat = self.clicks.mapping.get(long_token) in REPEAT_ACTIONS
      if hold['fired'] and (not repeat or now - hold['last'] < REPEAT_SECONDS):
        continue
      if hold['fired']:
        self.repeated.add(long_token)
      hold['fired'] = True
      hold['last'] = now  # Never catch up missed ticks after a scheduler stall.
      result.append(long_token)
    return result

  def press(self, key, pressed, now):
    if pressed:
      self.pressed = self.pressed or key not in self.down
      self.down.setdefault(key, now)
    elif key in self.down:
      self.pending_keys.append((key, now - self.down.pop(key)))

  def feed(self, kind, code, value, now):
    self.repeated.clear()
    self.ignored = None
    self.frame_open = not (kind == 0 and code == 0)
    if kind == 0 and code == 3:  # SYN_DROPPED: ignore until all buttons have been released
      self.start = self.last = None
      self.down.clear()
      self.pending_keys.clear()
      self.clicks.pending.clear()
      self.holds.clear()
      self.dropped = True
      return []
    if kind == 3 and code in (0, 1):
      if code == 0:
        self.x = value
      else:
        self.y = value
    if kind == 1 and (code == 330 or is_button(code)):
      self.frame_used = True
      if code == 330:
        self.touch = value != 0
      elif value in (0, 1):
        self.press(code, value == 1, now)
    elif kind == 3 and code in DPAD_AXES:
      self.frame_used = True
      for key, pressed in zip(DPAD_AXES[code], (value < 0, value > 0), strict=True):
        self.press(key, pressed, now)
    elif kind == 2 and code in WHEEL_AXES:
      self.frame_used = True
      if code == WHEEL_AXES[0] and value:
        self.pending_keys.append((SCROLL_UP if value > 0 else SCROLL_DOWN, 0.0))  # one step: pressed and released
    elif kind in (1, 2, 3):
      self.frame_ignored = self.frame_ignored or (kind, code)
    if kind != 0 or code != 0:
      return []
    # Positions belong to a touch; alone they are a stick or a moving pointer.
    self.ignored = None if self.frame_used or self.touch else self.frame_ignored
    self.frame_used, self.frame_ignored = False, None
    if self.dropped:
      self.pending_keys.clear()
      if not self.touch and not self.down:
        self.dropped = False
      return []
    releases, tokens = [], []
    for key, duration in self.pending_keys:
      hold = self.holds.pop(key, {})
      if not hold.get('fired') and not hold.get('expired') and not hold.get('short_fired'):
        releases.append((self.key_token(key), duration))
    self.pending_keys.clear()
    for key, started in self.down.items():
      self.hold(key, self.key_token(key), started)
      hold = self.holds[key]
      if self.immediate(hold['token']) and not hold.get('short_fired') and not hold['expired']:
        tokens.append(hold['token'])
        hold['short_fired'] = True
    if self.touch:
      if self.start is None:
        self.pressed = True
        self.start = (self.x, self.y)
        self.started = now
      self.last = (self.x, self.y)
      self.hold('touch', self.touch_token(), now)
      hold = self.holds.get('touch', {})
      # A touch may begin over a tap target before becoming a swipe. Only a
      # confirmed direction can fire early; taps still complete on release.
      moving = max(abs(self.last[i] - self.start[i]) for i in (0, 1)) >= 120
      if moving and hold and self.immediate(hold['token']) and not hold.get('short_fired') and not hold['expired']:
        tokens.append(hold['token'])
        hold['short_fired'] = True
    elif self.start is not None:
      token = self.touch_token()
      hold = self.holds.pop('touch', {})
      self.start = self.last = None
      duration = now - self.started
      if token and not hold.get('fired') and not hold.get('expired') and not hold.get('short_fired') and 0 <= duration <= MAX_HOLD_SECONDS:
        if duration <= 1.5 or self.clicks.assigned(token, 'long'):
          releases.append((token, duration))
    for token, duration in releases:
      tokens.extend(self.clicks.release(token, duration, now))
    return tokens


class CommandWriter:
  """One writer, bounded per-channel event journals; devices never overwrite peers."""
  def __init__(self, root=RUNTIME):
    self.root = root
    self.events = {'cruise': [], 'lane': [], 'attention': [], 'blinker': []}
    self.session = uuid.uuid4().hex
    self.sequence = 0

  def publish(self, channel):
    atomic_json(self.root / f'{channel}.json', {'events': self.events[channel]})

  def prune(self, addresses, now, active_holds=None):
    for channel, events in self.events.items():
      kept = [e for e in events if e['address'] in addresses and 0 <= now - e['time'] <= COMMAND_TTL and
              (not e.get('hold') or active_holds is None or e['hold'] in active_holds)]
      if kept != events:
        self.events[channel] = kept
        self.publish(channel)

  def send(self, mac, action, now, hold=None, repeat=False):
    channel = 'blinker' if action in ('blinkerLeft', 'blinkerRight') else 'lane' if action in ('laneLeft', 'laneRight') else 'cruise'
    self._append(channel, mac, action, now, hold, repeat)

  def attention(self, mac, action, now):
    # Independent journal: DM must not consume, synthesize or repeat cruise actions.
    self._append('attention', mac, action, now, None, False)

  def _append(self, channel, mac, action, now, hold, repeat):
    self.sequence += 1
    events = [e for e in self.events[channel] if 0 <= now - e['time'] <= COMMAND_TTL and (not hold or e.get('hold') != hold)]
    events.append({'id': f'{self.session}:{self.sequence}', 'time': now, 'action': action, 'address': mac, 'hold': hold, 'repeat': repeat})
    self.events[channel] = events[-64:]
    self.publish(channel)


class InputGuard:
  """Refuses presses that a healthy remote does not send.

  LOCK_PRESSES presses within LOCK_WINDOW_S lock the whole remote until it has been quiet for UNLOCK_QUIET_S: a worn
  or wet contact raised the set speed from 80 to 156 km/h in 3 s. The fastest five presses of a wheel speed button
  in 179 logged minutes took 1.5 s. A lane button counts again only after LANE_REPEAT_S without a press, so that a
  bouncing contact does not ask for a second lane. The cancel buttons always pass."""
  LOCK_PRESSES = 5
  LOCK_WINDOW_S = 1.0
  UNLOCK_QUIET_S = 5.0
  LANE_REPEAT_S = 1.0
  BOUNCE_S = 0.05  # contacts this close are one press

  def __init__(self):
    self.presses = {}    # address: times of the recent presses
    self.locked = {}     # address: time of the last press while locked
    self.announced = set()
    self.lanes = {}      # (address, action): time of the last press

  def press(self, mac, now):
    """A button went down. Every press counts, whatever it is mapped to and also with the cruise off, so that a remote
    that keeps sending is locked already when the cruise comes on."""
    if self.is_locked(mac, now):
      self.locked[mac] = now
      return
    times = [t for t in self.presses.get(mac, ()) if now - t < self.LOCK_WINDOW_S]
    if not times or now - times[-1] >= self.BOUNCE_S:
      times.append(now)
    self.presses[mac] = times
    if len(times) >= self.LOCK_PRESSES:
      self.presses[mac] = []
      self.locked[mac] = now
      self.announced.discard(mac)

  def is_locked(self, mac, now):
    return mac in self.locked and now - self.locked[mac] < self.UNLOCK_QUIET_S

  def refuse(self, mac, action, now):
    """'' when the action may go out, else why not."""
    if action in ('cancel', 'cancelLong'):
      return ''
    if self.is_locked(mac, now):
      return 'locked'
    if action in ('laneLeft', 'laneRight'):
      last = self.lanes.get((mac, action))
      self.lanes[mac, action] = now
      if last is not None and now - last < self.LANE_REPEAT_S:
        return 'repeat'
    return ''

  def announce(self, mac):
    """True once per lock."""
    if mac in self.announced:
      return False
    self.announced.add(mac)
    return True


class CommandReader:
  """Read at most once, reject startup leftovers and expired commands."""
  def __init__(self, channel, root=RUNTIME):
    self.path = Path(root) / f'{channel}.json'
    self.learning_path = self.path.parent / 'learn.json'
    self.cancelled_path = self.path.parent / 'cancelled.json'
    self.started = time.monotonic()
    self.last_id = None
    self.seen = deque(maxlen=128)
    self.last_check = 0.0
    self.is_repeat = False

  def read(self, allowed=True, now=None):
    self.is_repeat = False
    now = time.monotonic() if now is None else now
    if now - self.last_check < 0.02:
      return None
    self.last_check = now
    payload = read_json(self.path, {})
    if not isinstance(payload, dict):
      return None
    messages = payload.get('events', [payload])
    if not isinstance(messages, list):
      return None
    checked = False
    for message in messages[-64:]:
      if not isinstance(message, dict) or not isinstance(message.get('id'), str) or message['id'] in self.seen:
        continue
      self.seen.append(message['id'])
      self.last_id = message['id']
      created = message.get('time', 0)
      if not isinstance(created, (int, float)) or not self.started <= created <= now or now - created > COMMAND_TTL:
        continue
      # Most polls are empty or already consumed. Never reuse permission
      # information across polls, even for repeated presses from one device.
      if not checked:
        learning = read_json(self.learning_path, {})
        cancelled = read_json(self.cancelled_path, {})
        checked = True
      cutoff = cancelled.get(message.get('address'), 0) if isinstance(cancelled, dict) else 0
      if isinstance(cutoff, (int, float)) and created <= cutoff:
        continue
      if isinstance(learning, dict) and learning.get('address') == message.get('address'):
        until = learning.get('until', 0)
        if isinstance(until, (int, float)) and until > now:
          continue
      if allowed and message.get('action') in ACTIONS:
        self.is_repeat = bool(message.get('repeat', False))
        return message['action']
    return None
