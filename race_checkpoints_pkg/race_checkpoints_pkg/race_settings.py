"""Race settings edited in the browser GUI and applied live on the car (no ROS imports).

race_gui_node keeps the saved values in one JSON file and publishes them on /race/settings
(latched: a node that starts later still gets the last value). lap_manager_node and
checkpoint_detector_node apply them immediately. A setting that was never saved keeps its
race.yaml value; "Reset to defaults" clears the file so race.yaml applies again.
"""
import json
import os
import threading
import time

SETTINGS_TOPIC = '/race/settings'
DETECTOR_ECHO_TOPIC = '/race/detector_settings'   # detector reports what it applied
LANE_ECHO_TOPIC = '/race/lane_settings'           # lane_detection_node reports what it applied

# key, node that uses it, type, min, max, label, unit, help; 'group' is the heading in the GUI.
# 'scale' converts for display only (e.g. min_area_frac is shown as % of the camera frame).
SPEC = [
    {'key': 'laps_target', 'node': 'lap_manager', 'group': 'Lap timer', 'type': 'int', 'min': 1, 'max': 50,
     'label': 'Laps', 'unit': '', 'help': 'Circuits before the car stops by itself.'},
    {'key': 'wait_for_start', 'node': 'lap_manager', 'group': 'Lap timer', 'type': 'bool',
     'label': 'Wait for Start', 'unit': '', 'help': 'Hold zero throttle until the Start marker is seen.'},
    {'key': 'min_lap_s', 'node': 'lap_manager', 'group': 'Lap timer', 'type': 'float', 'min': 0.0, 'max': 600.0,
     'label': 'Shortest lap', 'unit': 's', 'help': 'Start or Goal sooner than this after a lap starts is ignored.'},
    {'key': 'cooldown_s', 'node': 'lap_manager', 'group': 'Lap timer', 'type': 'float', 'min': 0.0, 'max': 60.0,
     'label': 'Repeat window', 'unit': 's', 'help': 'Seeing the same marker again within this time counts as one pass.'},
    {'key': 'strict_order', 'node': 'lap_manager', 'group': 'Lap timer', 'type': 'bool',
     'label': 'Strict order', 'unit': '',
     'help': 'Only the next marker counts; others are ignored and the car keeps circling until it sees it.'},
    {'key': 'motors_off', 'node': 'lap_manager', 'group': 'Lap timer', 'type': 'bool',
     'label': 'Motors off (bench test)', 'unit': '',
     'help': 'Laps, flags and times work as normal, but the throttle stays at zero: hold markers up to a parked car.'},
    {'key': 'use_a', 'node': 'lap_manager', 'group': 'Lap timer', 'type': 'bool',
     'label': 'Use checkpoint A', 'unit': '', 'help': 'Off: a lap does not need A (turn all three off for Start -> Goal only).'},
    {'key': 'use_b', 'node': 'lap_manager', 'group': 'Lap timer', 'type': 'bool',
     'label': 'Use checkpoint B', 'unit': '', 'help': 'Off: a lap does not need B.'},
    {'key': 'use_c', 'node': 'lap_manager', 'group': 'Lap timer', 'type': 'bool',
     'label': 'Use checkpoint C', 'unit': '', 'help': 'Off: a lap does not need C.'},
    {'key': 'auto_place', 'node': 'gui', 'group': 'Markers', 'type': 'bool',
     'label': 'Move map markers automatically', 'unit': '',
     'help': 'After every timed circle the map markers move to where the car saw them. Off: the map stays as it is.'},
    {'key': 'min_area_frac', 'node': 'detector', 'group': 'Markers', 'type': 'float', 'min': 0.0001, 'max': 0.25, 'scale': 100,
     'label': 'Min marker size', 'unit': '% of frame', 'help': 'Raise it if markers count from too far away.'},
    {'key': 'confirm_frames', 'node': 'detector', 'group': 'Markers', 'type': 'int', 'min': 1, 'max': 20,
     'label': 'Frames to confirm', 'unit': '', 'help': 'Frames in a row a marker must be seen before it counts.'},
    # lane_detection_node: follows white and/or yellow tape (HSV ranges are OpenCV's: H 0-179, S/V 0-255)
    {'key': 'curve_bias', 'node': 'lane', 'group': 'Circle following', 'type': 'float', 'min': -2.0, 'max': 2.0,
     'label': 'Ring turn', 'unit': '',
     'help': 'The fixed left turn the car always drives (steering error; negative = left). '
             'Circle too big: more negative. Too tight: less negative.'},
    {'key': 'lost_bias', 'node': 'lane', 'group': 'Circle following', 'type': 'float', 'min': -3.0, 'max': 1.0,
     'label': 'Turn with no line', 'unit': '',
     'help': 'Used while the blue edge is out of view (the gap at each entry). Goes straight out at an entry: '
             'more negative. Cuts into the island there: less negative.'},
    {'key': 'entry_detect', 'node': 'lane', 'group': 'Circle following', 'type': 'bool',
     'label': 'Entry detection', 'unit': '',
     'help': 'On: when the blue edge straightens out before an entry, the car takes the gap turn early '
             'instead of drifting out. Off: it only turns harder once the edge is gone (the Dec 3 behaviour).'},
    {'key': 'edge_near', 'node': 'lane', 'group': 'Circle following', 'type': 'float', 'min': 0.0, 'max': 1.0,
     'label': 'Entry detection: edge only far away', 'unit': '',
     'help': 'If the blue edge stops above this fraction of the lane band (it does not come down beside the car), '
             'the car is heading at it: take the gap turn. 0 = off. Ring edge reaches ~1.0.'},
    {'key': 'entry_bend', 'node': 'lane', 'group': 'Circle following', 'type': 'float', 'min': -1.0, 'max': 1.0,
     'label': 'Entry detection: edge lean', 'unit': '',
     'help': 'When the blue edge leans less than this, an entry is ahead and the car takes the gap turn early '
             '(ring: -0.13 to -0.32, entries: -0.05 and up). Still drifts out at entries: lower it (e.g. -0.09). '
             'Takes the gap turn on the plain ring: raise it.'},
    {'key': 'correction_limit', 'node': 'lane', 'group': 'Circle following', 'type': 'float', 'min': 0.0, 'max': 9.0,
     'label': 'Line may add left', 'unit': '',
     'help': 'The blue edge may add at most this much left turn (car drifting outward).'},
    {'key': 'correction_right', 'node': 'lane', 'group': 'Circle following', 'type': 'float', 'min': 0.0, 'max': 9.0,
     'label': 'Line may ease the turn by', 'unit': '',
     'help': 'The blue edge may take at most this much of the left turn away, so the edge bending out at an entry '
             '(or the straights\' blue edges) cannot straighten the car. Struggles to correct: raise. '
             'Still heads down a straight: lower.'},
    {'key': 'blue_target_x', 'node': 'lane', 'group': 'Circle following', 'type': 'float', 'min': 0.5, 'max': 0.98,
     'scale': 100, 'label': 'Blue edge position', 'unit': '% from left',
     'help': 'Where the outer edge should sit in the image. Car too close to the edge: raise. Too far in: lower.'},
    {'key': 'blue_min_x', 'node': 'lane', 'group': 'Circle following', 'type': 'float', 'min': 0.0, 'max': 0.9,
     'scale': 100, 'label': 'Ignore blue left of', 'unit': '% from left',
     'help': 'Blue further left (the island line) is never followed.'},
    {'key': 'blue_v_min', 'node': 'lane', 'group': 'Circle following', 'type': 'int', 'min': 0, 'max': 255,
     'label': 'Blue: min brightness', 'unit': '', 'help': 'Tape is 140-220, jeans below 50.'},
    {'key': 'bg_v_min', 'node': 'lane', 'group': 'Circle following', 'type': 'int', 'min': 0, 'max': 255,
     'label': 'Ignore blue on dark floor', 'unit': '',
     'help': 'Blue whose surroundings are darker than this is the blue rug, not tape on wood (wood 159-229, rug 94-133 '
             'on Dec 3). 0 = off. Tape lost in a dark spot: lower it.'},
    {'key': 'blue_s_min', 'node': 'lane', 'group': 'Circle following', 'type': 'int', 'min': 0, 'max': 255,
     'label': 'Blue: min saturation', 'unit': '', 'help': 'Tape is about 100-180.'},
    {'key': 'roi_top', 'node': 'lane', 'group': 'Circle following', 'type': 'float', 'min': 0.3, 'max': 0.95,
     'scale': 100, 'label': 'Look below', 'unit': '% from top',
     'help': 'Only the image below this line is searched. Higher = ignores more of the room but sees the edge later.'},
    {'key': 'record_lane', 'node': 'lane', 'group': 'Circle following', 'type': 'bool',
     'label': 'Record Lane view', 'unit': '',
     'help': 'Save 2 Lane view pictures per second on the car (/home/projects/lane_frames) to look at after a run.'},
]
BY_KEY = {s['key']: s for s in SPEC}


class SettingsError(ValueError):
    pass


def validate(values):
    """Return a clean {key: value} for the given (possibly partial) values, or raise SettingsError."""
    if not isinstance(values, dict):
        raise SettingsError('values must be an object')
    clean = {}
    for key, v in values.items():
        s = BY_KEY.get(key)
        if s is None:
            raise SettingsError(f'unknown setting: {key}')
        if s['type'] == 'bool':
            if not isinstance(v, bool):
                raise SettingsError(f'{s["label"]}: must be true or false')
            clean[key] = v
            continue
        if isinstance(v, bool) or not isinstance(v, (int, float)) or v != v:
            raise SettingsError(f'{s["label"]}: must be a number')
        if s['type'] == 'int':
            if float(v) != int(v):
                raise SettingsError(f'{s["label"]}: must be a whole number')
            v = int(v)
        else:
            v = round(float(v), 6)
        if not s['min'] <= v <= s['max']:
            scale = s.get('scale', 1)
            raise SettingsError(f'{s["label"]}: must be from {s["min"] * scale:g} to {s["max"] * scale:g}'
                                + (f' {s["unit"]}' if s['unit'] else ''))
        clean[key] = v
    return clean


def for_node(values, node):
    """The subset of values that one node ('lap_manager', 'detector', 'lane' or 'gui') uses."""
    return {k: v for k, v in values.items() if k in BY_KEY and BY_KEY[k]['node'] == node}


def message(store_state):
    """JSON text published on SETTINGS_TOPIC."""
    return json.dumps({'values': store_state['values'], 'saved_at': store_state['saved_at'],
                       'version': store_state['version']})


def parse_message(text):
    """Return (values, saved_at) from a SETTINGS_TOPIC message; bad values are dropped, not applied."""
    data = json.loads(text)
    values = data.get('values') or {}
    try:
        values = validate(values)
    except SettingsError:
        values = {k: v for k, v in values.items() if k in BY_KEY and _ok(k, v)}
    return values, data.get('saved_at')


def _ok(key, v):
    try:
        validate({key: v})
        return True
    except SettingsError:
        return False


class SettingsStore:
    """Thread-safe saved settings in one JSON file. `version` goes up on every save or reset."""

    def __init__(self, path):
        self.path = path
        self.lock = threading.Lock()
        self.version = 0
        self.values = {}           # only what was saved from the GUI; the rest stays as in race.yaml
        self.saved_at = None
        self.load_error = None
        try:
            with open(path, encoding='utf-8') as f:
                data = json.load(f)
            # a setting this version does not know (e.g. saved on another branch) is skipped, not fatal
            self.values = validate({k: v for k, v in (data.get('values') or {}).items() if k in BY_KEY})
            self.saved_at = data.get('saved_at')
            self.version = 1
        except FileNotFoundError:
            pass
        except (OSError, ValueError) as e:
            self.values = {}
            self.load_error = f'could not read {path}: {e}'

    def get(self):
        with self.lock:
            return {'version': self.version, 'values': dict(self.values), 'saved_at': self.saved_at}

    def save(self, values):
        clean = validate(values)
        with self.lock:
            merged = dict(self.values, **clean)
            saved_at = time.time()
            os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
            tmp = self.path + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as f:
                json.dump({'values': merged, 'saved_at': saved_at}, f, indent=2)
            os.replace(tmp, self.path)
            self.values, self.saved_at = merged, saved_at
            self.version += 1
            return {'version': self.version, 'values': dict(merged), 'saved_at': saved_at}

    def reset(self):
        with self.lock:
            try:
                os.remove(self.path)
            except FileNotFoundError:
                pass
            self.values, self.saved_at = {}, time.time()
            self.version += 1
            return {'version': self.version, 'values': {}, 'saved_at': self.saved_at}


def handle_get(store):
    return dict(store.get(), spec=SPEC)


def handle_post(store, body):
    """Shared POST /settings logic: {"values": {...}} saves, {"reset": true} clears.
    Returns (http_code, reply_dict, changed)."""
    try:
        data = json.loads(body.decode('utf-8'))
        if not isinstance(data, dict):
            raise SettingsError('request must be a JSON object')
        state = store.reset() if data.get('reset') is True else store.save(data.get('values'))
        return 200, dict(state, spec=SPEC), True
    except (UnicodeDecodeError, ValueError) as e:     # SettingsError is a ValueError
        return 400, {'error': str(e) if isinstance(e, SettingsError) else 'request was not valid JSON'}, False
    except OSError as e:
        return 500, {'error': f'could not save the settings: {e}'}, False
