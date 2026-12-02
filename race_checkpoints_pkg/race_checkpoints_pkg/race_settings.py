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

# key, node that uses it, type, min, max, label, unit, help.
# 'scale' converts for display only (min_area_frac is shown as % of the camera frame).
SPEC = [
    {'key': 'laps_target', 'node': 'lap_manager', 'type': 'int', 'min': 1, 'max': 50,
     'label': 'Laps', 'unit': '', 'help': 'Circuits before the car stops by itself.'},
    {'key': 'wait_for_start', 'node': 'lap_manager', 'type': 'bool',
     'label': 'Wait for Start', 'unit': '', 'help': 'Hold zero throttle until the Start marker is seen.'},
    {'key': 'min_lap_s', 'node': 'lap_manager', 'type': 'float', 'min': 0.0, 'max': 600.0,
     'label': 'Shortest lap', 'unit': 's', 'help': 'Start or Goal sooner than this after a lap starts is ignored.'},
    {'key': 'cooldown_s', 'node': 'lap_manager', 'type': 'float', 'min': 0.0, 'max': 60.0,
     'label': 'Repeat window', 'unit': 's', 'help': 'Seeing the same marker again within this time counts as one pass.'},
    {'key': 'min_area_frac', 'node': 'detector', 'type': 'float', 'min': 0.0001, 'max': 0.25, 'scale': 100,
     'label': 'Min marker size', 'unit': '% of frame', 'help': 'Raise it if markers count from too far away.'},
    {'key': 'confirm_frames', 'node': 'detector', 'type': 'int', 'min': 1, 'max': 20,
     'label': 'Frames to confirm', 'unit': '', 'help': 'Frames in a row a marker must be seen before it counts.'},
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
    """The subset of values that one node ('lap_manager' or 'detector') uses."""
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
            self.values = validate(data.get('values') or {})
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
