"""Saved track layout: where each marker sits on the GUI's track map (no ROS imports).

Positions are fractions of the drawn track loop, 0..1, measured from the drawing's own origin
(bottom middle), not from START. So moving START on the map does not move the other markers.
The browser GUI edits them; race_gui_node (and the local test server) serve and save them.
"""
import json
import os
import threading
import time


class LayoutError(ValueError):
    pass


def validate(positions, labels):
    """Return a clean {label: float} or raise LayoutError. Every label must be present, each
    in [0, 1), and the markers must go round the loop in lap order without touching."""
    if not isinstance(positions, dict):
        raise LayoutError('positions must be an object')
    if set(positions) != set(labels):
        raise LayoutError(f'positions must have exactly these markers: {", ".join(labels)}')
    clean = {}
    for lbl in labels:
        v = positions[lbl]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not 0.0 <= float(v) < 1.0:
            raise LayoutError(f'{lbl}: position must be a number from 0 up to (not including) 1')
        clean[lbl] = round(float(v), 5)
    # going forward round the loop from START, the markers must appear in lap order
    t0 = clean[labels[0]]
    rel = [(clean[lbl] - t0) % 1.0 for lbl in labels]
    if any(b - a < 0.005 for a, b in zip(rel, rel[1:])):
        raise LayoutError('markers must stay in lap order (' + ' → '.join(labels) + ') and not overlap')
    return clean


class LayoutStore:
    """Thread-safe layout kept in one JSON file. `version` goes up on every save so open
    browsers can notice someone else's change."""

    def __init__(self, path):
        self.path = path
        self.lock = threading.Lock()
        self.version = 0
        self.positions = None      # None = nothing saved yet: the page uses its built-in defaults
        self.saved_at = None
        self.load_error = None
        try:
            with open(path, encoding='utf-8') as f:
                data = json.load(f)
            self.positions = data.get('positions')
            self.saved_at = data.get('saved_at')
            self.version = 1
        except FileNotFoundError:
            pass
        except (OSError, ValueError) as e:
            self.load_error = f'could not read {path}: {e}'

    def get(self):
        with self.lock:
            return {'version': self.version, 'positions': self.positions, 'saved_at': self.saved_at}

    def save(self, positions, labels):
        clean = validate(positions, labels)
        with self.lock:
            saved_at = time.time()
            os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
            tmp = self.path + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as f:
                json.dump({'positions': clean, 'labels': list(labels), 'saved_at': saved_at}, f, indent=2)
            os.replace(tmp, self.path)
            self.positions, self.saved_at = clean, saved_at
            self.version += 1
            return {'version': self.version, 'positions': clean, 'saved_at': saved_at}


def handle_post(store, body, labels, race):
    """Shared POST /layout logic. Returns (http_code, reply_dict)."""
    if race and race.get('state') == 'racing':
        return 409, {'error': 'The race is running: marker positions are locked until it ends.'}
    try:
        data = json.loads(body.decode('utf-8'))
        return 200, store.save(data.get('positions') if isinstance(data, dict) else None, labels)
    except (UnicodeDecodeError, ValueError) as e:     # LayoutError is a ValueError
        return 400, {'error': str(e) if isinstance(e, LayoutError) else 'request was not valid JSON'}
    except OSError as e:
        return 500, {'error': f'could not save the layout: {e}'}
