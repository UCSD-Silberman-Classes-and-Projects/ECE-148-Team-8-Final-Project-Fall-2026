"""Run the race GUI on a laptop with no car and no ROS (Python standard library only).

Serves race_checkpoints_pkg/web/index.html with a simulated race driven by the real LapTracker,
and the real layout save/load code. The fake car drives the loop at a steady speed and "sees" a
marker as it reaches that marker's spot on the map, so moving markers changes the race too.

Cycle: car parked 20 s (waiting for Start, editing allowed) -> drives until 3 laps are done
(racing, editing locked) -> 20 s finished (editing allowed) -> repeat.

Race settings saved in the page apply to the simulated lap manager at once, like on the car
(laps, shortest lap, repeat window, wait for Start). The detector settings are only echoed back.

    python -I scripts/gui_test_server.py            # then open http://localhost:8080
    python -I scripts/gui_test_server.py --port 8090 --lap 12
"""
import argparse
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..', 'race_checkpoints_pkg')
sys.path.insert(0, os.path.join(PKG, 'race_checkpoints_pkg'))
sys.path.insert(0, PKG)                     # track_calib imports race_checkpoints_pkg.track_layout
from lap_logic import LapTracker            # noqa: E402  (pure Python, no ROS)
from track_layout import LayoutStore, handle_post  # noqa: E402
import race_settings                               # noqa: E402
from race_checkpoints_pkg.track_calib import RingCalibrator, handle_calib   # noqa: E402

LABELS = ['START', 'A', 'B', 'C', 'GOAL']
DEFAULT_POS = {'START': 0.0, 'A': 0.25, 'B': 0.5, 'C': 0.75, 'GOAL': 0.95}   # same as the page
# --calib-demo: where the markers REALLY are (fraction of the lap from START); the car "sees" them
# there, whatever the map says, so "Use learned positions" has something to fix.
TRUE_REL = {'START': 0.0, 'A': 0.31, 'B': 0.47, 'C': 0.66, 'GOAL': 0.86}
SEE_AHEAD = 0.03         # a marker is "in view" over this last bit of loop before the car reaches it
NO_CAMERA = (b'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 640 400"><rect width="640" height="400"'
             b' fill="#000"/><text x="320" y="200" fill="#aaa" font-family="sans-serif" font-size="26"'
             b' text-anchor="middle">Test mode: no camera</text></svg>')


class Sim:
    BASE = {'laps_target': 3, 'wait_for_start': True, 'cooldown_s': 3.0, 'min_area_frac': 0.007,
            'confirm_frames': 1, 'use_a': True, 'use_b': True, 'use_c': True, 'strict_order': True,
            'motors_off': False, 'auto_place': True,
            'curve_bias': -0.5, 'lost_bias': -1.0, 'entry_detect': True, 'entry_bend': -0.06, 'correction_limit': 0.4, 'correction_right': 0.25,
            'blue_target_x': 0.8, 'blue_min_x': 0.35, 'blue_s_min': 90, 'blue_v_min': 110, 'roi_top': 0.62,
            'record_lane': False}   # race.yaml

    def __init__(self, store, settings, lap_s, park_s, laps, calib_demo=False, manual=False):
        self.store, self.settings, self.lap_s, self.park_s, self.laps = store, settings, lap_s, park_s, laps
        self.calib_demo = calib_demo
        self.manual = manual          # no simulated driving: markers only from the test page's buttons
        self.calib = RingCalibrator()
        self.base = dict(self.BASE, laps_target=laps, min_lap_s=min(3.0, lap_s / 2))
        self.lock = threading.Lock()
        self.status = {}
        self.log = []
        self.last_seen = {}
        self.visible_prev = set()
        self._reset(time.time())

    def _reset(self, now):
        cfg = self.effective()
        self.tracker = LapTracker(cfg['laps_target'], cfg['cooldown_s'], cfg['min_lap_s'])
        self.cycle_t0 = now
        self.drive_t0 = None
        self.finished_t = None
        self.car = None

    def effective(self):
        return dict(self.base, **self.settings.get()['values'])

    def apply_settings(self):
        """Same rules as lap_manager_node.on_settings."""
        cfg, t = self.effective(), self.tracker
        t.laps_target, t.cooldown_s, t.min_lap_s = cfg['laps_target'], cfg['cooldown_s'], cfg['min_lap_s']
        t.sequence = [c for c in 'ABC' if cfg[f'use_{c.lower()}']]
        t.strict = cfg['strict_order']
        if t.started and not t.done and len(t.laps) >= t.laps_target:
            t.done, t.current = True, None

    def positions(self):
        p = self.store.get()['positions']
        return p if p else DEFAULT_POS

    def step(self):
        now = time.time()
        pos = self.positions()
        visible = set()
        self.apply_settings()
        cfg = self.effective()
        # wait_for_start off: the car would drive at once (here: no parking time before the race)
        park = self.park_s if cfg['wait_for_start'] else 0.0
        if not self.manual and now - self.cycle_t0 >= park and self.finished_t is None:
            if self.drive_t0 is None:
                self.drive_t0 = now
                self.car = pos['START'] - 0.12          # roll up to Start from a bit behind it
            self.car += (now - self.last_step) / self.lap_s
            for lbl in LABELS:
                spot = (pos['START'] + TRUE_REL[lbl]) % 1.0 if self.calib_demo else pos[lbl]
                ahead = (spot - self.car) % 1.0
                if ahead <= SEE_AHEAD:
                    visible.add(lbl)
                    self.tracker.on_marker(lbl, now)
            if self.tracker.done:
                self.finished_t = now
        if self.finished_t and now - self.finished_t > self.park_s and not self.manual:
            self._reset(now)
        self.last_step = now

        for lbl in visible - self.visible_prev:
            self.calib.on_marker(lbl, now)       # like the detector's one confirmed sighting per pass
            self.log.append({'t': now, 'label': lbl})
            self.log = self.log[-50:]
        for lbl in visible:
            self.last_seen[lbl] = now
        self.visible_prev = visible
        race = dict(self.tracker.status(now), age_s=0.0,
                    settings={k: cfg[k] for k in ('laps_target', 'cooldown_s', 'min_lap_s', 'wait_for_start',
                                                  'use_a', 'use_b', 'use_c', 'strict_order', 'motors_off')},
                    motors_off=cfg['motors_off'], stopped=self.finished_t is not None)
        with self.lock:
            self.status = {
                'now': now, 'camera_ok': False, 'fps': 0.0, 'labels': LABELS,
                'visible': sorted(visible), 'last_seen': self.last_seen,
                'log': self.log[-15:][::-1], 'race': race, 'layout_version': self.store.version,
                'settings_version': self.settings.version,
                'applied': {'lap_manager': race['settings'],
                            'detector': race_settings.for_node(cfg, 'detector'),
                            'lane': race_settings.for_node(cfg, 'lane'),
                            'gui': race_settings.for_node(cfg, 'gui')},
                'lane_view_ok': False,
                'manual': self.manual,
                'ring': self.calib.status(now),
            }

    def run(self):
        self.last_step = time.time()
        while True:
            self.step()
            time.sleep(0.05)


def make_handler(sim, html_path):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, ctype, body):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ('/', '/index.html'):
                with open(html_path, 'rb') as f:          # re-read so page edits show on reload
                    self._send(200, 'text/html; charset=utf-8', f.read())
            elif self.path.startswith('/status.json'):
                with sim.lock:
                    body = json.dumps(sim.status).encode()
                self._send(200, 'application/json', body)
            elif self.path.startswith('/layout'):
                self._send(200, 'application/json', json.dumps(sim.store.get()).encode())
            elif self.path.split('?')[0] in ('/tests', '/tests.html'):
                with open(os.path.join(os.path.dirname(html_path), 'tests.html'), 'rb') as f:
                    self._send(200, 'text/html; charset=utf-8', f.read())
            elif self.path.startswith('/settings'):
                self._send(200, 'application/json', json.dumps(race_settings.handle_get(sim.settings)).encode())
            elif self.path.startswith(('/stream.mjpg', '/lane.mjpg')):
                self._send(200, 'image/svg+xml', NO_CAMERA)
            else:
                self._send(404, 'text/plain', b'not found')

        def do_POST(self):
            if self.path == '/race/marker':
                n = int(self.headers.get('Content-Length') or 0)
                lbl = str(json.loads(self.rfile.read(n) or b'{}').get('label', '')).upper()
                if lbl not in LABELS:
                    return self._send(400, 'application/json', b'{"error": "unknown marker"}')
                with sim.lock:
                    now = time.time()
                    sim.tracker.on_marker(lbl, now)
                    sim.calib.on_marker(lbl, now)
                    sim.log = (sim.log + [{'t': now, 'label': lbl}])[-50:]
                    sim.last_seen[lbl] = now
                return self._send(200, 'application/json', b'{"ok": true}')
            if self.path in ('/race/new', '/race/stop'):
                with sim.lock:
                    now = time.time()
                    if self.path == '/race/new':
                        sim._reset(now)
                    else:
                        sim.tracker.done, sim.tracker.current = True, None
                        sim.finished_t = now
                return self._send(200, 'application/json', b'{"ok": true}')
            if self.path.startswith('/calib/'):
                with sim.lock:
                    race = sim.status.get('race')
                code, reply = handle_calib(sim.calib, sim.store, self.path, LABELS, race)
                return self._send(code, 'application/json', json.dumps(reply).encode())
            if not self.path.startswith(('/layout', '/settings')):
                return self._send(404, 'text/plain', b'not found')
            n = int(self.headers.get('Content-Length') or 0)
            if not 0 < n <= 10000:
                return self._send(400, 'application/json', b'{"error": "empty or too large"}')
            if self.path.startswith('/settings'):
                code, reply, _ = race_settings.handle_post(sim.settings, self.rfile.read(n))
                return self._send(code, 'application/json', json.dumps(reply).encode())
            with sim.lock:
                race = sim.status.get('race')
            code, reply = handle_post(sim.store, self.rfile.read(n), LABELS, race)
            self._send(code, 'application/json', json.dumps(reply).encode())
    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--lap', type=float, default=10.0, help='simulated lap time in seconds')
    ap.add_argument('--park', type=float, default=20.0, help='seconds parked before and after each race')
    ap.add_argument('--manual', action='store_true',
                    help='no simulated driving: markers only from the Pre-arranged tests page buttons')
    ap.add_argument('--calib-demo', action='store_true',
                    help='markers are really at other spots than the map shows (try "Use learned positions")')
    ap.add_argument('--laps', type=int, default=3)
    ap.add_argument('--layout', default=os.path.join(HERE, 'gui_test_layout.json'),
                    help='where the test saves marker positions (not the car\'s file)')
    ap.add_argument('--settings', default=os.path.join(HERE, 'gui_test_settings.json'),
                    help='where the test saves race settings (not the car file)')
    a = ap.parse_args()
    sim = Sim(LayoutStore(a.layout), race_settings.SettingsStore(a.settings), a.lap, a.park, a.laps, a.calib_demo, a.manual)
    threading.Thread(target=sim.run, daemon=True).start()
    html = os.path.join(PKG, 'web', 'index.html')
    server = ThreadingHTTPServer(('127.0.0.1', a.port), make_handler(sim, html))
    print(f'GUI test server: open http://localhost:{a.port}  (Ctrl+C to stop)', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
