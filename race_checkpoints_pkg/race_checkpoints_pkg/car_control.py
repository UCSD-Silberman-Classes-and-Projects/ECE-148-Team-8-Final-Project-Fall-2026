"""Car control + race monitor website: one page to start/stop the car and watch the race.

Open http://<car>:8000 (e.g. http://ucsdrobocar-148-08.local:8000) from any laptop or phone on the
same network as the car. It serves the race monitor page (web/index.html) with a Car panel:

  Start car       camera + VESC (all_nodes.launch.py), then the race (race.launch.py). The lap
                  manager holds the car until it sees START (or Motors off is set in the race GUI).
  Stop car        race part only: lane following off, zero throttle; camera and VESC keep running.
  Stop everything also stops the camera and VESC.

Runs inside the ROS container and should stay running (start it once after the car boots:
scripts/start_car_control.sh). Everything that is not /car/... (status, settings, camera streams,
race and marker commands) is passed through to the race GUI (race_gui_node, port 8080) while the
race is running, so the one address works whether or not the race is up. Uses only the Python
standard library. It also sees launches started
from a terminal, so the page shows the real state either way.
"""
import json
import os
import signal
import subprocess
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from race_checkpoints_pkg import race_settings

PORT = int(os.environ.get('CAR_CONTROL_PORT', '8000'))
PROJECTS = os.environ.get('CAR_PROJECTS', '/home/projects')
DOMAIN = os.environ.get('CAR_ROS_DOMAIN_ID', '8')     # the container's own ROS_DOMAIN_ID (T08) is not a number
RACE_GUI = 'http://127.0.0.1:8080'
GUI = RACE_GUI + '/status.json'
ENV = (f'export ROS_DOMAIN_ID={DOMAIN}; source /opt/ros/$ROS_DISTRO/setup.bash; '
       f'for f in $(find {PROJECTS} -name setup.bash -path "*install*" -not -path "*/ros2_ws/*"); do source "$f"; done; '
       f'source {PROJECTS}/ros2_ws/install/setup.bash; ')
# pgrep patterns ([x] so the pattern does not match the pgrep/bash line itself)
BASE = '[r]os2 launch ucsd_robocar_nav2_pkg all_nodes'
RACE = '[r]os2 launch race_checkpoints_pkg race'
IDENTIFY = '[r]os2 launch race_checkpoints_pkg identify'
SETTINGS_FILE = '/home/projects/race_config/race_settings.json'   # same file the race GUI uses
BATTERY_FILE = '/tmp/vesc_battery.json'   # written every 2 s by our patched vesc_twist_node (car_patches/)
BATTERY_EMPTY_V, BATTERY_FULL_V = 14.8, 16.8   # 0 % and 100 % (the team's choice)
BATTERY_STALE_S = 10.0
SETTINGS_LOCK = threading.Lock()   # offline saves one at a time
BASE_WARMUP_S = 15.0      # camera + VESC need this long before the race nodes start (as in start_race.sh)


def pids(pattern):
    """PIDs matching `pattern`, never this server itself (it runs from race_checkpoints_pkg/lib too)."""
    out = subprocess.run(['pgrep', '-f', pattern], stdout=subprocess.PIPE, text=True).stdout
    return [int(p) for p in out.split() if int(p) not in (os.getpid(), os.getppid())]


def running(pattern):
    return bool(pids(pattern))


def pkill(sig, pattern):
    for pid in pids(pattern):
        try:
            os.kill(pid, getattr(signal, f'SIG{sig}'))
        except ProcessLookupError:
            pass


def wait_gone(pattern, seconds):
    for _ in range(int(seconds * 2)):
        if not running(pattern):
            return True
        time.sleep(0.5)
    return not running(pattern)


def launch(cmd, log_name):
    """Start `cmd` detached (own session, survives this server) with its output in PROJECTS/log_name."""
    log = open(os.path.join(PROJECTS, log_name), 'w')
    subprocess.Popen(['bash', '-c', ENV + 'exec ' + cmd], stdout=log, stderr=subprocess.STDOUT,
                     stdin=subprocess.DEVNULL, start_new_session=True)
    log.close()


def zero_throttle():
    subprocess.run(['bash', '-c', ENV + 'timeout 6 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"'],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


class Controller:
    def __init__(self):
        self.lock = threading.Lock()
        self.busy = None           # what is being done right now (shown on the page)
        self.base_started = 0.0
        self.cancel = False        # set by a stop: a start in progress gives up before launching the race
        self.log = []              # [(wall time, text)]

    def note(self, text):
        self.log = (self.log + [(time.time(), text)])[-12:]

    def run(self, name, fn):
        """Run one action in the background; refuses while another one is running."""
        with self.lock:
            if self.busy:
                return False
            self.busy = name
        def work():
            try:
                fn()
            except Exception as e:   # noqa: BLE001 - shown on the page
                self.note(f'{name} failed: {e}')
            finally:
                self.busy = None
        threading.Thread(target=work, daemon=True).start()
        return True

    # ---------------------------------------------------------------- actions
    def start(self):
        self.cancel = False
        if running(IDENTIFY):
            self.note('Stopping the identify launch first')
            pkill('TERM', IDENTIFY)
            wait_gone(IDENTIFY, 10)
        if not running(BASE):
            pkill('KILL', '[m]ulti_cam/cams')       # a camera process left over from an earlier run holds the OAK-D
            self.note('Starting camera + VESC')
            launch('ros2 launch ucsd_robocar_nav2_pkg all_nodes.launch.py', 'all_nodes.log')
            self.base_started = time.time()
        while time.time() - self.base_started < BASE_WARMUP_S and not self.cancel:
            self.busy = f'Waiting {BASE_WARMUP_S - (time.time() - self.base_started):.0f} s for the camera and VESC'
            time.sleep(0.5)
        if self.cancel:
            self.note('Start cancelled by a stop')
            return
        if running(RACE):
            self.note('Race was already running')
            return
        self.note('Starting the race (lane following, markers, lap timer, race GUI)')
        launch('ros2 launch race_checkpoints_pkg race.launch.py', 'race.log')
        self.busy = 'Starting the race GUI'
        for _ in range(40):
            if race_status() is not None:
                break
            time.sleep(0.5)
        self.note('Race running: the car drives once it sees START' if race_status() is not None
                  else 'Race started, but its GUI is not answering yet (see race.log)')

    def stop_race(self):
        pkill('TERM', '[l]ane_guidance_node')     # nothing steers or drives from lane following any more
        zero_throttle()
        pkill('TERM', RACE)
        if not wait_gone('[r]ace_checkpoints_pkg/lib', 15):
            pkill('KILL', '[r]ace_checkpoints_pkg/lib')
        zero_throttle()
        self.note('Race stopped, zero throttle sent (camera + VESC still on)')

    def stop_all(self):
        self.stop_race()
        pkill('TERM', BASE)
        if not wait_gone('[v]esc_twist_node|[m]ulti_cam/cams', 15):
            pkill('KILL', '[v]esc_twist_node')
            pkill('KILL', '[m]ulti_cam/cams')
        self.base_started = 0.0
        self.note('Everything stopped (camera + VESC off)')

    def state(self):
        rs = race_status()
        race = (rs or {}).get('race') or {}
        return {
            'base': running(BASE), 'race': running(RACE), 'identify': running(IDENTIFY), 'busy': self.busy,
            'gui': rs is not None, 'race_state': race.get('state'), 'laps_done': race.get('laps_done'),
            'laps_target': race.get('laps_target'), 'motors_off': race.get('motors_off'),
            'camera_ok': (rs or {}).get('camera_ok'), 'fps': (rs or {}).get('fps'),
            'battery': battery(),
            'log': [{'t': t, 'text': x} for t, x in self.log[::-1]],
        }


def battery_percent(volts):
    """0 % at BATTERY_EMPTY_V, 100 % at BATTERY_FULL_V, linear, clamped."""
    frac = (volts - BATTERY_EMPTY_V) / (BATTERY_FULL_V - BATTERY_EMPTY_V)
    return round(100 * min(1.0, max(0.0, frac)))


def battery():
    """Latest VESC input voltage (written by the patched vesc_twist_node), or None if missing or old."""
    try:
        with open(BATTERY_FILE) as f:
            b = json.load(f)
        if time.time() - float(b['t']) > BATTERY_STALE_S:
            return None
        return {'v': float(b['v']), 'pct': battery_percent(float(b['v']))}
    except (OSError, ValueError, KeyError, TypeError):
        return None


def race_status():
    try:
        return json.load(urllib.request.urlopen(GUI, timeout=1.0))
    except Exception:   # noqa: BLE001 - not running
        return None


def make_handler(ctl, web_dir):
    pages = {'/': 'index.html', '/index.html': 'index.html', '/tests': 'tests.html', '/tests.html': 'tests.html'}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, ctype, body):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            if self.path.startswith('/car/'):
                # the race GUI's own address (port 8080) shows the Car panel too and reads it from here
                self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            self.wfile.write(body)

        def _json(self, code, obj):
            self._send(code, 'application/json', json.dumps(obj).encode())

        def do_GET(self):
            path = self.path.split('?')[0]
            if path in pages:
                with open(os.path.join(web_dir, pages[path]), 'rb') as f:
                    return self._send(200, 'text/html; charset=utf-8', f.read())
            if path == '/car/status.json':
                return self._json(200, ctl.state())
            if path == '/control.html':           # old bookmark
                self.send_response(302)
                self.send_header('Location', '/')
                self.end_headers()
                return
            self.proxy('GET')

        def do_POST(self):
            actions = {'/car/start': ('Starting the car', ctl.start), '/car/stop': ('Stopping the car', ctl.stop_race),
                       '/car/stop_all': ('Stopping everything', ctl.stop_all)}
            path = self.path.split('?')[0]
            if path not in actions:
                return self.proxy('POST')
            name, fn = actions[path]
            if path != '/car/start' and ctl.busy and ctl.busy.startswith(('Starting', 'Waiting')):
                # a stop always wins over a start in progress: cancel the start and stop right away
                ctl.cancel = True
                threading.Thread(target=fn, daemon=True).start()
                return self._json(200, {'ok': True})
            if path != '/car/start':
                ctl.cancel = True
            if not ctl.run(name, fn):
                return self._json(409, {'error': f'Busy: {ctl.busy}'})
            self._json(200, {'ok': True})

        def settings_offline(self, method, body):
            """Race not running: read/save the saved settings file directly, so they can be checked and changed
            before Start car (the race loads the file when it starts)."""
            store = race_settings.SettingsStore(SETTINGS_FILE)
            if method == 'GET':
                return self._json(200, dict(race_settings.handle_get(store), offline=True, defaults=yaml_defaults()))
            with SETTINGS_LOCK:
                code, reply, _ = race_settings.handle_post(store, body or b'')
            return self._json(code, dict(reply, offline=True))

        def proxy(self, method):
            """Pass the request on to the race GUI; streams (camera MJPEG) are copied as they arrive."""
            body = None
            if method == 'POST':
                body = self.rfile.read(int(self.headers.get('Content-Length') or 0))
            headers = {'Content-Type': self.headers.get('Content-Type', 'application/json')} if body is not None else {}
            req = urllib.request.Request(RACE_GUI + self.path, data=body, method=method, headers=headers)
            try:
                resp = urllib.request.urlopen(req, timeout=5)
                code = resp.status
            except urllib.error.HTTPError as e:
                resp, code = e, e.code
            except OSError:
                if self.path.split('?')[0] == '/settings':
                    return self.settings_offline(method, body)
                return self._json(503, {'error': 'The race is not running (press Start car)'})
            try:
                ctype = resp.headers.get('Content-Type', 'application/octet-stream')
                if not ctype.startswith('multipart/'):
                    return self._send(code, ctype, resp.read())
                self.send_response(code)
                self.send_header('Content-Type', ctype)
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                while True:
                    chunk = resp.read1(65536)
                    if not chunk:
                        break
                    self.wfile.write(chunk)
            except OSError:          # browser closed the stream, or the race stopped
                pass
            finally:
                resp.close()
    return Handler


YAML_NODES = {'lap_manager': 'lap_manager_node', 'detector': 'checkpoint_detector_node',
              'lane': 'lane_detection_node', 'gui': 'race_gui_node'}
CODE_DEFAULTS = {'motors_off': False, 'auto_place': True}   # not in race.yaml: the nodes' own defaults


def yaml_defaults():
    """What the race starts with for each setting that was never saved: race.yaml (+ node defaults)."""
    out = dict(CODE_DEFAULTS)
    try:
        import yaml
        with open(os.path.join(os.path.dirname(find_web_dir()), 'config', 'race.yaml'), encoding='utf-8') as f:
            cfg = yaml.safe_load(f) or {}
    except Exception:   # noqa: BLE001 - defaults are only a display aid
        return out
    for sp in race_settings.SPEC:
        params = (cfg.get(YAML_NODES.get(sp['node'], ''), {}) or {}).get('ros__parameters', {}) or {}
        if sp['key'] in params:
            out[sp['key']] = params[sp['key']]
    checks = ((cfg.get('lap_manager_node') or {}).get('ros__parameters') or {}).get('checkpoints')
    if isinstance(checks, list):
        for c in 'abc':
            out['use_' + c] = c.upper() in checks
    return out


def find_web_dir():
    here = os.path.dirname(os.path.abspath(__file__))
    src = os.path.join(here, '..', 'web')                     # source tree
    if os.path.exists(os.path.join(src, 'index.html')):
        return src
    from ament_index_python.packages import get_package_share_directory   # installed package
    return os.path.join(get_package_share_directory('race_checkpoints_pkg'), 'web')


def main():
    ctl = Controller()
    server = ThreadingHTTPServer(('0.0.0.0', PORT), make_handler(ctl, find_web_dir()))
    server.daemon_threads = True
    print(f'Car control running: open http://ucsdrobocar-148-08.local:{PORT} (or http://<car IP>:{PORT})', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
