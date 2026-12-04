"""Browser GUI: live camera with marker boxes, track map with checkpoint progress, lap table.

Open http://<car>:8080 (e.g. http://ucsdrobocar-148-08.local:8080) from a laptop or phone on
the same network. Works on its own (identify mode: shows what the camera sees) and, when
lap_manager_node is running, also shows laps, times, flags and the best valid lap.
Uses only the Python standard library for the web server (no extra installs).
"""
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# Camera frames are ~3 MB: best-effort QoS drops ~90% of them (lost DDS fragments). Use reliable.
CAMERA_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from race_checkpoints_pkg.aruco_util import COLORS, draw_markers, make_aruco, pretty  # noqa: F401
from race_checkpoints_pkg import race_settings
from race_checkpoints_pkg.track_layout import LayoutStore, handle_post
from race_checkpoints_pkg.track_calib import RingCalibrator, apply_learned, handle_calib

LATCHED_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)

class Shared:
    def __init__(self):
        self.lock = threading.Condition()
        self.jpeg = None
        self.seq = 0
        self.lane_jpeg = None   # lane_detection_node's debug view (already JPEG)
        self.lane_seq = 0
        self.lane_t = 0.0
        self.status = {}
        self.layout = None      # LayoutStore, set by the node
        self.settings = None    # race_settings.SettingsStore, set by the node
        self.publish_settings = None   # callable: push the saved settings to the car's nodes
        self.calib = None       # track_calib.RingCalibrator, set by the node
        self.send_command = None   # callable(str): 'new_race' / 'stop' to lap_manager_node
        self.simulate_marker = None   # callable(label): publish on /race/checkpoint (test page)


class RaceGui(Node):
    def __init__(self, shared):
        super().__init__('race_gui_node')
        self.declare_parameters('', [
            ('image_topic', '/camera/color/image_raw'),
            ('aruco_dict', 'DICT_4X4_50'),
            ('marker_ids', [0, 1, 2, 3, 4]),
            ('marker_labels', ['START', 'A', 'B', 'C', 'GOAL']),
            ('port', 8080),
            ('fps', 10.0),
            ('width', 640),
            ('jpeg_quality', 70),
            ('layout_file', '/home/projects/race_config/track_layout.json'),
            ('settings_file', '/home/projects/race_config/race_settings.json'),
            ('calib_file', '/home/projects/race_config/ring_calib.json'),
            ('auto_place', True),       # move the map's markers to the learned spots after every circle
            # True: own camera subscription + ArUco (identify/demo). race.launch: False, the picture and
            # the markers in view come from checkpoint_detector_node (/race/view, /race/visible)
            ('own_camera', True),
        ])
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.labels = dict(zip([int(i) for i in gp('marker_ids')], [str(s).upper() for s in gp('marker_labels')]))
        self.period = 1.0 / float(gp('fps'))
        self.width = int(gp('width'))
        self.quality = int(gp('jpeg_quality'))
        self.port = int(gp('port'))
        self.detect = make_aruco(gp('aruco_dict'))
        self.bridge = CvBridge()
        self.shared = shared
        shared.layout = LayoutStore(gp('layout_file'))
        if shared.layout.load_error:
            self.get_logger().warn(shared.layout.load_error + ' (using the default marker positions)')
        self.last_proc = 0.0
        self.frames = 0
        self.fps_t0, self.fps_n, self.fps = time.monotonic(), 0, 0.0
        self.last_frame = 0.0
        self.visible_prev = set()
        self.last_seen = {}            # label -> wall time
        self.log = []                  # [{'t': wall, 'label'}]
        self.race = None
        self.race_t = 0.0
        if bool(gp('own_camera')):
            self.create_subscription(Image, gp('image_topic'), self.on_image, CAMERA_QOS)
        else:
            self.create_subscription(CompressedImage, '/race/view/compressed', self.on_view, 1)
            self.create_subscription(String, '/race/visible', self.on_visible, 10)
        self.create_subscription(String, '/race/status', self.on_race, 10)
        self.create_subscription(String, '/race/command', self.on_command, 10)
        # Ring calibration: learns marker spots + the car position from the detector's confirmed sightings
        shared.calib = RingCalibrator(gp('calib_file'))
        if shared.calib.load_error:
            self.get_logger().warn(shared.calib.load_error + ' (starting calibration from scratch)')
        self.auto_place = bool(gp('auto_place'))
        self.create_subscription(String, '/race/checkpoint', self.on_checkpoint, 10)

        # Race settings: saved from the browser, pushed live to lap_manager_node / checkpoint_detector_node
        shared.settings = race_settings.SettingsStore(gp('settings_file'))
        if shared.settings.load_error:
            self.get_logger().warn(shared.settings.load_error + ' (using race.yaml values)')
        self.settings_pub = self.create_publisher(String, race_settings.SETTINGS_TOPIC, LATCHED_QOS)
        shared.publish_settings = self.publish_settings
        self.cmd_pub = self.create_publisher(String, '/race/command', 10)
        shared.send_command = lambda cmd: self.cmd_pub.publish(String(data=cmd))
        # test page "Simulate" buttons: a marker sighting as if the detector had seen it
        self.sim_pub = self.create_publisher(String, '/race/checkpoint', 10)
        shared.simulate_marker = lambda lbl: self.sim_pub.publish(String(data=lbl))
        self.detector_settings = None
        self.lane_settings = None
        self.create_subscription(String, race_settings.DETECTOR_ECHO_TOPIC, self.on_detector_settings, LATCHED_QOS)
        self.create_subscription(String, race_settings.LANE_ECHO_TOPIC, self.on_lane_settings, LATCHED_QOS)
        self.create_subscription(CompressedImage, '/lane/debug_image/compressed', self.on_lane_image, 1)
        self.publish_settings()
        self.create_timer(0.25, self.update_status)

    def publish_settings(self):
        # rclpy publishers are thread-safe, so the HTTP thread may call this after a save.
        self.settings_pub.publish(String(data=race_settings.message(self.shared.settings.get())))

    def on_lane_settings(self, msg):
        try:
            self.lane_settings = json.loads(msg.data)
        except ValueError:
            pass

    def on_lane_image(self, msg):
        with self.shared.lock:
            self.shared.lane_jpeg = bytes(msg.data)
            self.shared.lane_seq += 1
            self.shared.lane_t = time.time()
            self.shared.lock.notify_all()

    def on_detector_settings(self, msg):
        try:
            self.detector_settings = json.loads(msg.data)
        except ValueError:
            pass

    def auto_place_now(self):
        """GUI setting 'Move map markers automatically' (saved value), else the auto_place parameter."""
        return bool(self.shared.settings.get()['values'].get('auto_place', self.auto_place))

    def on_checkpoint(self, msg):
        calib = self.shared.calib
        before = calib.version
        calib.on_marker(msg.data, time.time())
        if self.auto_place_now() and calib.version != before:    # a circle was just timed
            labels = [self.labels[k] for k in sorted(self.labels)]
            code, reply = apply_learned(calib, self.shared.layout, labels)
            if code == 200 and reply.get('moved'):
                self.get_logger().info(f"Markers placed on the map from driving: {', '.join(reply['moved'])}")
            elif code != 200:
                self.get_logger().warn(f"Auto-place skipped: {reply.get('error')}")

    def on_race(self, msg):
        try:
            self.race = json.loads(msg.data)
            self.race_t = time.time()
        except ValueError:
            pass

    def on_image(self, msg):
        now = time.monotonic()
        if now - self.last_proc < self.period:
            return
        self.last_proc = now
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w = frame.shape[:2]
        if w > self.width:
            frame = cv2.resize(frame, (self.width, int(h * self.width / w)))
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids = self.detect(gray)
        self.note_visible(draw_markers(frame, corners, ids, self.labels))
        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if ok:
            self.new_frame(buf.tobytes())

    def on_command(self, msg):       # New race (GUI / tests page): start the Detections list afresh
        if msg.data.strip() == 'new_race':
            self.log, self.last_seen, self.visible_prev = [], {}, set()

    def on_view(self, msg):          # race: the detector's picture (already JPEG, markers drawn)
        self.new_frame(bytes(msg.data))

    def on_visible(self, msg):       # race: labels the detector has in view
        try:
            self.note_visible(set(json.loads(msg.data)))
        except (ValueError, TypeError):
            pass

    def note_visible(self, visible):
        wall = time.time()
        for lbl in visible - self.visible_prev:
            self.log.append({'t': wall, 'label': lbl})
            self.log = self.log[-50:]
        for lbl in visible:
            self.last_seen[lbl] = wall
        self.visible_prev = visible

    def new_frame(self, jpg):
        with self.shared.lock:
            self.shared.jpeg = jpg
            self.shared.seq += 1
            self.shared.lock.notify_all()
        now = time.monotonic()
        self.last_frame = now
        self.fps_n += 1
        if now - self.fps_t0 >= 2.0:
            self.fps = self.fps_n / (now - self.fps_t0)
            self.fps_t0, self.fps_n = now, 0

    def update_status(self):
        now = time.time()
        race = dict(self.race, age_s=round(now - self.race_t, 2)) if self.race and now - self.race_t < 3.0 else None
        with self.shared.lock:
            self.shared.status = {
                'now': now,
                'camera_ok': self.shared.jpeg is not None and self.fps > 0.5 and time.monotonic() - self.last_frame < 3.0,
                'fps': round(self.fps, 1) if time.monotonic() - self.last_frame < 3.0 else 0.0,
                'labels': [self.labels[k] for k in sorted(self.labels)],
                'visible': sorted(self.visible_prev),
                'last_seen': self.last_seen,
                'log': self.log[-15:][::-1],
                'race': race,
                'layout_version': self.shared.layout.version,
                'settings_version': self.shared.settings.version,
                # what the car's nodes are actually using right now (None = node not running)
                'applied': {'lap_manager': race.get('settings') if race else None,
                            'detector': self.detector_settings, 'lane': self.lane_settings,
                            'gui': {'auto_place': self.auto_place_now()}},
                'lane_view_ok': now - self.shared.lane_t < 3.0,
                'ring': self.shared.calib.status(now),
            }


def make_handler(shared, html, web_dir):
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
                self._send(200, 'text/html; charset=utf-8', html)
            elif self.path.split('?')[0] in ('/tests', '/tests.html'):
                with open(os.path.join(web_dir, 'tests.html'), 'rb') as f:   # pre-arranged tests page
                    self._send(200, 'text/html; charset=utf-8', f.read())
            elif self.path.startswith('/status.json'):
                with shared.lock:
                    body = json.dumps(shared.status).encode()
                self._send(200, 'application/json', body)
            elif self.path.startswith('/layout'):
                self._send(200, 'application/json', json.dumps(shared.layout.get()).encode())
            elif self.path.startswith('/settings'):
                self._send(200, 'application/json', json.dumps(race_settings.handle_get(shared.settings)).encode())
            elif self.path.startswith('/stream.mjpg'):
                self._stream('seq', 'jpeg')
            elif self.path.startswith('/lane.mjpg'):
                self._stream('lane_seq', 'lane_jpeg')
            else:
                self._send(404, 'text/plain', b'not found')

        def _stream(self, seq_attr, jpeg_attr):
            """MJPEG stream of shared.<jpeg_attr>, a new frame whenever shared.<seq_attr> changes."""
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            seq, jpg = -1, None
            try:
                while True:
                    with shared.lock:
                        fresh = shared.lock.wait_for(lambda: getattr(shared, seq_attr) != seq, timeout=5.0)
                        if fresh:
                            seq = getattr(shared, seq_attr)          # seen, even if there is no image yet:
                            new = getattr(shared, jpeg_attr)         # otherwise wait_for returns at once and
                            jpg = new if new is not None else jpg    # the loop spins at 100 % CPU
                    if jpg is None:
                        continue                                 # nothing to show yet: wait again
                    # a new frame, or the last one again every 5 s without camera images: that write also
                    # notices a closed browser tab, so the thread ends instead of waiting forever
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                     + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def do_POST(self):
            if self.path.split('?')[0] == '/race/marker':
                n = int(self.headers.get('Content-Length') or 0)
                try:
                    lbl = str(json.loads(self.rfile.read(min(n, 1000)) or b'{}').get('label', '')).upper()
                except ValueError:
                    lbl = ''
                with shared.lock:
                    labels = shared.status.get('labels', [])
                if lbl not in labels:
                    return self._send(400, 'application/json', json.dumps({'error': f'unknown marker {lbl!r}'}).encode())
                shared.simulate_marker(lbl)
                return self._send(200, 'application/json', json.dumps({'ok': True, 'label': lbl}).encode())
            if self.path.startswith('/race/'):
                cmd = {'/race/new': 'new_race', '/race/stop': 'stop'}.get(self.path.split('?')[0])
                if cmd is None:
                    return self._send(404, 'text/plain', b'not found')
                with shared.lock:
                    running = shared.status.get('race') is not None
                if not running:
                    return self._send(409, 'application/json', b'{"error": "The lap timer is not running."}')
                shared.send_command(cmd)
                return self._send(200, 'application/json', json.dumps({'ok': True, 'command': cmd}).encode())
            if self.path.startswith('/calib/'):
                with shared.lock:
                    labels, race = shared.status.get('labels', []), shared.status.get('race')
                code, reply = handle_calib(shared.calib, shared.layout, self.path, labels, race)
                return self._send(code, 'application/json', json.dumps(reply).encode())
            if not self.path.startswith(('/layout', '/settings')):
                return self._send(404, 'text/plain', b'not found')
            n = int(self.headers.get('Content-Length') or 0)
            if not 0 < n <= 10000:
                return self._send(400, 'application/json', b'{"error": "empty or too large"}')
            if self.path.startswith('/settings'):
                code, reply, changed = race_settings.handle_post(shared.settings, self.rfile.read(n))
                if changed:
                    shared.publish_settings()
                return self._send(code, 'application/json', json.dumps(reply).encode())
            with shared.lock:
                labels, race = shared.status.get('labels', []), shared.status.get('race')
            code, reply = handle_post(shared.layout, self.rfile.read(n), labels, race)
            self._send(code, 'application/json', json.dumps(reply).encode())
    return Handler


def main(args=None):
    rclpy.init(args=args)
    shared = Shared()
    node = RaceGui(shared)
    web_dir = os.path.join(get_package_share_directory('race_checkpoints_pkg'), 'web')
    html_path = os.path.join(web_dir, 'index.html')
    with open(html_path, 'rb') as f:
        html = f.read()
    server = ThreadingHTTPServer(('0.0.0.0', node.port), make_handler(shared, html, web_dir))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'GUI running: open http://ucsdrobocar-148-08.local:{node.port} '
                           f'(or http://<car IP>:{node.port})')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            server.shutdown()
            node.destroy_node()
            rclpy.try_shutdown()
        except (KeyboardInterrupt, Exception):
            pass


if __name__ == '__main__':
    main()
