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
from rclpy.qos import QoSProfile, ReliabilityPolicy

# Camera frames are ~3 MB: best-effort QoS drops ~90% of them (lost DDS fragments). Use reliable.
CAMERA_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
from sensor_msgs.msg import Image
from std_msgs.msg import String

from race_checkpoints_pkg.aruco_util import make_aruco

COLORS = {'START': (80, 200, 255), 'A': (255, 170, 60), 'B': (120, 220, 120),
          'C': (230, 120, 230), 'GOAL': (80, 80, 255)}


def pretty(label):
    return label.title() if len(label) > 1 else label


class Shared:
    def __init__(self):
        self.lock = threading.Condition()
        self.jpeg = None
        self.seq = 0
        self.status = {}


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
        self.last_proc = 0.0
        self.frames = 0
        self.fps_t0, self.fps_n, self.fps = time.monotonic(), 0, 0.0
        self.visible_prev = set()
        self.last_seen = {}            # label -> wall time
        self.log = []                  # [{'t': wall, 'label'}]
        self.race = None
        self.race_t = 0.0
        self.create_subscription(Image, gp('image_topic'), self.on_image, CAMERA_QOS)
        self.create_subscription(String, '/race/status', self.on_race, 10)
        self.create_timer(0.25, self.update_status)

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
        visible = set()
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                lbl = self.labels.get(int(i))
                pts = c.reshape(-1, 2).astype(int)
                color = COLORS.get(lbl, (160, 160, 160))
                cv2.polylines(frame, [pts], True, color, 3)
                x, y = pts[:, 0].min(), pts[:, 1].min()
                text = pretty(lbl) if lbl else f'id {int(i)}?'
                cv2.putText(frame, text, (int(x), max(int(y) - 8, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 5)
                cv2.putText(frame, text, (int(x), max(int(y) - 8, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, color, 2)
                if lbl:
                    visible.add(lbl)
        wall = time.time()
        for lbl in visible - self.visible_prev:
            self.log.append({'t': wall, 'label': lbl})
            self.log = self.log[-50:]
        for lbl in visible:
            self.last_seen[lbl] = wall
        self.visible_prev = visible

        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if ok:
            with self.shared.lock:
                self.shared.jpeg = buf.tobytes()
                self.shared.seq += 1
                self.shared.lock.notify_all()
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
                'camera_ok': self.shared.jpeg is not None and self.fps > 0.5,
                'fps': round(self.fps, 1),
                'labels': [self.labels[k] for k in sorted(self.labels)],
                'visible': sorted(self.visible_prev),
                'last_seen': self.last_seen,
                'log': self.log[-15:][::-1],
                'race': race,
            }


def make_handler(shared, html):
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
            elif self.path.startswith('/status.json'):
                with shared.lock:
                    body = json.dumps(shared.status).encode()
                self._send(200, 'application/json', body)
            elif self.path.startswith('/stream.mjpg'):
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                seq = -1
                try:
                    while True:
                        with shared.lock:
                            shared.lock.wait_for(lambda: shared.seq != seq, timeout=5.0)
                            if shared.seq == seq:
                                continue
                            seq, jpg = shared.seq, shared.jpeg
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
            else:
                self._send(404, 'text/plain', b'not found')
    return Handler


def main(args=None):
    rclpy.init(args=args)
    shared = Shared()
    node = RaceGui(shared)
    html_path = os.path.join(get_package_share_directory('race_checkpoints_pkg'), 'web', 'index.html')
    with open(html_path, 'rb') as f:
        html = f.read()
    server = ThreadingHTTPServer(('0.0.0.0', node.port), make_handler(shared, html))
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
