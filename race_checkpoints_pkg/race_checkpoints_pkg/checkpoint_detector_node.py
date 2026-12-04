"""Detects printed ArUco markers (Start/Finish, A, B, C) in the OAK-D image.

Publishes the label (std_msgs/String) on /race/checkpoint once per pass: a marker must be
seen in `confirm_frames` consecutive processed frames and be big enough (close enough),
and it is only re-armed after it has been out of view for `rearm_frames` frames.

Any other detector (e.g. a custom start/finish sign model) can publish 'START' / 'A' / ...
to /race/checkpoint too; the lap manager does not care where the labels come from.
Also publishes the race GUI's live view: /race/view/compressed (JPEG, markers drawn, only while someone
watches) and /race/visible (JSON list of the marker labels in view, any size). The GUI then needs no
camera subscription or ArUco detection of its own: one less copy of every 3 MB camera frame.
"""
import json
import os
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from race_checkpoints_pkg.race_settings import DETECTOR_ECHO_TOPIC, SETTINGS_TOPIC, for_node, parse_message

# Latched both ways: late joiners get the last saved settings, and the GUI sees what was applied.
LATCHED_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)

from race_checkpoints_pkg.aruco_util import draw_markers, make_aruco

# Camera frames are ~3 MB: best-effort QoS drops ~90% of them (lost DDS fragments). Use reliable.
CAMERA_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)

NODE_NAME = 'checkpoint_detector_node'


class CheckpointDetector(Node):
    def __init__(self):
        super().__init__(NODE_NAME)
        self.declare_parameters('', [
            ('image_topic', '/camera/color/image_raw'),
            ('aruco_dict', 'DICT_4X4_50'),
            ('marker_ids', [0, 1, 2, 3, 4]),
            ('marker_labels', ['START', 'A', 'B', 'C', 'GOAL']),
            ('process_hz', 10.0),
            ('process_width', 640),
            ('min_area_frac', 0.007),   # marker area / image area; raise to only trigger when close
            ('confirm_frames', 1),
            ('rearm_frames', 10),
            ('debug_image', True),
            ('debug_hz', 10.0),
            ('jpeg_quality', 70),
            ('trace_dir', '/home/projects/marker_trace'),   # '' = off; one CSV line per marker per frame
        ])
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.labels = dict(zip([int(i) for i in gp('marker_ids')], [str(s).upper() for s in gp('marker_labels')]))
        self.period = 1.0 / float(gp('process_hz'))
        self.width = int(gp('process_width'))
        self.min_area_frac = float(gp('min_area_frac'))
        self.confirm_frames = int(gp('confirm_frames'))
        self.base = {'min_area_frac': self.min_area_frac, 'confirm_frames': self.confirm_frames}  # race.yaml
        self.rearm_frames = int(gp('rearm_frames'))
        self.debug = bool(gp('debug_image'))
        self.debug_period = 1.0 / float(gp('debug_hz'))
        self.quality = int(gp('jpeg_quality'))
        self.trace = self.open_trace(str(gp('trace_dir')))

        self.detect = make_aruco(gp('aruco_dict'))
        self.bridge = CvBridge()
        self.seen_count = {lbl: 0 for lbl in self.labels.values()}
        self.absent_count = {lbl: self.rearm_frames for lbl in self.labels.values()}
        self.armed = {lbl: True for lbl in self.labels.values()}
        self.last_proc = 0.0
        self.last_debug = 0.0
        self.status_lines = ['waiting for race status...']
        self.race_state = None          # from /race/status; None = lap manager not heard from yet
        self.last_start_resend = 0.0
        self.ids_by_label = {v: k for k, v in self.labels.items()}
        self.unmapped_logged = {}
        self.small_logged = {}
        self.last_ids = {}

        self.pub = self.create_publisher(String, '/race/checkpoint', 10)
        self.view_pub = self.create_publisher(CompressedImage, '/race/view/compressed', 1)
        self.visible_pub = self.create_publisher(String, '/race/visible', 10)
        self.create_subscription(Image, gp('image_topic'), self.on_image, CAMERA_QOS)
        self.create_subscription(String, '/race/status', self.on_status, 10)
        self.create_subscription(String, '/race/command', self.on_command, 10)
        self.echo_pub = self.create_publisher(String, DETECTOR_ECHO_TOPIC, LATCHED_QOS)
        self.create_subscription(String, SETTINGS_TOPIC, self.on_settings, LATCHED_QOS)
        self.echo_settings()
        self.get_logger().info(f'Watching {gp("image_topic")} for markers {self.labels}')

    def open_trace(self, folder):
        """Marker trace: every sighting (also too small or unknown ids), to tune min_area_frac from a run."""
        if not folder:
            return None
        try:
            os.makedirs(folder, exist_ok=True)
            path = os.path.join(folder, time.strftime('trace_%Y%m%d_%H%M%S.csv'))
            f = open(path, 'w', buffering=1)
            f.write('t,id,label,area,x,y,counted\n')
            self.get_logger().info(f'Marker trace: {path}')
            return f
        except OSError as e:
            self.get_logger().warn(f'Marker trace off: {e}')
            return None

    def settings(self):
        return {'min_area_frac': self.min_area_frac, 'confirm_frames': self.confirm_frames}

    def echo_settings(self):
        self.echo_pub.publish(String(data=json.dumps(self.settings())))

    def on_command(self, msg):
        """New race: every marker can count again straight away (also one the car stopped next to)."""
        if msg.data.strip() == 'new_race':
            for lbl in self.armed:
                self.armed[lbl], self.seen_count[lbl], self.absent_count[lbl] = True, 0, self.rearm_frames
            self.race_state = 'waiting_for_start'
            self.get_logger().info('New race: all markers re-armed')

    def on_settings(self, msg):
        """Settings saved in the browser GUI: apply now (no restart needed)."""
        try:
            saved, _ = parse_message(msg.data)
        except (ValueError, AttributeError):
            self.get_logger().warn('Ignoring a settings message that is not valid JSON')
            return
        new, old = dict(self.base, **for_node(saved, 'detector')), self.settings()
        if new != old:
            self.min_area_frac = float(new['min_area_frac'])
            self.confirm_frames = int(new['confirm_frames'])
            changes = ', '.join(f'{k} {old[k]} -> {new[k]}' for k in new if new[k] != old[k])
            self.get_logger().info(f'Settings from the GUI applied: {changes}')
        self.echo_settings()

    def on_status(self, msg):
        try:
            s = json.loads(msg.data)
        except ValueError:
            return
        self.race_state = s.get('state')
        cur = s.get('current') or {}
        lines = [f"{s['state']}  lap {s['laps_done']}/{s['laps_target']}  next: {s['next_expected']}"]
        if cur:
            lines.append(f"lap {cur['lap']}: {cur['elapsed_s']:.1f}s  seen {'-'.join(cur['checkpoints']) or '-'}")
            lines += [f'! {f}' for f in cur['flags']]
        for lap in s['laps'][-3:]:
            lines.append(f"L{lap['lap']} {lap['lap_time_s']:.2f}s VALID" if lap['valid'] else f"L{lap['lap']} INVALID")
        best = s.get('best_valid_lap')
        lines.append(f"best: L{best['lap']} {best['lap_time_s']:.2f}s" if best else 'best: -')
        self.status_lines = lines

    def on_image(self, msg):
        now = time.monotonic()
        if now - self.last_proc < self.period:
            return
        self.last_proc = now
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w = frame.shape[:2]
        if w > self.width:
            frame = cv2.resize(frame, (self.width, int(h * self.width / w)))
            h, w = frame.shape[:2]
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids = self.detect(gray)

        visible = set()
        self.last_ids = {}
        rows = []
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                i = int(i)
                pts = c.reshape(-1, 2)
                area = cv2.contourArea(pts) / float(w * h)
                lbl = self.labels.get(i)
                self.last_ids[i] = (lbl, area)
                rows.append([i, lbl or '', area, pts[:, 0].mean() / w, pts[:, 1].mean() / h])
                if lbl is None:
                    if now - self.unmapped_logged.get(i, 0) > 3.0:
                        self.unmapped_logged[i] = now
                        self.get_logger().warn(f'ArUco id {i} seen, but it is not in marker_ids')
                elif area >= self.min_area_frac:
                    visible.add(lbl)
                elif now - self.small_logged.get(i, 0) > 3.0:
                    self.small_logged[i] = now
                    self.get_logger().info(f'{lbl} (id {i}) seen but too small/far '
                                           f'({area:.4f} < min_area_frac {self.min_area_frac})')

        counted = set()
        for lbl in self.seen_count:
            if lbl in visible:
                self.seen_count[lbl] += 1
                self.absent_count[lbl] = 0
                if self.armed[lbl] and self.seen_count[lbl] >= self.confirm_frames:
                    self.armed[lbl] = False
                    counted.add(lbl)
                    self.pub.publish(String(data=lbl))
                    i = self.ids_by_label[lbl]
                    area = self.last_ids.get(i, (lbl, 0.0))[1]
                    self.get_logger().info(f'>>> {lbl}  (ArUco id {i}, size {area:.3f} of frame)')
            else:
                self.seen_count[lbl] = 0
                self.absent_count[lbl] += 1
                if self.absent_count[lbl] >= self.rearm_frames:
                    self.armed[lbl] = True

        # Waiting for START with START in view: re-send it every second. The first one can be published
        # before the lap manager is listening, and START parked in front of the car never re-arms.
        if ('START' in visible and 'START' not in counted and self.race_state in (None, 'waiting_for_start')
                and now - self.last_start_resend >= 1.0 and self.seen_count.get('START', 0) >= self.confirm_frames):
            self.last_start_resend = now
            self.pub.publish(String(data='START'))
            self.get_logger().info('>>> START again (race still waiting for START)')

        if self.trace and rows:
            t = time.time()
            for i, lbl, area, x, y in rows:
                self.trace.write(f'{t:.3f},{i},{lbl},{area:.5f},{x:.3f},{y:.3f},{int(lbl in counted)}\n')

        # live view for the race GUI: what is in view (any size, as before), and the picture while watched
        in_view = sorted(lbl for lbl, _ in self.last_ids.values() if lbl)
        self.visible_pub.publish(String(data=json.dumps(in_view)))
        if self.debug and now - self.last_debug >= self.debug_period and self.view_pub.get_subscription_count():
            self.last_debug = now
            draw_markers(frame, corners, ids, self.labels)
            ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if ok:
                msg_out = CompressedImage(format='jpeg', data=buf.tobytes())
                msg_out.header = msg.header
                self.view_pub.publish(msg_out)


def main(args=None):
    rclpy.init(args=args)
    node = CheckpointDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except (KeyboardInterrupt, Exception):  # second Ctrl+C from ros2 launch
            pass


if __name__ == '__main__':
    main()
