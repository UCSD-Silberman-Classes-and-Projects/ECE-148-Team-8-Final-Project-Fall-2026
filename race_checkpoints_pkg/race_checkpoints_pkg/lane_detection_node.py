"""Circle following for the indoor roundabout -> /centroid (drop-in for the class lane_detection_node).

Follows the blue outer edge tape in circle mode (see lane_vision.py) and publishes the steering error on
/centroid (Float32) with the class node's meaning, so the class lane_guidance_node steers from it
unchanged. With no edge in view (the gap at each entry) it publishes `lost_bias`, a firmer left turn.
Settings saved in the browser GUI (Race settings -> Circle following) apply live; the GUI's "Lane view"
shows what this node sees (/lane/debug_image/compressed). "Record Lane view" saves that view 2x per
second to /home/projects/lane_frames/<time>/ for looking at a run afterwards.
"""
import json
import os
import time
from datetime import datetime

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Float32, String

from race_checkpoints_pkg import lane_vision
from race_checkpoints_pkg.race_settings import LANE_ECHO_TOPIC, SETTINGS_TOPIC, for_node, parse_message

CAMERA_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)   # best-effort drops ~90% of frames
LATCHED_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
LIVE_KEYS = ('curve_bias', 'correction_limit', 'correction_right', 'lost_bias', 'entry_detect', 'entry_bend', 'edge_near', 'blue_target_x', 'blue_min_x',
             'blue_s_min', 'blue_v_min', 'bg_v_min', 'roi_top', 'record_lane')
LOST_AFTER_S = 0.5     # forget the last edge position after this long without an edge
RECORD_DIR = '/home/projects/lane_frames'
RECORD_PERIOD_S = 0.5
RECORD_MAX = 3000      # frames per run (~25 min at 2/s), so a forgotten switch cannot fill the disk


class LaneDetection(Node):
    def __init__(self):
        super().__init__('lane_detection_node')
        self.declare_parameters('', [('image_topic', '/camera/color/image_raw'), ('centroid_topic', '/centroid'),
                                     ('process_hz', 20.0), ('debug_hz', 5.0), ('debug_quality', 60),
                                     ('record_lane', False)]
                                + list(lane_vision.DEFAULTS.items()))
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.cfg = {k: gp(k) for k in list(lane_vision.DEFAULTS) + ['record_lane']}
        self.base = {k: self.cfg[k] for k in LIVE_KEYS}      # race.yaml values (used after a GUI reset)
        self.period = 1.0 / float(gp('process_hz'))
        self.debug_period = 1.0 / float(gp('debug_hz'))
        self.debug_quality = int(gp('debug_quality'))
        self.bridge = CvBridge()
        self.last_x, self.last_t, self.last_proc, self.last_debug, self.last_log = None, 0.0, 0.0, 0.0, 0.0
        self.frames = self.found = 0
        self.rec_dir, self.rec_n, self.last_rec = None, 0, 0.0

        self.pub = self.create_publisher(Float32, gp('centroid_topic'), 10)
        self.debug_pub = self.create_publisher(CompressedImage, '/lane/debug_image/compressed', 1)
        self.echo_pub = self.create_publisher(String, LANE_ECHO_TOPIC, LATCHED_QOS)
        self.create_subscription(Image, gp('image_topic'), self.on_image, CAMERA_QOS)
        self.create_subscription(String, SETTINGS_TOPIC, self.on_settings, LATCHED_QOS)
        self.echo()
        self.get_logger().info(f'Circle following ready: {self.describe()} -> {gp("centroid_topic")}')

    def describe(self):
        c = self.cfg
        return (f'blue edge at {c["blue_target_x"] * 100:.0f}% from left, turn {c["curve_bias"]:+.2f} '
                f'(edge -{c["correction_limit"]:.2f}/+{c["correction_right"]:.2f}), gap turn {c["lost_bias"]:+.2f}')

    def echo(self):
        self.echo_pub.publish(String(data=json.dumps({k: self.cfg[k] for k in LIVE_KEYS})))

    def on_settings(self, msg):
        try:
            saved, _ = parse_message(msg.data)
        except (ValueError, AttributeError):
            self.get_logger().warn('Ignoring a settings message that is not valid JSON')
            return
        new = dict(self.base, **for_node(saved, 'lane'))
        changed = {k: v for k, v in new.items() if self.cfg[k] != v}
        if changed:
            self.cfg.update(changed)
            self.get_logger().info('Settings from the GUI applied: '
                                   + ', '.join(f'{k} -> {v}' for k, v in changed.items()) + f' ({self.describe()})')
        self.echo()

    def on_image(self, msg):
        now = time.monotonic()
        if now - self.last_proc < self.period:
            return
        self.last_proc = now
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        last = self.last_x if now - self.last_t < LOST_AFTER_S else None
        res, small, mask, y0 = lane_vision.find_lines(frame, self.cfg, last)
        self.frames += 1
        if res['found']:
            self.found += 1
            self.last_x, self.last_t = res['x'], now
            self.pub.publish(Float32(data=float(res['error'])))
        else:
            # gap at an entry (or nothing in view): keep turning the ring, firmer than usual
            self.pub.publish(Float32(data=float(self.cfg['lost_bias'])))
        if now - self.last_log >= 5.0:
            self.get_logger().info(f'{self.found}/{self.frames} frames with the edge'
                                   + (f', last error {res["error"]:+.2f}' if res['found'] else ', none now'))
            self.last_log, self.frames, self.found = now, 0, 0
        want_view = now - self.last_debug >= self.debug_period and self.debug_pub.get_subscription_count()
        want_rec = self.cfg['record_lane'] and now - self.last_rec >= RECORD_PERIOD_S
        if want_view or want_rec:
            ok, buf = cv2.imencode('.jpg', lane_vision.debug_image(small, res, mask, y0),
                                   [cv2.IMWRITE_JPEG_QUALITY, self.debug_quality])
            if ok and want_view:
                self.last_debug = now
                out = CompressedImage(format='jpeg', data=buf.tobytes())
                out.header = msg.header
                self.debug_pub.publish(out)
            if ok and want_rec:
                self.last_rec = now
                self.record(buf.tobytes())
        elif not self.cfg['record_lane']:
            self.rec_dir = None                  # next recording starts a new folder

    def record(self, jpg):
        if self.rec_dir is None:
            self.rec_dir = os.path.join(RECORD_DIR, datetime.now().strftime('%Y%m%d_%H%M%S'))
            os.makedirs(self.rec_dir, exist_ok=True)
            self.rec_n = 0
            self.get_logger().info(f'Recording Lane view to {self.rec_dir}')
        if self.rec_n >= RECORD_MAX:
            return
        stamp = datetime.now().strftime('%H%M%S_%f')[:-3]
        with open(os.path.join(self.rec_dir, f'{self.rec_n:05d}_{stamp}.jpg'), 'wb') as f:
            f.write(jpg)
        self.rec_n += 1


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetection()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
