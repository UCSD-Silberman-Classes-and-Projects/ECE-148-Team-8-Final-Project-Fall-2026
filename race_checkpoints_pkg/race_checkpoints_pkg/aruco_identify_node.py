"""Step-1 test: show ArUco markers to the camera and print what they are.

Tries several common ArUco dictionaries, so it also tells you which dictionary your printed
markers use. Prints a line whenever a marker appears (and again every `repeat_s` while it
stays in view). Camera only; never touches the motors.
"""
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

# Camera frames are ~3 MB: best-effort QoS drops ~90% of them (lost DDS fragments). Use reliable.
CAMERA_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
from sensor_msgs.msg import Image

DICTS = ['DICT_4X4_50', 'DICT_5X5_50', 'DICT_6X6_250', 'DICT_7X7_50', 'DICT_ARUCO_ORIGINAL',
         'DICT_APRILTAG_36h11']


def make_detector(dict_name):
    aruco = cv2.aruco
    dict_id = getattr(aruco, dict_name)
    if hasattr(aruco, 'ArucoDetector'):
        det = aruco.ArucoDetector(aruco.getPredefinedDictionary(dict_id), aruco.DetectorParameters())
        return lambda g: det.detectMarkers(g)[:2]
    d, p = aruco.Dictionary_get(dict_id), aruco.DetectorParameters_create()
    return lambda g: aruco.detectMarkers(g, d, parameters=p)[:2]


class ArucoIdentify(Node):
    def __init__(self):
        super().__init__('aruco_identify_node')
        self.declare_parameters('', [
            ('image_topic', '/camera/color/image_raw'),
            ('marker_ids', [0, 1, 2, 3, 4]),
            ('marker_labels', ['START', 'A', 'B', 'C', 'GOAL']),
            ('dictionaries', ['DICT_4X4_50']),   # use DICTS to search all common ones
            ('process_hz', 5.0),
            ('repeat_s', 2.0),
        ])
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.labels = dict(zip([int(i) for i in gp('marker_ids')], [str(s).upper() for s in gp('marker_labels')]))
        self.detectors = [(name, make_detector(name)) for name in gp('dictionaries')]
        self.period = 1.0 / float(gp('process_hz'))
        self.repeat_s = float(gp('repeat_s'))
        self.bridge = CvBridge()
        self.last_proc = 0.0
        self.last_print = {}
        self.frames = 0
        self.got_image = False
        self.create_subscription(Image, gp('image_topic'), self.on_image, CAMERA_QOS)
        self.create_timer(5.0, self.heartbeat)
        self.get_logger().info(f'Show markers to the camera. Labels: {self.labels}')

    def heartbeat(self):
        if not self.got_image:
            self.get_logger().warn('No camera images yet. Is the camera launch running?')
        else:
            self.get_logger().info(f'(camera OK, {self.frames} frames checked)')

    def on_image(self, msg):
        self.got_image = True
        now = time.monotonic()
        if now - self.last_proc < self.period:
            return
        self.last_proc = now
        self.frames += 1
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w = frame.shape[:2]
        if w > 640:
            frame = cv2.resize(frame, (640, int(h * 640 / w)))
            h, w = frame.shape[:2]
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        for name, detect in self.detectors:
            corners, ids = detect(gray)
            if ids is None:
                continue
            for c, i in zip(corners, ids.flatten()):
                i = int(i)
                key = (name, i)
                if now - self.last_print.get(key, 0) < self.repeat_s:
                    continue
                self.last_print[key] = now
                label = self.labels.get(i)
                if label is None:
                    self.get_logger().warn(f'Unknown marker (id {i}, {name})')
                else:
                    self.get_logger().info(f'>>> {label.title() if len(label) > 1 else label}')


def main(args=None):
    rclpy.init(args=args)
    node = ArucoIdentify()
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
