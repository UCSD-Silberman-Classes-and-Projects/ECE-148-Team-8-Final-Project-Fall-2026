"""Fake race for trying out the GUI with the car standing still.

Publishes marker sightings on /race/checkpoint on a timetable: 3 laps of
START -> A -> B -> C -> GOAL, where lap 2 skips B (so it is flagged invalid).
Used by demo.launch.py, where the lap manager's motor output goes to a dummy topic.
"""
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# (seconds after the previous event, label)
LAP_CLEAN = [(1.0, 'START'), (4.0, 'A'), (4.5, 'B'), (4.0, 'C'), (3.5, 'GOAL')]
LAP_MISSING_B = [(1.0, 'START'), (4.0, 'A'), (8.0, 'C'), (3.5, 'GOAL')]
LAP_FAST = [(1.0, 'START'), (3.6, 'A'), (4.0, 'B'), (3.6, 'C'), (3.2, 'GOAL')]
SCRIPT = [(2.0, None)] + LAP_CLEAN + LAP_MISSING_B + LAP_FAST


class RaceDemo(Node):
    def __init__(self):
        super().__init__('race_demo_node')
        self.pub = self.create_publisher(String, '/race/checkpoint', 10)
        self.t0 = time.monotonic()
        self.events = []
        t = 0.0
        for dt, label in SCRIPT:
            t += dt
            if label:
                self.events.append((t, label))
        self.i = 0
        self.create_timer(0.05, self.step)
        self.get_logger().info('Demo race starting in 3 s (3 laps, lap 2 skips B)')

    def step(self):
        now = time.monotonic() - self.t0
        while self.i < len(self.events) and now >= self.events[self.i][0]:
            label = self.events[self.i][1]
            self.pub.publish(String(data=label))
            self.get_logger().info(f'demo: {label} at {now:.1f}s')
            self.i += 1


def main(args=None):
    rclpy.init(args=args)
    node = RaceDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
