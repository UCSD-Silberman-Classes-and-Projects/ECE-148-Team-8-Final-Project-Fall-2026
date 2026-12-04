"""Lap manager: checkpoint order, lap times, auto-stop after N circuits, results file.

Sits between lane following and the motor driver:
    lane_guidance_node --/cmd_vel_lane--> lap_manager_node --/cmd_vel--> VESC
While racing it forwards lane-following commands unchanged; once the race is finished
(or on shutdown) it publishes zero throttle and drops further lane commands.

Settings saved in the browser GUI arrive on /race/settings and apply immediately (laps,
wait-for-start, shortest lap, repeat window). Lowering the lap count to the laps already done
ends the race and stops the car. A launch `laps:=N` wins over the saved lap count until the
next save in the GUI.
"""
import csv
import json
import os
import time
from datetime import datetime

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from race_checkpoints_pkg.lap_logic import LapTracker
from race_checkpoints_pkg.race_settings import SETTINGS_TOPIC, for_node, parse_message

# Latched: a node that starts after the GUI still gets the last saved settings.
SETTINGS_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)

NODE_NAME = 'lap_manager_node'
ALL_CHECKPOINTS = ['A', 'B', 'C']


class LapManager(Node):
    def __init__(self):
        super().__init__(NODE_NAME)
        self.declare_parameters('', [
            ('laps_target', 3),
            ('cooldown_s', 3.0),
            ('min_lap_s', 3.0),
            ('zero_throttle', 0.0),
            ('results_dir', '/home/projects/race_results'),
            ('input_cmd_topic', '/cmd_vel_lane'),
            ('output_cmd_topic', '/cmd_vel'),
            ('wait_for_start', True),   # hold zero throttle until the Start marker is seen
            ('strict_order', True),     # only the next expected marker counts; keep circling until it
            ('motors_off', False),      # bench test: laps are timed, throttle stays at zero
            ('laps_override', 0),       # launch laps:=N; 0 = use the GUI's saved lap count / race.yaml
            ('checkpoints', ['A', 'B', 'C']),   # checkpoints a lap needs between START and GOAL
        ])
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        # race.yaml values: what applies when a setting was never saved in the GUI (or after a reset)
        self.base = {'laps_target': int(gp('laps_target')), 'cooldown_s': float(gp('cooldown_s')),
                     'min_lap_s': float(gp('min_lap_s')), 'wait_for_start': bool(gp('wait_for_start')),
                     'strict_order': bool(gp('strict_order')), 'motors_off': bool(gp('motors_off'))}
        cps = [str(c).upper() for c in gp('checkpoints')]
        self.base.update({f'use_{c.lower()}': c in cps for c in ALL_CHECKPOINTS})
        self.laps_override = int(gp('laps_override'))
        if self.laps_override > 0:
            self.base['laps_target'] = self.laps_override
        self.started_wall = time.time()
        self.tracker = LapTracker(self.base['laps_target'], self.base['cooldown_s'], self.base['min_lap_s'],
                                  sequence=self.sequence_from(self.base), strict=self.base['strict_order'])
        self.zero_throttle = float(gp('zero_throttle'))
        self.results_dir = gp('results_dir')
        self.wait_for_start = self.base['wait_for_start']
        self.motors_off = self.base['motors_off']
        self.stopped = False
        self.saved = False
        self.stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.race_no = 0                # +1 per 'new_race': lets the tests page tell races apart

        self.cmd_pub = self.create_publisher(Twist, gp('output_cmd_topic'), 10)
        self.status_pub = self.create_publisher(String, '/race/status', 10)
        self.create_subscription(Twist, gp('input_cmd_topic'), self.on_cmd, 10)
        self.create_subscription(String, '/race/checkpoint', self.on_checkpoint, 10)
        self.create_subscription(String, SETTINGS_TOPIC, self.on_settings, SETTINGS_QOS)
        self.create_subscription(String, '/race/command', self.on_command, 10)   # GUI: new_race / stop
        self.create_timer(0.5, self.publish_status)
        self.create_timer(0.05, self.hold_stop)
        self.get_logger().info(f'Lap manager ready: {self.tracker.laps_target} lap(s) of '
                               + ' -> '.join(['START'] + self.tracker.sequence + ['GOAL'])
                               + (', holding throttle until START' if self.wait_for_start else ''))

    def now(self):
        return time.monotonic()

    @staticmethod
    def sequence_from(cfg):
        return [c for c in ALL_CHECKPOINTS if cfg[f'use_{c.lower()}']]

    def settings(self):
        out = {'laps_target': self.tracker.laps_target, 'cooldown_s': self.tracker.cooldown_s,
               'min_lap_s': self.tracker.min_lap_s, 'wait_for_start': self.wait_for_start,
               'strict_order': self.tracker.strict, 'motors_off': self.motors_off}
        out.update({f'use_{c.lower()}': c in self.tracker.sequence for c in ALL_CHECKPOINTS})
        return out

    def on_settings(self, msg):
        try:
            saved, saved_at = parse_message(msg.data)
        except (ValueError, AttributeError):
            self.get_logger().warn('Ignoring a settings message that is not valid JSON')
            return
        new = dict(self.base, **for_node(saved, 'lap_manager'))
        # laps:=N from the launch file beats a lap count saved before this run; a later save wins.
        if self.laps_override > 0 and (saved_at is None or saved_at < self.started_wall):
            new['laps_target'] = self.laps_override
        old = self.settings()
        if new == old:
            return
        t = self.tracker
        t.laps_target, t.cooldown_s, t.min_lap_s = int(new['laps_target']), float(new['cooldown_s']), float(new['min_lap_s'])
        self.wait_for_start = bool(new['wait_for_start'])
        t.strict = bool(new['strict_order'])
        self.motors_off = bool(new['motors_off'])
        t.sequence = self.sequence_from(new)     # LapTracker reads it on every marker, so this is live
        changes = ', '.join(f'{k} {old[k]} -> {new[k]}' for k in new if new[k] != old[k])
        self.get_logger().info(f'Settings from the GUI applied: {changes}')
        # Lap count lowered to what is already done: end the race now (same as finishing the last lap).
        if t.started and not t.done and len(t.laps) >= t.laps_target:
            t.done, t.current = True, None
            t.events.append({'t': self.now(), 'label': '-', 'outcome': 'race_finished',
                             'msg': f'lap count lowered to {t.laps_target} in the GUI'})
            self.stopped = True
            self.stop_car()
            self.save_results()
            self.get_logger().info(f'RACE FINISHED: lap count lowered to {t.laps_target}, car stopped.')
        self.publish_status()

    def holding(self):
        """True while the car must not drive: before Start (if wait_for_start) or after the race."""
        return self.stopped or self.motors_off or (self.wait_for_start and not self.tracker.started)

    def on_command(self, msg):
        """From the GUI buttons. 'stop': end the race now and hold the car. 'new_race': save this race and
        start a fresh one (waiting for START again, same settings)."""
        cmd, t, log = msg.data.strip(), self.tracker, self.get_logger()
        if cmd == 'stop':
            self.stopped = True
            self.stop_car()
            if t.started and not t.done:
                t.done, t.current = True, None
                t.events.append({'t': self.now(), 'label': '-', 'outcome': 'race_finished', 'msg': 'stopped from the GUI'})
                self.save_results()
            log.info('STOPPED from the GUI: car held at zero throttle')
        elif cmd == 'new_race':
            self.stopped = True
            self.stop_car()
            if t.started:
                self.save_results()
            self.tracker = LapTracker(t.laps_target, t.cooldown_s, t.min_lap_s, sequence=list(t.sequence), strict=t.strict)
            self.stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            self.saved = False
            self.stopped = False
            self.race_no += 1
            log.info('NEW RACE from the GUI: waiting for START' + (' (motors off)' if self.motors_off else ''))
        else:
            log.warn(f'Unknown command from the GUI: {cmd!r}')
            return
        self.publish_status()

    def on_cmd(self, msg):
        if not self.holding():
            self.cmd_pub.publish(msg)

    def stop_car(self):
        msg = Twist()
        msg.linear.x = self.zero_throttle
        msg.angular.z = 0.0
        self.cmd_pub.publish(msg)

    def hold_stop(self):
        if self.holding():
            self.stop_car()

    def on_checkpoint(self, msg):
        t = self.now()
        outcome = self.tracker.on_marker(msg.data, t)
        log = self.get_logger()
        if outcome in ('debounced', 'ignored_done'):
            return
        ev = self.tracker.events[-1] if self.tracker.events else {}
        text = f'[{msg.data}] {outcome} {ev.get("msg", "")}'.strip()
        if outcome in ('out_of_order', 'duplicate', 'before_start', 'too_soon', 'unknown_label',
                       'goal_without_start', 'lap_finished_goal_missed'):
            log.warn(text)
        else:
            log.info(text)
        if outcome in ('lap_finished', 'lap_finished_goal_missed', 'race_finished'):
            lap = self.tracker.laps[-1]
            log.info(f'Lap {lap["lap"]}: ' + (f'{lap["lap_time_s"]:.2f}s VALID' if lap['valid'] else
                     f'INVALID, no time, lap counter stays at {self.tracker.valid_count()}') + f' missing={lap["missing"]} '
                     f'flags={lap["out_of_order"]}')
            self.save_results()
        if outcome == 'race_finished':
            best = self.tracker.best_valid_lap()
            best_txt = f'lap {best["lap"]} {best["lap_time_s"]:.2f}s' if best else 'none'
            self.stopped = True
            self.stop_car()
            log.info(f'RACE FINISHED, car stopped. Best valid lap: {best_txt}')
        self.publish_status()

    def publish_status(self):
        status = self.tracker.status(self.now())
        status['settings'] = self.settings()
        status['motors_off'] = self.motors_off
        status['stopped'] = self.stopped
        status['race_id'] = f'{self.stamp}-{self.race_no}'
        self.status_pub.publish(String(data=json.dumps(status)))

    def save_results(self):
        os.makedirs(self.results_dir, exist_ok=True)
        base = os.path.join(self.results_dir, f'race_{self.stamp}')
        res = self.tracker.results()
        res['saved_at'] = datetime.now().isoformat(timespec='seconds')
        with open(base + '.json', 'w') as f:
            json.dump(res, f, indent=2)
        with open(base + '.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['lap', 'lap_time_s', 'valid', 'order', 'missing', 'flags', 'duplicates',
                        'split_A_s', 'split_B_s', 'split_C_s'])
            for lap in res['laps']:
                splits = {s['label']: s['split_s'] for s in lap['splits']}
                w.writerow([lap['lap'], '' if lap['lap_time_s'] is None else lap['lap_time_s'], lap['valid'], '-'.join(lap['order']),
                            '-'.join(lap['missing']), '; '.join(lap['out_of_order']), lap['duplicates'],
                            splits.get('A', ''), splits.get('B', ''), splits.get('C', '')])
        self.saved = True
        self.get_logger().info(f'Results saved to {base}.json / .csv')


def main(args=None):
    rclpy.init(args=args)
    node = LapManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stopped = True
        try:
            node.stop_car()
            if node.tracker.started:
                node.save_results()
        except Exception:  # noqa: BLE001 - shutting down anyway
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
