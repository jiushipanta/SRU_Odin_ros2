"""Non-blocking ROS 2 sequential waypoint runner."""

import argparse
import collections
import math
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args


DEFAULTS = {
    'frame_id': 'odom',
    'arrive_threshold': 0.75,
    'settle_time': 1.5,
    'per_goal_timeout': 60.0,
    'stuck_window': 10.0,
    'stuck_displacement': 0.10,
    'republish_interval': 5.0,
    'return_home': True,
    'odom_topic': '/odin1/odometry_highfreq',
    'goal_topic': '/goal_pose',
}


def parse_inline_waypoints(text):
    result = []
    for token in (text or '').split():
        values = token.split(',')
        if len(values) not in (2, 3):
            raise ValueError(f"Bad waypoint {token!r}: expected x,y or x,y,z")
        result.append([float(values[0]), float(values[1]),
                       float(values[2]) if len(values) == 3 else 0.0])
    return result


def load_yaml(path):
    with open(path, encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}
    if not data.get('waypoints'):
        raise ValueError(f"YAML {path!r} has no waypoints list")
    normalized = []
    for waypoint in data['waypoints']:
        if len(waypoint) not in (2, 3):
            raise ValueError(f'Bad waypoint {waypoint!r}; expected 2 or 3 values')
        normalized.append([float(waypoint[0]), float(waypoint[1]),
                           float(waypoint[2]) if len(waypoint) == 3 else 0.0])
    data['waypoints'] = normalized
    return data


def build_config(args):
    config = dict(DEFAULTS)
    if args.file:
        config.update({key: value for key, value in load_yaml(args.file).items()
                       if value is not None})
    if args.waypoints:
        config['waypoints'] = parse_inline_waypoints(args.waypoints)
    if args.frame_id is not None:
        config['frame_id'] = args.frame_id
    if args.timeout is not None:
        config['per_goal_timeout'] = float(args.timeout)
    if args.arrive_threshold is not None:
        config['arrive_threshold'] = float(args.arrive_threshold)
    if args.return_home is not None:
        config['return_home'] = args.return_home
    if not config.get('waypoints'):
        raise ValueError('No waypoints provided; use --file or --waypoints')
    return config


class WaypointRunner(Node):
    """Advance waypoint state from a 10 Hz timer; callbacks never block."""

    def __init__(self, config):
        super().__init__('waypoint_runner')
        self.config = config
        self.pose = None
        self.pose_history = collections.deque()
        self.home = None
        self.goals = None
        self.index = 0
        self.results = []
        self.state = 'wait_odom'
        self.state_started = time.monotonic()
        self.goal_started = None
        self.last_publish = None
        self.within_since = None
        self.done = False
        qos_odom = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=50,
                              reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        qos_goal = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                              reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        self.goal_pub = self.create_publisher(PoseStamped, config['goal_topic'], qos_goal)
        self.odom_sub = self.create_subscription(
            Odometry, config['odom_topic'], self._odom_callback, qos_odom)
        self.timer = self.create_timer(0.1, self._tick)
        self.get_logger().info(f"Waiting for odometry on {config['odom_topic']!r}")

    def _odom_callback(self, msg):
        now = time.monotonic()
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, p.z)
        self.pose_history.append((now, p.x, p.y))
        cutoff = now - max(float(self.config['stuck_window']) * 2.0, 5.0)
        while self.pose_history and self.pose_history[0][0] < cutoff:
            self.pose_history.popleft()

    def _tick(self):
        now = time.monotonic()
        if self.state == 'wait_odom':
            if self.pose is None:
                if now - self.state_started > 30.0:
                    self.get_logger().error('No odometry received within 30 seconds')
                    self.done = True
                    self.state = 'done'
                return
            self.home = list(self.pose)
            self.goals = [list(goal) for goal in self.config['waypoints']]
            if self.config['return_home']:
                self.goals.append(self.home)
            self.state = 'start_delay'
            self.state_started = now
            self.get_logger().info(
                f'Captured home pose ({self.home[0]:.3f}, {self.home[1]:.3f}, {self.home[2]:.3f})')
            return
        if self.state == 'start_delay':
            if now - self.state_started >= 0.5:
                self._start_goal(now)
            return
        if self.state != 'tracking':
            return

        goal = self.goals[self.index]
        elapsed = now - self.goal_started
        result = None
        if elapsed > float(self.config['per_goal_timeout']):
            result = 'timeout'
        elif elapsed > float(self.config['stuck_window']) and self._displacement_in_window(
                float(self.config['stuck_window'])) < float(self.config['stuck_displacement']):
            result = 'stuck'
        else:
            distance = math.hypot(self.pose[0] - goal[0], self.pose[1] - goal[1])
            if distance <= float(self.config['arrive_threshold']):
                self.within_since = self.within_since or now
                if now - self.within_since >= float(self.config['settle_time']):
                    result = 'arrived'
            else:
                self.within_since = None
            interval = float(self.config['republish_interval'])
            if interval > 0.0 and now - self.last_publish >= interval:
                self._publish_goal(goal)
                self.last_publish = now
        if result is not None:
            self._finish_goal(result, now)

    def _start_goal(self, now):
        goal = self.goals[self.index]
        label = self._label()
        self.get_logger().info(
            f'[{self.index + 1}/{len(self.goals)} {label}] -> '
            f'x={goal[0]:.3f} y={goal[1]:.3f} z={goal[2]:.3f}')
        self._publish_goal(goal)
        self.goal_started = now
        self.last_publish = now
        self.within_since = None
        self.pose_history.clear()
        if self.pose is not None:
            self.pose_history.append((now, self.pose[0], self.pose[1]))
        self.state = 'tracking'

    def _finish_goal(self, result, now):
        goal = self.goals[self.index]
        self.results.append((self.index + 1, self._label(), goal, result))
        self.get_logger().info(f'Goal {self.index + 1}: {result}')
        self.index += 1
        if self.index >= len(self.goals):
            self.state = 'done'
            self.done = True
            self._log_summary()
        else:
            self._start_goal(now)

    def _label(self):
        if self.config['return_home'] and self.index == len(self.goals) - 1:
            return 'HOME'
        return 'WP'

    def _publish_goal(self, xyz):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.config['frame_id']
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, xyz)
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)

    def _displacement_in_window(self, window):
        if not self.pose_history:
            return 0.0
        cutoff = self.pose_history[-1][0] - window
        points = [(x, y) for stamp, x, y in self.pose_history if stamp >= cutoff]
        if len(points) < 2:
            return 0.0
        xs, ys = zip(*points)
        return math.hypot(max(xs) - min(xs), max(ys) - min(ys))

    def _log_summary(self):
        self.get_logger().info('===== waypoint_runner summary =====')
        for index, label, goal, result in self.results:
            self.get_logger().info(
                f'{index:2d}/{len(self.goals)} {label} '
                f'({goal[0]:.2f}, {goal[1]:.2f}, {goal[2]:.2f}) -> {result}')


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--file', '-f')
    parser.add_argument('--waypoints', '-w')
    parser.add_argument('--frame-id')
    parser.add_argument('--timeout', type=float)
    parser.add_argument('--arrive-threshold', type=float)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--return-home', dest='return_home', action='store_true', default=None)
    group.add_argument('--no-return-home', dest='return_home', action='store_false')
    return parser.parse_args(argv)


def main(args=None):
    argv = remove_ros_args(args=args)[1:]
    try:
        config = build_config(parse_args(argv))
    except (OSError, ValueError) as exc:
        print(f'[waypoint_runner] config error: {exc}', file=sys.stderr)
        return 2
    rclpy.init(args=args)
    node = WaypointRunner(config)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
