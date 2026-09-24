"""ROS 2 Humble navigation policy node for Unitree Go2 + Odin1."""

import os
import threading
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import Image, Joy
from visualization_msgs.msg import Marker

from sru_nav_go2 import constants
from sru_nav_go2.model import LearningModel
from sru_nav_go2.utils import transform_points, yaw_quat
from sru_nav_go2.visualization import VisualizationManager
from sru_nav_go2.waypoint_manager import WaypointManager


def _reliable_volatile(depth):
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=int(depth),
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


class NavigationPolicyNode(Node):
    """Run the local recurrent policy while preserving the existing topic API."""

    def __init__(self):
        super().__init__('sru_nav_node')
        self._lock = threading.RLock()
        self._odom_group = MutuallyExclusiveCallbackGroup()
        self._depth_group = MutuallyExclusiveCallbackGroup()
        self._state_group = MutuallyExclusiveCallbackGroup()

        defaults = {
            'depth_topic': '/odin1/depth_img_competetion',
            'odom_topic': '/odin1/odometry_highfreq',
            'joy_topic': '/joy',
            'goal_topic': '/goal_pose',
            'cmd_vel_topic': '/cmd_vel',
            'vae_model_path': '',
            'policy_model_path': '',
            'min_depth': constants.DEFAULT_MIN_DEPTH,
            'max_depth': constants.DEFAULT_MAX_DEPTH,
            'control_frequency': constants.DEFAULT_CONTROL_FREQUENCY,
            'policy_scale': constants.POLICY_SCALE,
            'odom_twist_frame': 'world',
            'require_joystick': True,
            'depth_qos_depth': 2,
            'odom_qos_depth': 50,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value
        self.min_depth = float(p('min_depth'))
        self.max_depth = float(p('max_depth'))
        self.control_frequency = float(p('control_frequency'))
        if self.control_frequency <= 0.0:
            raise ValueError('control_frequency must be greater than zero')
        self.odom_twist_frame = str(p('odom_twist_frame')).lower()
        if self.odom_twist_frame not in ('world', 'body'):
            raise ValueError("odom_twist_frame must be 'world' or 'body'")
        self.require_joystick = bool(p('require_joystick'))

        share = get_package_share_directory('sru_nav_go2')
        vae_path = str(p('vae_model_path')) or os.path.join(share, 'models', 'vae_encoder.onnx')
        policy_path = str(p('policy_model_path')) or os.path.join(share, 'models', 'nav_policy.onnx')
        self.bridge = CvBridge()
        self.model = LearningModel(vae_path, policy_path, policy_scale=list(p('policy_scale')))
        self.waypoint_manager = WaypointManager(self.get_logger())
        self.visualization_manager = VisualizationManager(self)

        command_qos = _reliable_volatile(10)
        marker_qos = _reliable_volatile(10)
        goal_qos = _reliable_volatile(1)
        self.cmd_vel_publisher = self.create_publisher(Twist, p('cmd_vel_topic'), command_qos)
        self.base_vel_publisher = self.create_publisher(Twist, '~/base_vel', command_qos)
        self.goal_pose_publisher = self.create_publisher(PoseStamped, p('goal_topic'), goal_qos)
        self.twist_marker_publisher = self.create_publisher(Marker, '~/vis/twist_cmd_marker', marker_qos)
        self.goal_vector_marker_publisher = self.create_publisher(Marker, '~/vis/goal_vector_marker', marker_qos)
        self.moving_goal_marker_publisher = self.create_publisher(Marker, '~/vis/moving_goal_marker', marker_qos)
        self.recorded_waypoints_marker_pub = self.create_publisher(Marker, '~/vis/recorded_waypoints_marker', marker_qos)

        self.map_frame_id = None
        self.robot_frame_id = None
        self.robot_odom_time = 0.0
        self.robot_pos_w = None
        self.robot_orientation_w = None
        self.linear_vel = None
        self.angular_vel = None
        self.gravity_vector = None
        self.target_pos_w = None
        self.last_target_pos = None
        self.is_reset_hidden_state = False
        self.last_action = [0.0, 0.0, 0.0]
        self.prev_cmd = np.zeros(3)
        self.is_abort_goal = False
        self.odom_ready = False
        self.arrive_goal_threshold = constants.ARRIVE_GOAL_THRESHOLD
        self._last_run_monotonic = 0.0

        self.joy_linear_x = 0.0
        self.joy_linear_y = 0.0
        self.joy_angular_z = 0.0
        self.cmd_vel_ratio = 0.0 if self.require_joystick else 1.0
        self.joy_time = time.monotonic()
        self.last_trigger_time = time.monotonic()
        self.moving_goal_delta = [0.0, 0.0, 0.0]
        self.smart_joystick_goal = [0.0, 0.0, 0.0]
        self.prev_smart_joystick_goal = [0.0, 0.0, 0.0]
        self.smart_joystick_mode_active = False
        self.smart_joystick_goal_aborted = False
        self.latest_joystick_axes = [0.0, 0.0, 0.0]

        self.odom_subscriber = self.create_subscription(
            Odometry, p('odom_topic'), self.odom_callback,
            _reliable_volatile(p('odom_qos_depth')), callback_group=self._odom_group)
        self.depth_subscriber = self.create_subscription(
            Image, p('depth_topic'), self.depth_callback,
            _reliable_volatile(p('depth_qos_depth')), callback_group=self._depth_group)
        self.joy_subscriber = self.create_subscription(
            Joy, p('joy_topic'), self.joy_callback, qos_profile_sensor_data,
            callback_group=self._state_group)
        self.target_position_subscriber = self.create_subscription(
            PoseStamped, p('goal_topic'), self.target_position_callback,
            goal_qos, callback_group=self._state_group)
        self.create_timer(constants.WAYPOINT_PUBLISH_INTERVAL, self.publish_recorded_waypoints,
                          callback_group=self._state_group)
        self.create_timer(constants.TARGET_VECTOR_PUBLISH_INTERVAL, self.publish_target_vector,
                          callback_group=self._state_group)
        self.create_timer(1.0 / constants.SMART_JOYSTICK_UPDATE_FREQUENCY,
                          self.update_smart_joystick_goal, callback_group=self._state_group)
        self.get_logger().info(
            f'Navigation policy ready (twist={self.odom_twist_frame}, '
            f'require_joystick={self.require_joystick}).')

    def odom_callback(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pos = [msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z]
        orientation = [msg.pose.pose.orientation.w, msg.pose.pose.orientation.x,
                       msg.pose.pose.orientation.y, msg.pose.pose.orientation.z]
        linear = [msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z]
        angular = [msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z]
        if self.odom_twist_frame == 'world':
            linear = self.convert_vel_frame(linear, orientation)
            angular = self.convert_vel_frame(angular, orientation)
        gravity = self.projected_gravity_vector(orientation)
        with self._lock:
            self.robot_odom_time = stamp
            self.map_frame_id = self.map_frame_id or msg.header.frame_id
            self.robot_frame_id = self.robot_frame_id or msg.child_frame_id
            self.robot_pos_w = pos
            self.robot_orientation_w = orientation
            self.linear_vel = linear
            self.angular_vel = angular
            self.gravity_vector = gravity
            self.odom_ready = True
        twist = Twist()
        twist.linear.x, twist.linear.y, twist.angular.z = linear[0], linear[1], angular[2]
        self.base_vel_publisher.publish(twist)

    def depth_callback(self, msg):
        now = time.monotonic()
        with self._lock:
            if not self.odom_ready:
                self.get_logger().warning('Odometry not ready; skipping depth image.',
                                          throttle_duration_sec=5.0)
                return
            if now - self._last_run_monotonic < 1.0 / self.control_frequency:
                return
            self._last_run_monotonic = now
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            depth = np.nan_to_num(depth, nan=0.0, posinf=self.max_depth * 2.0, neginf=0.0)
            depth = depth.astype(np.float32, copy=False)
            depth[(depth > self.max_depth) | (depth < self.min_depth)] = 0.0
        except Exception as exc:
            self.get_logger().error(f'Error converting depth image: {exc}')
            return
        self._run_policy(depth, now)

    def _run_policy(self, depth, now):
        with self._lock:
            state = {
                'pos': list(self.robot_pos_w), 'orientation': list(self.robot_orientation_w),
                'linear': list(self.linear_vel), 'angular': list(self.angular_vel),
                'gravity': list(self.gravity_vector),
                'target': None if self.target_pos_w is None else list(self.target_pos_w),
                'last_action': list(self.last_action), 'reset': self.is_reset_hidden_state,
                'abort': self.is_abort_goal, 'ratio': self.cmd_vel_ratio,
                'joy': (self.joy_linear_x, self.joy_linear_y, self.joy_angular_z),
                'stamp': self.robot_odom_time, 'robot_frame': self.robot_frame_id,
                'map_frame': self.map_frame_id,
                'moving_goal': list(self.moving_goal_delta),
            }
            self.joy_linear_x = self.joy_linear_y = self.joy_angular_z = 0.0
            if self.require_joystick and now - self.joy_time > constants.JOYSTICK_TIMEOUT:
                self.cmd_vel_ratio = 0.0
                state['ratio'] = 0.0

        self.visualization_manager.publish_moving_goal_marker(
            state['moving_goal'], state['pos'], state['orientation'], state['stamp'],
            state['map_frame'], self.moving_goal_marker_publisher)

        arrived = self._check_goal_reached(state['target'], state['pos'])
        if arrived or state['abort']:
            twist = Twist()
            twist.linear.x, twist.linear.y, twist.angular.z = state['joy']
            self.cmd_vel_publisher.publish(twist)
            with self._lock:
                if state['abort'] and state['target'] is not None:
                    self.waypoint_manager.re_add_aborted_waypoint(state['target'])
                self.target_pos_w = None
                self.is_abort_goal = False
                self.last_action = [0.0, 0.0, 0.0]
                self.prev_cmd = np.zeros(3)
            return

        cmd, action, _ = self.model.predict(
            state['linear'], state['angular'], state['gravity'], state['last_action'],
            state['target'], state['pos'], state['orientation'], depth, state['reset'])
        model_cmd = np.array([
            float(cmd[0]) * state['ratio'],
            float(cmd[1]) * state['ratio'] * constants.LATERAL_VELOCITY_SCALE,
            float(cmd[2]) * state['ratio'],
        ])
        with self._lock:
            alpha = np.array(constants.LOW_PASS_FILTER_COEF)
            filtered = alpha * model_cmd + (1.0 - alpha) * self.prev_cmd
            self.prev_cmd = filtered
            self.last_action = action.tolist()
            self.is_reset_hidden_state = False
        twist = Twist()
        twist.linear.x = float(filtered[0]) + state['joy'][0]
        twist.linear.y = float(filtered[1]) + state['joy'][1]
        twist.angular.z = float(filtered[2]) + state['joy'][2]
        self.cmd_vel_publisher.publish(twist)
        self.visualization_manager.publish_twist_marker(
            twist, state['stamp'], state['robot_frame'], self.twist_marker_publisher)
        self.get_logger().info(
            f'cmd_vel: x={twist.linear.x:.3f} y={twist.linear.y:.3f} '
            f'yaw={twist.angular.z:.3f} ratio={state["ratio"]:.2f}',
            throttle_duration_sec=1.0)

    def joy_callback(self, msg):
        needed_axis = max(constants.JOYSTICK_AXIS_LINEAR_X, constants.JOYSTICK_AXIS_LINEAR_Y,
                          constants.JOYSTICK_AXIS_LINEAR_Z, constants.JOYSTICK_AXIS_ANGULAR_Z,
                          constants.JOYSTICK_AXIS_SMART, 4)
        if len(msg.axes) <= needed_axis:
            self.get_logger().warning('Joy message has too few axes; ignoring.',
                                      throttle_duration_sec=5.0)
            return
        now = time.monotonic()
        with self._lock:
            self.cmd_vel_ratio = max(0.0, min(2.0, 1.0 + msg.axes[4]))
            self.joy_time = now
            if self._button(msg, constants.BUTTON_ABORT):
                self.is_abort_goal = True
            dx, dy, dz = self._moving_xyz_with_buttons(msg, constants.MOVING_SCALE)
            self.moving_goal_delta[0] += dx
            self.moving_goal_delta[1] += dy
            self.moving_goal_delta[2] += dz
            ready = now - self.last_trigger_time > constants.TRIGGER_BUTTON_COOLDOWN
            if ready and not self.is_abort_goal and self._button(msg, constants.BUTTON_SEND_GOAL):
                self._publish_moving_goal()
                self.last_trigger_time = now
            elif ready and self._button(msg, constants.BUTTON_RECORD_WAYPOINT):
                self.waypoint_manager.record_waypoint(self.robot_pos_w)
                self.last_trigger_time = now
            elif ready and self._button(msg, constants.BUTTON_CLEAR_WAYPOINT):
                self.waypoint_manager.remove_last_waypoint()
                self.last_trigger_time = now
            elif ready and not self.is_abort_goal and self._button(msg, constants.BUTTON_TRIGGER_WAYPOINTS):
                if self.waypoint_manager.has_home_waypoints():
                    self.waypoint_manager.start_home_waypoint_sequence()
                elif self.waypoint_manager.has_inversed_waypoints():
                    self.waypoint_manager.start_inversed_waypoint_sequence()
                self.last_trigger_time = now
            if msg.axes[constants.JOYSTICK_AXIS_SMART] < -0.5:
                if not self.smart_joystick_mode_active:
                    self.smart_joystick_mode_active = True
                    self.smart_joystick_goal_aborted = False
                if not self.smart_joystick_goal_aborted and self.target_pos_w is not None:
                    self.is_abort_goal = True
                    self.smart_joystick_goal_aborted = True
                self.latest_joystick_axes = [msg.axes[constants.JOYSTICK_AXIS_LINEAR_X],
                                             msg.axes[constants.JOYSTICK_AXIS_LINEAR_Y],
                                             msg.axes[constants.JOYSTICK_AXIS_LINEAR_Z]]
            else:
                if self.smart_joystick_mode_active:
                    self.smart_joystick_mode_active = False
                    self.is_abort_goal = True
                self._reset_smart_joystick_goal()
                self.joy_linear_x = msg.axes[constants.JOYSTICK_AXIS_LINEAR_X] * constants.LINEAR_SCALE * 1.5
                self.joy_linear_y = msg.axes[constants.JOYSTICK_AXIS_LINEAR_Y] * constants.LINEAR_SCALE
                self.joy_angular_z = msg.axes[constants.JOYSTICK_AXIS_ANGULAR_Z] * constants.ANGULAR_SCALE
            if self._button(msg, constants.BUTTON_RESET_HIDDEN_STATE):
                self.is_reset_hidden_state = True

    def target_position_callback(self, msg):
        with self._lock:
            if self.map_frame_id and msg.header.frame_id and msg.header.frame_id != self.map_frame_id:
                self.get_logger().error(
                    f'Goal frame {msg.header.frame_id!r} != odometry frame {self.map_frame_id!r}')
                return
            z = msg.pose.position.z
            if abs(z) < 1e-3 and self.robot_pos_w is not None:
                z = self.robot_pos_w[2]
            self.target_pos_w = [msg.pose.position.x, msg.pose.position.y, z]
            self.last_target_pos = list(self.target_pos_w)

    def publish_recorded_waypoints(self):
        with self._lock:
            if self.robot_pos_w is None:
                return
            self.visualization_manager.publish_waypoints_marker(
                self.waypoint_manager.waypoints_visualization, self.map_frame_id,
                self.get_clock(), self.recorded_waypoints_marker_pub)
            if (self.waypoint_manager.is_home_sequence_active()
                    and self.waypoint_manager.has_home_waypoints()
                    and (self.target_pos_w is None or self._check_near_goal(self.target_pos_w, self.robot_pos_w))):
                self._publish_goal(self.waypoint_manager.get_next_waypoint_home())
                if not self.waypoint_manager.has_home_waypoints():
                    self.waypoint_manager.stop_home_waypoint_sequence()
            if (self.waypoint_manager.is_inversed_sequence_active()
                    and self.waypoint_manager.has_inversed_waypoints()
                    and (self.target_pos_w is None or self._check_near_goal(self.target_pos_w, self.robot_pos_w))):
                self._publish_goal(self.waypoint_manager.get_next_waypoint_inversed())
                if not self.waypoint_manager.has_inversed_waypoints():
                    self.waypoint_manager.stop_inversed_waypoint_sequence()
            self.waypoint_manager.reset_visualization_if_complete()

    def publish_target_vector(self):
        with self._lock:
            target = self.target_pos_w or self.last_target_pos
            if self.robot_pos_w is None or self.robot_orientation_w is None or target is None:
                return
            _, vec = self.model.normalize_target_position(
                target, self.robot_pos_w, self.robot_orientation_w)
            self.visualization_manager.publish_target_vector_marker(
                vec, self.robot_odom_time, self.robot_frame_id,
                self.goal_vector_marker_publisher)

    def update_smart_joystick_goal(self):
        with self._lock:
            if not self.smart_joystick_mode_active or self.robot_pos_w is None:
                return
            axes = list(self.latest_joystick_axes)
            offset = np.array([axes[0] * constants.SMART_JOYSTICK_SCALE,
                               axes[1] * constants.SMART_JOYSTICK_SCALE,
                               axes[2] * constants.SMART_JOYSTICK_SCALE * constants.SMART_JOYSTICK_Z_SCALE])
            yaw = yaw_quat(np.array(self.robot_orientation_w, dtype=np.float32))
            world = transform_points(offset[np.newaxis], np.zeros((1, 3)), yaw[np.newaxis])[0]
            candidate = (np.array(self.robot_pos_w) + world).tolist()
            if self.prev_smart_joystick_goal == [0.0, 0.0, 0.0]:
                self.smart_joystick_goal = candidate
            else:
                a = constants.SMART_JOYSTICK_FILTER_ALPHA
                self.smart_joystick_goal = (a * np.array(candidate) +
                                            (1.0 - a) * np.array(self.prev_smart_joystick_goal)).tolist()
            self.prev_smart_joystick_goal = list(self.smart_joystick_goal)
            self._publish_goal(self.smart_joystick_goal)

    def _publish_goal(self, goal):
        if goal is None:
            return
        msg = PoseStamped()
        msg.header.stamp = Time(seconds=float(self.robot_odom_time)).to_msg()
        msg.header.frame_id = self.map_frame_id or 'odom'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, goal)
        msg.pose.orientation.w = 1.0
        self.goal_pose_publisher.publish(msg)

    def _publish_moving_goal(self):
        if self.robot_pos_w is None or self.robot_orientation_w is None:
            return
        yaw = yaw_quat(np.array(self.robot_orientation_w, dtype=np.float32))
        goal = transform_points(np.array(self.moving_goal_delta)[np.newaxis],
                                np.array(self.robot_pos_w)[np.newaxis], yaw[np.newaxis])[0]
        self._publish_goal(goal.tolist())
        self.moving_goal_delta = [0.0, 0.0, 0.0]

    def _reset_smart_joystick_goal(self):
        self.smart_joystick_goal = [0.0, 0.0, 0.0]
        self.prev_smart_joystick_goal = [0.0, 0.0, 0.0]

    @staticmethod
    def _button(msg, index):
        return index < len(msg.buttons) and bool(msg.buttons[index])

    @classmethod
    def _moving_xyz_with_buttons(cls, msg, scale=1.0):
        b = lambda index: cls._button(msg, index)
        return (scale * (b(constants.BUTTON_FORWARD) - b(constants.BUTTON_BACKWARD)),
                scale * (b(constants.BUTTON_LEFT) - b(constants.BUTTON_RIGHT)),
                scale / 5.0 * (b(constants.BUTTON_UP) - b(constants.BUTTON_DOWN)))

    def _check_goal_reached(self, target, position):
        if target is None or position is None:
            return True
        return np.linalg.norm(np.array(target[:2]) - np.array(position[:2])) <= self.arrive_goal_threshold

    def _check_near_goal(self, target, position):
        if target is None or position is None:
            return True
        threshold = self.arrive_goal_threshold * constants.NEAR_GOAL_THRESHOLD_MULTIPLIER
        return np.linalg.norm(np.array(target[:2]) - np.array(position[:2])) <= threshold

    @staticmethod
    def convert_vel_frame(vector, orientation_w):
        rotation = R.from_quat([orientation_w[1], orientation_w[2],
                                orientation_w[3], orientation_w[0]])
        return rotation.inv().apply(np.asarray(vector)).tolist()

    @staticmethod
    def projected_gravity_vector(orientation_w):
        gravity = NavigationPolicyNode.convert_vel_frame(
            [0.0, 0.0, -constants.GRAVITY_MAGNITUDE], orientation_w)
        return (np.asarray(gravity) / (np.linalg.norm(gravity) + 1e-6)).tolist()


def main(args=None):
    rclpy.init(args=args)
    node = NavigationPolicyNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
