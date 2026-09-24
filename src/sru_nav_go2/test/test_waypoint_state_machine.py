import rclpy
from nav_msgs.msg import Odometry

from sru_nav_go2.waypoint_runner import DEFAULTS, WaypointRunner


def odom_at(x, y, z=0.0):
    message = Odometry()
    message.pose.pose.position.x = x
    message.pose.pose.position.y = y
    message.pose.pose.position.z = z
    return message


def test_timer_state_machine_reaches_goal_without_blocking():
    rclpy.init()
    config = dict(DEFAULTS)
    config.update({
        'waypoints': [[1.0, 0.0, 0.0]],
        'return_home': False,
        'settle_time': 0.01,
        'stuck_window': 100.0,
        'per_goal_timeout': 100.0,
        'republish_interval': 0.0,
    })
    node = WaypointRunner(config)
    try:
        node._odom_callback(odom_at(0.0, 0.0))
        node._tick()
        assert node.state == 'start_delay'
        node.state_started -= 1.0
        node._tick()
        assert node.state == 'tracking'
        node._odom_callback(odom_at(1.0, 0.0))
        node._tick()
        assert node.within_since is not None
        node.within_since -= 0.1
        node._tick()
        assert node.done
        assert node.results[0][3] == 'arrived'
    finally:
        node.destroy_node()
        rclpy.shutdown()
