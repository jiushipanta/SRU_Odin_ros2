import argparse

import numpy as np

from sru_nav_go2.navigation_policy_node import NavigationPolicyNode
from sru_nav_go2.waypoint_manager import WaypointManager
from sru_nav_go2.waypoint_runner import build_config, parse_inline_waypoints


class Logger:
    def info(self, _message):
        pass

    def warn(self, _message):
        pass


def test_velocity_frame_rotation():
    # 90-degree yaw: world +Y is robot +X.
    q_wxyz = [np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5)]
    actual = NavigationPolicyNode.convert_vel_frame([0.0, 1.0, 0.0], q_wxyz)
    np.testing.assert_allclose(actual, [1.0, 0.0, 0.0], atol=1e-6)


def test_waypoint_manager_round_trip():
    manager = WaypointManager(Logger())
    manager.record_waypoint([1.0, 2.0, 0.0])
    manager.record_waypoint([3.0, 4.0, 0.0])
    assert manager.start_home_waypoint_sequence()
    assert manager.get_next_waypoint_home() == [3.0, 4.0, 0.0]
    assert manager.get_next_waypoint_home() == [1.0, 2.0, 0.0]


def test_inline_waypoint_config_overrides():
    args = argparse.Namespace(file=None, waypoints='1,2 3,4,0.5', frame_id='map',
                              timeout=12.0, arrive_threshold=0.4, return_home=False)
    config = build_config(args)
    assert config['waypoints'] == [[1.0, 2.0, 0.0], [3.0, 4.0, 0.5]]
    assert config['frame_id'] == 'map'
    assert config['per_goal_timeout'] == 12.0
    assert not config['return_home']
    assert parse_inline_waypoints('') == []
