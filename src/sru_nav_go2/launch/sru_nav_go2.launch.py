"""Launch the SRU controller, optional joystick, and Odin1 static transform."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory('sru_nav_go2')
    config_file = os.path.join(package_share, 'config', 'sru_nav.yaml')
    require_joystick = LaunchConfiguration('require_joystick')

    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=config_file),
        DeclareLaunchArgument('start_joy', default_value='true'),
        DeclareLaunchArgument('publish_static_tf', default_value='true'),
        DeclareLaunchArgument('require_joystick', default_value='true'),
        DeclareLaunchArgument('joy_device_id', default_value='0'),
        DeclareLaunchArgument('tf_x', default_value='0.25'),
        DeclareLaunchArgument('tf_y', default_value='0.0'),
        DeclareLaunchArgument('tf_z', default_value='0.18'),
        DeclareLaunchArgument('tf_roll', default_value='0.0'),
        DeclareLaunchArgument('tf_pitch', default_value='0.349'),
        DeclareLaunchArgument('tf_yaw', default_value='0.0'),
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('start_joy')),
            parameters=[{'device_id': ParameterValue(
                LaunchConfiguration('joy_device_id'), value_type=int)}],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='odin1_static_tf',
            output='screen',
            condition=IfCondition(LaunchConfiguration('publish_static_tf')),
            arguments=[
                '--x', LaunchConfiguration('tf_x'),
                '--y', LaunchConfiguration('tf_y'),
                '--z', LaunchConfiguration('tf_z'),
                '--roll', LaunchConfiguration('tf_roll'),
                '--pitch', LaunchConfiguration('tf_pitch'),
                '--yaw', LaunchConfiguration('tf_yaw'),
                '--frame-id', 'base_link',
                '--child-frame-id', 'odin1_base_link',
            ],
        ),
        Node(
            package='sru_nav_go2',
            executable='sru_nav_node',
            name='sru_nav_node',
            output='screen',
            parameters=[
                LaunchConfiguration('config_file'),
                {'require_joystick': ParameterValue(require_joystick, value_type=bool)},
            ],
        ),
    ])
