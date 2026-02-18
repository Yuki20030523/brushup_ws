#!/usr/bin/env python3
# config:utf-8
"""Launch the trobot node with default configuration."""
import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch_ros.event_handlers import OnStateTransition
from launch.actions import EmitEvent
from launch.events import matches_action
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
from launch.actions import LogInfo
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource,PythonLaunchDescriptionSource
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    config_directory = os.path.join(get_package_share_directory( 'robot_controller' ), 'config' )

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        parameters = [{
            'dev': '/dev/input/js0',
            'deadzone': 0.1,
            'autorepeat_rate': 10.0,
        }],
    )

    teleop_twist_joy_params = os.path.join(config_directory, 'teleop_twist_joy_params.yaml')

    teleope_twist_joy_node = Node(
        package = 'teleop_twist_joy',
        executable = 'teleop_node',
        #name = 'teleop_twist_joy_node',
        parameters = []
    )

    dy_node = Node(
        package='dy_vel',
        executable='dy_vel',
        output='screen',
    )

    ld = LaunchDescription()

    # dynamixel ノード起動
    ld.add_action(joy_node)
    ld.add_action(teleope_twist_joy_node)
    ld.add_action(dy_node)

    return ld
