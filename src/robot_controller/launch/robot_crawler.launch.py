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
    livox_bringup_dir = os.path.join(get_package_share_directory('livox_ros_driver2'))
    livox_launch_file = os.path.join(livox_bringup_dir,'launch_ROS2', 'rviz_MID360_launch.py')
    fastlio_atc_bringup_dir = os.path.join(get_package_share_directory('cae_percep'))
    fastlio_atc_launch_file = os.path.join(fastlio_atc_bringup_dir,'launch', 'fastlio_atc_launch.py')

    # rviz_config_dir = os.path.join(
    #         get_package_share_directory('robot_controller'),
    #         'config',
    #         'config_livox.rviz')

    dy_node = Node(
        package='dy_vel',    
        executable='dy_vel',
        output='screen'
    )


    livox_launch_include = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(livox_launch_file),
    )


    fastlio_atc_launch_include = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(fastlio_atc_launch_file),
    )


    ld = LaunchDescription()
    ld.add_action(livox_launch_include)         #livox launch
    ld.add_action(fastlio_atc_launch_include)   #fastlio_atc launch
    ld.add_action(dy_node)                      #dynamic velocity publisher
    return ld
