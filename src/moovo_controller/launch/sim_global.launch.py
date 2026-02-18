#!/usr/bin/env python3
# config:utf-8
"""Launch the trobot node with default configuration."""
# パスの検索時に使用するクラス
import os
# パッケージのinstall/shareディレクトリのパス検索クラス
from ament_index_python.packages import get_package_share_directory
# ノードの実行情報を記述するクラス($ ros2 runコマンドに相当)
from launch_ros.actions import Node
# 引数に渡したノード実行情報を実行するクラス
from launch import LaunchDescription
# ライフサイクルノードの実行情報を記述するクラス
from launch_ros.actions import LifecycleNode
# イベントハンドラーの宣言を記述するクラス
from launch.actions import RegisterEventHandler
# イベントハンドラーの発動条件を記述するクラス
from launch.event_handlers import OnProcessStart
from launch_ros.event_handlers import OnStateTransition
# イベントを記述するクラス
from launch.actions import EmitEvent
from launch.events import matches_action
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
# ログを出力をするクラス
from launch.actions import LogInfo
# 他のlaunchファイルを再利用する際に使用するクラス
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource,PythonLaunchDescriptionSource


def generate_launch_description():
    # livox_bringup_dir = os.path.join(get_package_share_directory('livox_ros_driver2'))
    # livox_launch_file = os.path.join(livox_bringup_dir,'launch_ROS2', 'rviz_MID360_launch.py')

    # fastlio_bringup_dir = os.path.join(get_package_share_directory('fast_lio'))
    # fastlio_launch_file = os.path.join(fastlio_bringup_dir,'launch', 'mapping_mid360.launch.py')

    gng_bringup_dir = os.path.join(get_package_share_directory('local_planner'))
    gng_launch_file = os.path.join(gng_bringup_dir,'launch', 'sim_local_planner.launch.py')

    atc_bringup_dir = os.path.join(get_package_share_directory('cae_percep'))
    atc_launch_file = os.path.join(atc_bringup_dir,'launch', 'sim_gng_launch.py')

    rviz_config_dir = os.path.join(
        get_package_share_directory('moovo_controller'), 
        'config', 'config_livox.rviz'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_dir],
    )

    dy_node = Node(
        package='dy_vel',    
        executable='dy_vel',
        output='screen'
    )

    map_camerainit = Node(
        package ='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_camera_init',
        arguments=["0.0", "0.0", "0.48", "3.141592653589", "3.10668606854990", "0.0", "map", "camera_init"],
    )

    body_rotbody = Node(
        package ='tf2_ros',
        executable='static_transform_publisher',
        name='body_to_rotbody',
        arguments=["0.0", "0", "0.0", "3.141592653589", "-3.10668606854990", "0.0", "body", "rot_body"], 
    )

    rotbody_mapbody = Node(
        package ='tf2_ros',
        executable='static_transform_publisher',
        name='rotbody_to_mapbody',
        arguments=["0.0", "0", "-0.48", "0.0", "0.0", "0.0", "rot_body", "map_body"],
    )



    ld = LaunchDescription()
    # ld.add_action(IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(livox_launch_file)
    # ))
    # ld.add_action(IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(fastlio_launch_file)
    # ))
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gng_launch_file)
    ))
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(atc_launch_file)
    ))
    ld.add_action(rviz_node)
    ld.add_action(map_camerainit)
    ld.add_action(body_rotbody)
    ld.add_action(rotbody_mapbody)

    #ld.add_action(dy_node) #dynamic velocity publisher #move to teleop
    
    return ld
