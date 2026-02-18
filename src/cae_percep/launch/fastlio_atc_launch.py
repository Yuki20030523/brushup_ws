#!/usr/bin/env python3
# config:utf-8
from os.path import join
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import launch
import subprocess
import os
from launch.actions import IncludeLaunchDescription, ExecuteProcess, RegisterEventHandler, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnProcessExit, OnShutdown

def generate_launch_description():


    pkg_prefix = get_package_share_directory('cae_percep')
    gng_node = Node(
        package='cae_percep',
        executable='cae_percep',
        # output='screen',
        # prefix="gnome-terminal -- bash -c 'ros2 run cae_percep cae_percep; exec bash'",
        prefix="xterm -hold -e",
        parameters=[
            join(pkg_prefix, 'config/oic_parameter_fastlio.yaml'),
            {'use_sim_time': True}
        ]
    )

    # Pythonスクリプト (plot_atc_realtime.py) をノードとして起動する設定
    plotter_node = Node(
        package='cae_percep',  # Pythonスクリプトがこのパッケージのscriptsディレクトリにあると仮定
        executable='plot_atc_realtime.py', # 実行するスクリプト名
        name='atc_time_plotter_node', # Pythonスクリプト内で定義したノード名と合わせる
        output='screen', # ログをターミナルに出力
        # prefix="xterm -e", # 必要であれば別ターミナルで起動
    )


    # use_tf
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', join(pkg_prefix, 'rviz/mlatc.rviz')],
        parameters=[
            # {'use_sim_time': True}
        ]
    )

    rotbody_mapbody = Node(
        package = 'tf2_ros',
        executable = 'static_transform_publisher',
        name = 'rotbody_mapbody_tf2',
        # arguments=["0.0", "0", "-0.62", "0.0", "0", "0.0", "rot_body", "map_body"],
        # arguments=["0", "0", "0.0", "0.0", "0.0", "0.0", "body", "base_link"],
        # arguments=["0.0", "0.0", "-1.24", "0.0", "0.0", "0.0", "body", "map_body"], #119
        # arguments=["0.0", "0.0", "-1.24", "0.0", "0.0", "0.0", "body", "map_body"], #128
        # arguments=["0.0", "0", "0.0", "0.0", "-0.785398163397448", "0.0", "body", "map_body"],   #ozaki
        # arguments=["-1.24", "0", "0.0", "0.0", "-1.5707963267949", "3.14159265358979", "body", "map_body"], #fujisawa
        # arguments=[
        #     '--x', '0.0', '--y', '0', '--z', '-0.62',
        #     '--roll', '0.0', '--pitch', '0', '--yaw', '0.0',
        #     '--frame-id', 'rot_body', '--child-frame-id', 'map_body'
        # ]#moovo
        arguments=[
            '--x', '0.0', '--y', '0', '--z', '-0.62',
            '--roll', '0.0', '--pitch', '0', '--yaw', '0.0',
            '--frame-id', 'rot_body', '--child-frame-id', 'map_body'
        ]
    )

    body_rotbody = Node(
        package = 'tf2_ros',
        executable = 'static_transform_publisher',
        name = 'body_rotbody_tf2',
        # arguments=["0", "0", "0.0", "0.0", "0.0", "0.0", "body", "base_link"],
        # arguments=["0.0", "0", "0.0", "0.0", "-0.17", "0.0", "body", "map_body"], #128
        # arguments=["0.0", "0", "0.0", "0.0", "-1.6929693744345", "0.0", "body", "map_body"], #119
        # arguments=["0.0", "0", "0.0", "0.0", "-1.13446", "0.0", "body", "rot_body"],  #ozaki
        # arguments=["-1.24", "0", "0.0", "0.0", "-1.5707963267949", "3.14159265358979", "body", "map_body"], #fujisawa
        # arguments=[
        #     '--x', '0.0', '--y', '0', '--z', '0.0',
        #     '--roll', '0.0', '--pitch', '-1.13446', '--yaw', '0.0',
        #     '--frame-id', 'body', '--child-frame-id', 'rot_body'
        # ] #moovo
        arguments=[
            '--x', '0.0', '--y', '0', '--z', '0.0',
            '--roll', '0.0', '--pitch', '-1.13446', '--yaw', '0.0',
            '--frame-id', 'body', '--child-frame-id', 'rot_body'
        ]
    )

    map_camerainit = Node(
        package = 'tf2_ros',
        executable = 'static_transform_publisher',
        name = 'camerainit_world_footprint_tf2',
        # arguments=["0", "0", "0.0", "0.0", "-0.17", "0.0", "camera_init", "map"], #128
        # arguments=["0.0", "0", "0.0", "0.0", "-1.6929693744345", "0.0", "camera_init", "map"], #119
        # arguments=["0.0", "0.0", "0.62", "0.0", "1.13446", "0.0", "map", "camera_init"], # ozaki
        # arguments=["-1.24", "0.0", "0.0", "0.0", "-1.6929693744345", "3.14159265358979", "camera_init", "map"],  #fujisawa
        # arguments=[
        #     '--x', '0.0', '--y', '0.0', '--z', '0.62',
        #     '--roll', '0.0', '--pitch', '1.13446', '--yaw', '0.0',
        #     '--frame-id', 'map', '--child-frame-id', 'camera_init'
        # ] #moovo
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', '0.62',
            '--roll', '0.0', '--pitch', '3.141592653589793', '--yaw', '0.0',
            '--frame-id', 'map', '--child-frame-id', 'camera_init'
        ]
    )

    fastlio_launch_share_dir = get_package_share_directory("fast_lio")

    fast_launch = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource([fastlio_launch_share_dir + "/launch/mapping_mid360.launch.py"]),
    )

    ld = LaunchDescription()
    ld.add_action(fast_launch)
    ld.add_action(map_camerainit)
    ld.add_action(body_rotbody)
    ld.add_action(rotbody_mapbody)
    ld.add_action(gng_node)
    ld.add_action(rviz2_node)# use_tf
    # ld.add_action(plotter_node)  # ATC処理時間リアルタイム描画グラフ
    return ld