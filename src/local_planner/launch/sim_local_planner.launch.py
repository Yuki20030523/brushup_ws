#!/usr/bin/env python3
# config:utf-8
"""Launch the trobot node with default configuration."""
# パスの検索時に使用するクラス
import os
from os.path import join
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

from launch import LaunchDescription
from launch_ros.actions import Node
def generate_launch_description():
    pkg_prefix = get_package_share_directory('local_planner')

    gng_node = Node(
        package='local_planner',    
        executable='local_planner',
        remappings=[('/cmd_vel_auto', '/cmd_vel')],
        parameters=[
            join(pkg_prefix, 'config/parameter_sim.yaml')
        ],
        prefix="xterm -e",
        #prefix="gnome-terminal -- gdb - ex run --args",
        #output='screen',
    )

    ld = LaunchDescription()
    ld.add_action(gng_node)
    
    return ld
