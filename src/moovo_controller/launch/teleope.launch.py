#!/usr/bin/env python3
# config:utf-8
# パスの検索時に使用するクラス
import os
# パッケージのinstall/shareディレクトリのパス検索クラス
from ament_index_python.packages import get_package_share_directory
# ノードの実行情報を記述するクラス($ ros2 runコマンドに相当)
from launch_ros.actions import Node
# 引数に渡したノード実行情報を実行するクラス
from launch import LaunchDescription

# launch起動時に使用される関数の宣言(名前変更不可)
def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('moovo_controller'), 'config')

    # joy_node
    joy_node = Node(
        package = 'joy',
        executable = 'joy_node',
        name = 'joy_node',
        parameters = [{
            'dev': '/dev/input/js0',
            'deadzone': 0.1,
            'autorepeat_rate': 10.0,
        }],
    )

    # teleop_twist_joyパラメータファイル
    teleop_params = os.path.join(config_dir, 'teleop_twist_joy_params.yaml' )

    # teleop_twist_joy ノード設定
    teleop_twist_joy_node = Node(
        package = 'teleop_twist_joy',
        executable = 'teleop_node',
        name = 'teleop_twist_joy_node',
        parameters = [ teleop_params,
                    {'publish_stamped_twist': True}  ],
        remappings = [
            ('/cmd_vel', '/cmd_vel_teleop'),
        ]
    )

    #crawler_teleop用
    #dy_node = Node(
    #    package='dy_vel',
    #    executable='dy_vel',
    #    output='screen',
    #)

    motor_selecter = Node(
        package='motor_selecter',
        executable='motor_selecter',
        name='motor_selecter',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'auto_mode_button': 3  # Bボタン (ELECOM)
        }],
    )

    dy_node = Node(
        package='dy_vel',
        executable='dy_vel',
        name='dy_vel_node',
        output='screen',
        parameters=[{
            'use_sim_time': False,
        }],
    )


    ld = LaunchDescription()
    ld.add_action( joy_node )
    ld.add_action( teleop_twist_joy_node )
    #crawler_teleop用
    #ld.add_action(dy_node)
    ld.add_action(motor_selecter)
    ld.add_action(dy_node)

    return ld

