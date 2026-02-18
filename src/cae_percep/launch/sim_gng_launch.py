#!/usr/bin/env python3
# config:utf-8
from os.path import join
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_prefix = get_package_share_directory('cae_percep')
    gng_node = Node(
        package='cae_percep',
        executable='cae_percep',
        remappings=[('/cmd_vel_auto', '/cmd_vel')],
        parameters=[
            join(pkg_prefix, 'config/sim_parameter.yaml')
        ],
        prefix="xterm -e",
        #output='screen',
        #parameters=[
        #    join(pkg_prefix, 'config/sim_parameter.yaml'),
        #    {'use_sim_time': True}
        #]
    )
    # use_tf
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', join(pkg_prefix, 'rviz/test.rviz')],
        parameters=[
            {'use_sim_time': True}
        ]
    )

    # body_basefootprint_tf2 = Node(
    #     package = 'tf2_ros',
    #     executable = 'static_transform_publisher',
    #     name = 'map_odom_tf2',
    #     # arguments=[ 
    #     #     '--x', '0.0', '--y', '0', '--z', '0.0', 
    #     #     '--yaw', '0', '--pitch', '0', '--roll', '0', 
    #     #     '--frame-id', 'map', '--child-frame-id', 'odom', '--period_in_ms'
    #     # ],
    #     arguments=["0", "0", "1.24", "6.0", "-83.0", "176.0", "body", "livox_frame_192_168_0_10"],
    # )

    # gng_node128 = Node(
    #     package='gng_livox',
    #     namespace='livox128',
    #     executable='gng_livox',
    #     output='screen',
    #     parameters=[
    #         join(pkg_prefix, 'config/oic_parameter128.yaml')
    #     ]

    #     remappings=[
    #     ('/gng_node', '/livox128/gng_node'),
    #     ('/gng_edge', '/livox128/gng_edge'),
    #     ]
    # )

    ld = LaunchDescription()
    # ld.add_action(body_basefootprint_tf2)
    ld.add_action(gng_node)
    # ld.add_action(rviz2_node)# use_tf
    #ld.add_action(gng_node128)
    return ld