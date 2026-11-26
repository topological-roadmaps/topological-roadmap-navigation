#!/usr/bin/env python3
"""
Launch file untuk Pemetaan (SLAM Mapping) Mode Real Robot.
Menggunakan slam_toolbox (Async SLAM) + RViz2 dengan konfigurasi mapping.rviz.
Pastikan robot_real.launch.py sudah berjalan di terminal lain terlebih dahulu.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('guide_robot_nav')
    rviz_config_path = os.path.join(pkg_share, 'config', 'mapping.rviz')

    open_rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Buka RViz2 secara otomatis untuk visualisasi mapping'
    )

    open_rviz = LaunchConfiguration('rviz')

    # Node SLAM Toolbox (Asynchronous)
    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'odom_frame': 'odom',
            'map_frame': 'map',
            'base_frame': 'base_footprint',
            'scan_topic': '/scan_filtered',  # badan robot sudah dibuang oleh scan_body_filter
            'mode': 'mapping',
            'resolution': 0.05,
            'max_laser_range': 5.5,
            'min_laser_range': 0.05,
            'minimum_time_interval': 0.05,
            'transform_timeout': 0.5,
            'transform_publish_period': 0.03,
            'map_update_interval': 1.5,
            'scan_buffer_size': 25,
            'scan_buffer_maximum_scan_distance': 10.0,
            'tf_buffer_duration': 30.0,
            'stack_size_to_use': 40000000,
            'enable_interactive_mode': False,
            # URG-04LX: 5,6 m, 10 Hz, 0,35 deg. Scan lebih rapat (bawaan 0,5 m/0,5 rad terlalu jarang)
            'minimum_travel_distance': 0.15,
            'minimum_travel_heading': 0.15,
            'do_loop_closing': True,
            'loop_match_minimum_response_coarse': 0.40,
            'loop_match_minimum_response_fine': 0.50,
            # disamakan dengan GUI laptop (ltc_mapping_gui/config/slam_robot.yaml, sudah diuji)
            'use_response_expansion': True,
            'min_pass_through': 4,          # sinar tunggal tidak lagi menggambar garis menembus dinding
            'angle_variance_penalty': 0.5,
            'distance_variance_penalty': 0.3,
            'scan_queue_size': 30,
        }]
    )

    # Node RViz2 dengan file mapping.rviz yang dioptimasi
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(open_rviz),
        arguments=['-d', rviz_config_path],
        additional_env={
            'vblank_mode': '0',
            'QT_ACCESSIBILITY': '0',
            'QT_IM_MODULE': '',
            'QT_QPA_PLATFORM': 'xcb',
            '__NV_PRIME_RENDER_OFFLOAD': '1',
            '__GLX_VENDOR_LIBRARY_NAME': 'nvidia',
        },
        parameters=[{'use_sim_time': False}]
    )

    return LaunchDescription([
        open_rviz_arg,
        slam_node,
        rviz_node
    ])
