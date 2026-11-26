#!/usr/bin/env python3
"""
Model robot untuk RViz: robot_state_publisher (URDF) + joint_state_publisher.

Bisa dipakai mandiri (mis. cek tampilan model tanpa hardware):
    ros2 launch guide_robot_nav robot_model.launch.py
Di robot nyata biasanya dipanggil dari robot_real.launch.py (use_model:=true).
Sudut servo kamera diambil dari /camera_servo/joint_states (node camera_servo).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory('guide_robot_nav'),
                              'urdf', 'guide_robot.urdf.xacro')
    args = {
        'lidar_x': '0.10', 'lidar_y': '0.0', 'lidar_z': '0.11', 'lidar_yaw': '0.0',
    }
    decls = [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
    decls.append(DeclareLaunchArgument('use_sim_time', default_value='false'))

    cmd = [FindExecutable(name='xacro'), ' ', xacro_file]
    for k in args:
        cmd += [f' {k}:=', LaunchConfiguration(k)]
    robot_description = ParameterValue(Command(cmd), value_type=str)
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription(decls + [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description,
                          'use_sim_time': use_sim_time}]),
        # Menggabungkan sudut servo dari camera_servo; joint lain (roda) default 0.
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             name='joint_state_publisher', output='screen',
             parameters=[{'source_list': ['/camera_servo/joint_states'],
                          'rate': 20,
                          'use_sim_time': use_sim_time}]),
    ])
