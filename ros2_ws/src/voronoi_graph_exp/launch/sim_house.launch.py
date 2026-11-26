#!/usr/bin/env python3
"""
Simulasi Gazebo: rumah AWS Small House + ROBOT PEMANDU ANDA (URDF guide_robot.urdf.xacro, sim:=true).

Robot sama dengan real: rangka 45 cm, tiang 125 cm, monitor, lidar URG, 2 roda + roda gila, IMU.
Lalu: scan_body_filter -> /scan_filtered, collision_monitor (pengaman lidar) sebelum motor, sama seperti robot nyata.

  ros2 launch voronoi_graph_exp sim_house.launch.py                # dengan jendela Gazebo
  ros2 launch voronoi_graph_exp sim_house.launch.py gui:=false     # tanpa jendela (uji otomatis)
  ros2 launch voronoi_graph_exp sim_house.launch.py orang:=0       # tanpa orang berjalan (bawaan: 2 orang)
Lalu: ros2 launch voronoi_graph_exp nav2_house.launch.py planner:=voronoi controller:=mppi
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from voronoi_graph_exp.orang import buat_dunia


def _dunia(context):
    """Dunia rumah + N orang berjalan (tampilan kinematik + tubuh lidar tak terlihat), lalu gzserver + penggerak."""
    house_pkg = get_package_share_directory('aws_robomaker_small_house_world')
    gazebo_ros = get_package_share_directory('gazebo_ros')
    n = int(LaunchConfiguration('orang').perform(context))
    teks = open(os.path.join(house_pkg, 'worlds', 'small_house.world')).read()
    os.makedirs('/tmp/voronoi_graph_exp', exist_ok=True)
    world = f'/tmp/voronoi_graph_exp/house_{n}orang_{os.getpid()}.world'
    open(world, 'w').write(buat_dunia(teks, n))
    acts = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world}.items())]
    if n > 0:
        acts.append(Node(package='voronoi_graph_exp', executable='orang_node', name='orang_node', output='screen',
                         parameters=[{'use_sim_time': True, 'jumlah': n}]))
    return acts


def generate_launch_description():
    robot_pkg = get_package_share_directory('guide_robot_nav')          # model robot & pengaman: milik robot real
    house_pkg = get_package_share_directory('aws_robomaker_small_house_world')

    xacro_file = os.path.join(robot_pkg, 'urdf', 'guide_robot.urdf.xacro')
    cm_cfg = os.path.join(robot_pkg, 'config', 'collision_monitor.yaml')
    sim_time = {'use_sim_time': True}

    model_path = os.environ.get('GAZEBO_MODEL_PATH', '') + ':' + os.path.join(house_pkg, 'models')
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file, ' sim:=true']), value_type=str)

    spawn_robot = Node(
        package='gazebo_ros', executable='spawn_entity.py', name='spawn_guide_robot', output='screen',
        arguments=['-topic', 'robot_description', '-entity', 'guide_robot',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'), '-z', '0.03',
                   '-Y', LaunchConfiguration('yaw')])

    args = [
        DeclareLaunchArgument('gui', default_value='true', description='Tampilkan jendela Gazebo'),
        DeclareLaunchArgument('orang', default_value='2', description='Jumlah orang berjalan (0, 1, atau 2)'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
    ]
    return LaunchDescription(args + [
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', model_path),
        OpaqueFunction(function=_dunia),
        # Jendela dibuka SETELAH robot di-spawn, dengan gzclient LANGSUNG (lingkungan apa adanya).
        # gzclient.launch.py bawaan gazebo_ros menimpa GAZEBO_RESOURCE/PLUGIN_PATH sehingga di dunia AWS
        # gzclient crash ("Assertion px != 0", kamera GUI null); pemanggilan langsung terbukti stabil.
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_robot,
            on_exit=[TimerAction(period=5.0, actions=[ExecuteProcess(
                cmd=['gzclient', '--gui-client-plugin=libgazebo_ros_eol_gui.so'], output='screen',
                # tanpa internet gzclient menunggu basis data model online; kosongkan agar langsung buka
                additional_env={'GAZEBO_MODEL_DATABASE_URI': '',
                               # media bawaan Gazebo (walk.dae aktor, shader) harus ikut di jalur resource
                               'GAZEBO_RESOURCE_PATH': ':'.join(
                                   [os.environ.get('GAZEBO_RESOURCE_PATH', ''), '/usr/share/gazebo-11']).strip(':')},
                condition=IfCondition(LaunchConfiguration('gui')))])])),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description, **sim_time}]),
        TimerAction(period=4.0, actions=[spawn_robot]),
        Node(package='guide_robot_nav', executable='scan_body_filter', name='scan_body_filter',
             output='screen', parameters=[sim_time]),
        Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
             output='screen', parameters=[cm_cfg, sim_time]),
        TimerAction(period=8.0, actions=[Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_safety', output='screen',
            parameters=[{'autostart': True, 'node_names': ['collision_monitor'], **sim_time}])]),
    ])
