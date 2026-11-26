#!/usr/bin/env python3
"""Simulasi Gazebo: dunia LOBBY + robot pemandu (URDF guide_robot) + orang berjalan beranimasi + pengaman lidar.

  ros2 launch lobby_sim lobby.launch.py                 # jendela Gazebo, 8 orang
  ros2 launch lobby_sim lobby.launch.py gui:=false orang:=5
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from lobby_sim.dunia import buat_dunia


def _dunia(context):
    share = get_package_share_directory('lobby_sim')
    n = int(LaunchConfiguration('orang').perform(context))
    teks = open(os.path.join(share, 'worlds', 'lobby.world')).read()
    os.makedirs('/tmp/lobby_sim', exist_ok=True)
    world = f'/tmp/lobby_sim/lobby_{n}orang_{os.getpid()}.world'
    open(world, 'w').write(buat_dunia(teks, n, (lambda k: 'rekam' if k == 'rekam' else k == 'true')(LaunchConfiguration('kamera').perform(context))))
    acts = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world}.items())]
    if n > 0:
        acts.append(Node(package='lobby_sim', executable='orang_node', name='orang_node', output='screen',
                         parameters=[{'use_sim_time': True, 'jumlah': n,
                                      'bereaksi': LaunchConfiguration('bereaksi').perform(context).lower() == 'true',
                                      'fase_awal_s': float(LaunchConfiguration('fase_awal_s').perform(context))}]))
    return acts


def generate_launch_description():
    share = get_package_share_directory('lobby_sim')
    robot_pkg = get_package_share_directory('guide_robot_nav')
    sim_time = {'use_sim_time': True}
    model_path = os.environ.get('GAZEBO_MODEL_PATH', '') + ':' + os.path.join(share, 'models')
    robot_description = ParameterValue(Command([FindExecutable(name='xacro'), ' ',
                                                os.path.join(robot_pkg, 'urdf', 'guide_robot.urdf.xacro'), ' sim:=true']), value_type=str)
    spawn_robot = Node(package='gazebo_ros', executable='spawn_entity.py', name='spawn_guide_robot', output='screen',
                       arguments=['-topic', 'robot_description', '-entity', 'guide_robot', '-x', LaunchConfiguration('x'),
                                  '-y', LaunchConfiguration('y'), '-z', '0.03', '-Y', LaunchConfiguration('yaw')])
    args = [DeclareLaunchArgument('gui', default_value='true'), DeclareLaunchArgument('orang', default_value='8'),
            DeclareLaunchArgument('kamera', default_value='false', description='kamera virtual /cam/atas, /cam/serong'),
            DeclareLaunchArgument('bereaksi', default_value='true', description='true = pejalan reaktif (perilaku lama); false = tidak bereaksi, jadwal identik, layanan /reset_orang'),
            DeclareLaunchArgument('fase_awal_s', default_value='0.0', description='fase jadwal pejalan (detik) saat reset; hanya bila bereaksi:=false'),
            DeclareLaunchArgument('x', default_value='0.0'), DeclareLaunchArgument('y', default_value='-6.4'),
            DeclareLaunchArgument('yaw', default_value='1.5708')]
    return LaunchDescription(args + [
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', model_path),
        OpaqueFunction(function=_dunia),
        RegisterEventHandler(OnProcessExit(target_action=spawn_robot, on_exit=[TimerAction(period=5.0, actions=[ExecuteProcess(
            cmd=['gzclient', '--gui-client-plugin=libgazebo_ros_eol_gui.so'], output='screen',
            additional_env={'GAZEBO_MODEL_DATABASE_URI': '',
                            'GAZEBO_RESOURCE_PATH': ':'.join([os.environ.get('GAZEBO_RESOURCE_PATH', ''), '/usr/share/gazebo-11']).strip(':')},
            condition=IfCondition(LaunchConfiguration('gui')))])])),
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description, **sim_time}]),
        TimerAction(period=4.0, actions=[spawn_robot]),
        Node(package='guide_robot_nav', executable='scan_body_filter', name='scan_body_filter', output='screen', parameters=[sim_time]),
        Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor', output='screen',
             parameters=[os.path.join(robot_pkg, 'config', 'collision_monitor.yaml'), sim_time]),
        TimerAction(period=8.0, actions=[Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                                              name='lifecycle_manager_safety', output='screen',
                                              parameters=[{'autostart': True, 'node_names': ['collision_monitor'], **sim_time}])]),
    ])
