#!/usr/bin/env python3
"""
Launch file untuk menjalankan Robot Pemandu dalam MODE REAL (Robot Nyata).
Menjalankan:
1. arduino_bridge (menghubungkan Arduino Mega ke ROS 2 untuk motor, encoder odometry, IMU, & services)
2. urg_node (driver LiDAR Hokuyo URG 2D -> topic /scan)
3. Static TF publisher (base_footprint -> base_link -> base_scan & imu_link)
4. Set use_sim_time = False untuk robot nyata
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arduino_by_id = '/dev/serial/by-id/usb-Arduino__www.arduino.cc__0042_8573332373935101D0C1-if00'
    default_arduino_port = arduino_by_id if os.path.exists(arduino_by_id) else '/dev/ttyACM0'

    lidar_by_id = '/dev/serial/by-id/usb-Hokuyo_Data_Flex_for_USB_URG-Series_USB_Driver-if00'
    default_lidar_port = lidar_by_id if os.path.exists(lidar_by_id) else '/dev/ttyACM1'

    port_arg = DeclareLaunchArgument(
        'port',
        default_value=default_arduino_port,
        description='Port USB serial Arduino Mega 2560'
    )

    baudrate_arg = DeclareLaunchArgument(
        'baudrate',
        default_value='115200',
        description='Baud rate komunikasi serial Arduino'
    )

    publish_tf_arg = DeclareLaunchArgument(
        'publish_tf',
        default_value='true',
        description='Publish TF odom -> base_footprint dari odometri Arduino'
    )

    use_lidar_arg = DeclareLaunchArgument(
        'use_lidar',
        default_value='true',
        description='Aktifkan driver LiDAR Hokuyo URG 2D'
    )

    lidar_port_arg = DeclareLaunchArgument(
        'lidar_port',
        default_value=default_lidar_port,
        description='Port USB serial LiDAR Hokuyo'
    )

    linear_scale_arg = DeclareLaunchArgument(
        'linear_scale',
        default_value='1.0',
        description='Skala pengali kecepatan maju/mundur'
    )

    angular_scale_arg = DeclareLaunchArgument(
        'angular_scale',
        default_value='1.15',
        description='Skala pengali kecepatan rotasi/belok (1.15 untuk mengatasi gesekan roda riil)'
    )

    lidar_x_arg = DeclareLaunchArgument(
        'lidar_x',
        default_value='0.1',
        description='Offset posisi LiDAR sumbu X dari base_link (meter)'
    )

    lidar_y_arg = DeclareLaunchArgument(
        'lidar_y',
        default_value='0.0',
        description='Offset posisi LiDAR sumbu Y dari base_link (meter)'
    )

    lidar_z_arg = DeclareLaunchArgument(
        'lidar_z',
        default_value='0.11',
        description='Offset posisi LiDAR sumbu Z dari base_link (meter)'
    )

    lidar_yaw_arg = DeclareLaunchArgument(
        'lidar_yaw',
        default_value='0.0',
        description='Offset orientasi Yaw LiDAR dari base_link (radian)'
    )

    use_model_arg = DeclareLaunchArgument(
        'use_model',
        default_value='true',
        description='true = TF statis dari URDF (model robot tampil di RViz); false = TF statis lama'
    )

    max_wheel_arg = DeclareLaunchArgument(
        'max_wheel_speed',
        default_value='0.37',   # terukur 2026-10-12: roda maks ~86-88 rpm saat jalan terus (~0,37 m/s)
        description='Batas kecepatan roda (satuan perintah firmware). Setelah kalibrasi motor isi '
                    'dengan nilai dari motor_debug calibrate (mis. 0.36)'
    )

    use_cm_arg = DeclareLaunchArgument(
        'use_collision_monitor',
        default_value='true',
        description='true = /cmd_vel disaring collision_monitor (stop/slowdown dari lidar) -> /cmd_vel_safe -> motor'
    )

    port = LaunchConfiguration('port')
    baudrate = LaunchConfiguration('baudrate')
    publish_tf = LaunchConfiguration('publish_tf')
    use_lidar = LaunchConfiguration('use_lidar')
    lidar_port = LaunchConfiguration('lidar_port')
    linear_scale = LaunchConfiguration('linear_scale')
    angular_scale = LaunchConfiguration('angular_scale')
    lidar_x = LaunchConfiguration('lidar_x')
    lidar_y = LaunchConfiguration('lidar_y')
    lidar_z = LaunchConfiguration('lidar_z')
    lidar_yaw = LaunchConfiguration('lidar_yaw')
    use_model = LaunchConfiguration('use_model')
    use_cm = LaunchConfiguration('use_collision_monitor')
    max_wheel_speed = LaunchConfiguration('max_wheel_speed')

    # 1. Node Arduino Bridge
    arduino_bridge_node = Node(
        package='guide_robot_nav',
        executable='arduino_bridge',
        name='arduino_bridge',
        output='screen',
        condition=UnlessCondition(use_cm),
        parameters=[{
            'port': port,
            'baudrate': baudrate,
            'publish_tf': publish_tf,
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
            'imu_frame': 'imu_link',
            'linear_scale': linear_scale,
            'angular_scale': angular_scale,
            'max_wheel_speed': ParameterValue(max_wheel_speed, value_type=float),
            'use_sim_time': False
        }]
    )

    arduino_bridge_safe_node = Node(
        package='guide_robot_nav',
        executable='arduino_bridge',
        name='arduino_bridge',
        output='screen',
        remappings=[('cmd_vel', 'cmd_vel_safe')],
        condition=IfCondition(use_cm),
        parameters=[{
            'port': port,
            'baudrate': baudrate,
            'publish_tf': publish_tf,
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
            'imu_frame': 'imu_link',
            'linear_scale': linear_scale,
            'angular_scale': angular_scale,
            'max_wheel_speed': ParameterValue(max_wheel_speed, value_type=float),
            'use_sim_time': False
        }]
    )

    # 2. Node LiDAR Hokuyo URG 2D
    urg_lidar_node = Node(
        package='urg_node',
        executable='urg_node_driver',
        name='urg_node',
        output='screen',
        condition=IfCondition(use_lidar),
        parameters=[{
            'serial_port': lidar_port,
            'serial_baud': 115200,
            'laser_frame_id': 'base_scan',
            'angle_min': -2.356,  # -135 derajat
            'angle_max': 2.356,   # +135 derajat
            'publish_intensity': False,
            'publish_multiecho': False,
            'use_sim_time': False
        }]
    )

    # 3. Static TF: base_footprint -> base_link
    tf_base_footprint_to_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_base_footprint_to_base_link',
        condition=UnlessCondition(use_model),
        arguments=['--x', '0', '--y', '0', '--z', '0.04', '--yaw', '0', '--pitch', '0', '--roll', '0', '--frame-id', 'base_footprint', '--child-frame-id', 'base_link'],
        parameters=[{'use_sim_time': False}]
    )

    # 4. Static TF: base_link -> imu_link
    tf_base_link_to_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_base_link_to_imu_link',
        condition=UnlessCondition(use_model),
        arguments=['--x', '0', '--y', '0', '--z', '0.1', '--yaw', '0', '--pitch', '0', '--roll', '0', '--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
        parameters=[{'use_sim_time': False}]
    )

    # 5. Static TF: base_link -> base_scan (LiDAR)
    tf_base_link_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_base_link_to_base_scan',
        condition=IfCondition(PythonExpression(["'", use_lidar, "' == 'true' and '", use_model, "' == 'false'"])),
        arguments=[
            '--x', lidar_x,
            '--y', lidar_y,
            '--z', lidar_z,
            '--yaw', lidar_yaw,
            '--pitch', '0',
            '--roll', '0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'base_scan'
        ],
        parameters=[{'use_sim_time': False}]
    )

    # 5a. Buang titik lidar di dalam badan robot (/scan -> /scan_filtered)
    scan_filter_node = Node(
        package='guide_robot_nav', executable='scan_body_filter', name='scan_body_filter',
        output='screen', parameters=[{'use_sim_time': False}])

    # 5b. Collision monitor: /cmd_vel -> (stop/slowdown berdasar /scan) -> /cmd_vel_safe
    cm_cfg = os.path.join(get_package_share_directory('guide_robot_nav'), 'config', 'collision_monitor.yaml')
    collision_monitor_node = Node(
        package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
        output='screen', parameters=[cm_cfg], condition=IfCondition(use_cm))
    # jeda 5 s: lifecycle manager harus menunggu node siap (hindari balapan waktu aktivasi)
    cm_lifecycle = TimerAction(period=5.0, actions=[Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_safety',
        output='screen', condition=IfCondition(use_cm),
        parameters=[{'autostart': True, 'node_names': ['collision_monitor']}])])

    # 6. Model robot (URDF -> TF statis + RobotModel di RViz)
    model_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('guide_robot_nav'), 'launch', 'robot_model.launch.py')),
        launch_arguments={
            'lidar_x': lidar_x, 'lidar_y': lidar_y,
            'lidar_z': lidar_z, 'lidar_yaw': lidar_yaw,
        }.items(),
        condition=IfCondition(use_model),
    )

    return LaunchDescription([
        use_model_arg,
        use_cm_arg,
        max_wheel_arg,
        port_arg,
        baudrate_arg,
        publish_tf_arg,
        use_lidar_arg,
        lidar_port_arg,
        linear_scale_arg,
        angular_scale_arg,
        lidar_x_arg,
        lidar_y_arg,
        lidar_z_arg,
        lidar_yaw_arg,
        LogInfo(msg=['[ROBOT REAL] Memulai hardware: Arduino Mega (', port, ') & LiDAR Hokuyo (', lidar_port, ')']),
        arduino_bridge_node,
        arduino_bridge_safe_node,
        urg_lidar_node,
        tf_base_footprint_to_link,
        tf_base_link_to_imu,
        tf_base_link_to_laser,
        model_launch,
        scan_filter_node,
        collision_monitor_node,
        cm_lifecycle,
    ])
