#!/usr/bin/env python3
"""
Nav2 untuk eksperimen: pilih global planner x local controller.

  planner:=voronoi    Graf Voronoi + A* (node voronoi_planner_node, aksi compute_path_to_pose_voronoi)   [eksperimen]
                      graf dibangun dari peta < 1 dtk. Atur: node_step:=0.25 (jarak node, m) sep_min:=0.30 spur_len:=0.5
  planner:=smac       SmacPlanner2D (A*)         planner:=navfn  NavFn A*
  planner:=dijkstra   NavFn Dijkstra             planner:=thetastar  Theta*
  controller:=mppi    MPPI (setelan robot Anda)  controller:=dwb  DWB (padanan DWA di ROS 1)

Parameter turunan robot Anda (config/nav2_params_house.yaml) diolah saat launch menjadi berkas sementara
di /tmp/voronoi_graph_exp/. Berkas asli di guide_robot_nav tidak diubah.

  ros2 launch voronoi_graph_exp nav2_house.launch.py planner:=voronoi controller:=mppi
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAV2_PLANNER_IDS = {'smac': 'SmacPlanner2D', 'navfn': 'GridBased', 'dijkstra': 'Dijkstra',
                    'thetastar': 'ThetaStar'}


def _setup(context):
    pkg = get_package_share_directory('voronoi_graph_exp')
    robot_pkg = get_package_share_directory('guide_robot_nav')
    nav2_bringup = get_package_share_directory('nav2_bringup')
    lc = lambda n: LaunchConfiguration(n).perform(context)
    planner, controller = lc('planner'), lc('controller')
    out_dir = '/tmp/voronoi_graph_exp'
    os.makedirs(out_dir, exist_ok=True)
    tag = f'{planner}_{controller}'

    params = yaml.safe_load(open(os.path.join(pkg, 'config', 'nav2_params_house.yaml')))

    # --- behavior tree sesuai planner
    if planner == 'voronoi':
        bt = open(os.path.join(pkg, 'behavior_trees', 'navigate_voronoi.xml')).read()
    elif planner in NAV2_PLANNER_IDS:
        bt = open(os.path.join(pkg, 'behavior_trees', 'navigate_nav2_planner.xml')).read()
        bt = bt.replace('@PLANNER@', NAV2_PLANNER_IDS[planner])
    else:
        raise RuntimeError(f'planner tidak dikenal: {planner}')
    bt_path = os.path.join(out_dir, f'bt_{tag}.xml')
    open(bt_path, 'w').write(bt)
    params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = bt_path

    # Server aksi Voronoi ditulis dengan Python (bukan C++ seperti planner Nav2): beri BT waktu menunggu konfirmasi goal.
    # Dengan 20 ms bawaan, konfirmasi yang telat membuat BT menganggap perencanaan gagal -> recovery (tunggu/putar) -> goal ABORTED.
    params['bt_navigator']['ros__parameters']['default_server_timeout'] = 500

    # --- controller
    if controller == 'dwb':
        dwb = yaml.safe_load(open(os.path.join(robot_pkg, 'config', 'nav2_params_dwb_backup.yaml')))
        fp = dwb['controller_server']['ros__parameters']['FollowPath']
        fp['debug_trajectory_details'] = False
        params['controller_server']['ros__parameters']['FollowPath'] = fp
    elif controller != 'mppi':
        raise RuntimeError(f'controller tidak dikenal: {controller}')

    # --- pose awal AMCL = pose spawn robot
    ip = params['amcl']['ros__parameters']['initial_pose']
    ip['x'], ip['y'], ip['yaw'] = float(lc('x')), float(lc('y')), float(lc('yaw'))

    # --- profil kecepatan. 'real' = parameter robot nyata (vx 0,45; motor nyata terukur hanya ~0,37 m/s, lihat
    # arduino_bridge max_wheel_speed). 'cepat' = batas simulasi untuk menguji pengantaran tamu lebih cepat;
    # tidak bisa dicapai robot nyata tanpa motor/gear yang lebih kuat.
    if lc('kecepatan') == 'cepat':
        vmax = float(lc('vmax'))
        fp = params['controller_server']['ros__parameters'].get('FollowPath', {})
        if controller == 'mppi':
            fp['vx_max'], fp['vx_std'] = vmax, 0.3
        vs = params['velocity_smoother']['ros__parameters']
        vs['max_velocity'][0] = vmax
        vs['max_accel'][0] = 1.6
        vs['max_decel'][0] = -3.0

    params_path = os.path.join(out_dir, f'nav2_params_{tag}.yaml')
    with open(params_path, 'w') as f:
        yaml.safe_dump(params, f, sort_keys=False, allow_unicode=True)

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={'map': lc('map'), 'use_sim_time': 'true', 'params_file': params_path,
                          'autostart': 'true', 'use_composition': 'False'}.items())
    actions = []

    if planner == 'voronoi':
        actions.append(Node(
            package='voronoi_graph_exp', executable='voronoi_planner_node', name='voronoi_planner', output='screen',
            parameters=[{'use_sim_time': True, 'stats_csv': lc('stats_csv'), 'robot_radius': 0.27,
                         'node_step': float(lc('node_step')), 'sep_min': float(lc('sep_min')),
                         'spur_len': float(lc('spur_len')), 'corner_ratio': float(lc('corner_ratio')), 'smoothing': lc('smoothing')}]))

    # bt_navigator memuat behavior tree saat dikonfigurasi dan butuh server aksi voronoi sudah ada: beri voronoi (dan penemuan DDS) waktu naik dulu; 6 detik lebih aman saat komputer sibuk
    actions.append(TimerAction(period=6.0 if planner == 'voronoi' else 2.0, actions=[bringup]))

    if lc('human_aware') == 'true':
        # SAMA dengan robot real (navigation_real.launch.py): deteksi manusia dari lidar -> /people ->
        # social layer di costmap lokal (proxemics) + penanda zona di RViz. Hanya use_sim_time yang beda.
        actions.append(Node(
            package='guide_robot_nav', executable='human_detector', name='human_detector', output='screen',
            parameters=[{'use_sim_time': True, 'scan_topic': '/scan_filtered', 'people_topic': '/people',
                         'target_frame': 'odom', 'cluster_gap': 0.12, 'min_cluster_points': 3,
                         'min_width': 0.06, 'max_width': 0.60, 'max_range': 4.0, 'match_distance': 0.45,
                         'min_track_age_sec': 0.4, 'moving_speed_threshold': 0.25,
                         'publish_static_tracks': False, 'linger_sec': 1.5}]))
        actions.append(Node(
            package='guide_robot_nav', executable='proxemics_marker', name='proxemics_marker', output='screen',
            parameters=[{'use_sim_time': True, 'people_topic': '/people', 'marker_topic': '/proxemics_markers',
                         'radii': [0.30, 0.60, 1.00]}]))

    actions.append(Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', os.path.join(pkg, 'rviz', 'house_voronoi.rviz')],
        additional_env={'QT_ACCESSIBILITY': '0', 'QT_IM_MODULE': '', 'QT_QPA_PLATFORM': 'xcb'},
        parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    pkg = get_package_share_directory('voronoi_graph_exp')
    return LaunchDescription([
        DeclareLaunchArgument('planner', default_value='voronoi'),
        DeclareLaunchArgument('controller', default_value='mppi'),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'aws_house.yaml')),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('seed', default_value='1'),
        DeclareLaunchArgument('kecepatan', default_value='real',
                              description="real = parameter robot nyata (vx 0,45); cepat = batas simulasi vmax (uji pengantaran)"),
        DeclareLaunchArgument('vmax', default_value='0.8', description='vx maksimum (m/s) bila kecepatan:=cepat'),
        DeclareLaunchArgument('human_aware', default_value='true',
                              description='Deteksi manusia + proxemics (social layer), sama dengan robot real'),
        DeclareLaunchArgument('node_step', default_value='0.25', description='Jarak antar node di sepanjang graf Voronoi (m)'),
        DeclareLaunchArgument('sep_min', default_value='0.30',
                              description='Seed dua rintangan harus berjarak >= ini (m) agar sel dihitung tepi Voronoi'),
        DeclareLaunchArgument('spur_len', default_value='0.5', description='Cabang buntu lebih pendek dari ini dipangkas (m)'),
        DeclareLaunchArgument('corner_ratio', default_value='0.5',
                              description='Ranting sudut ruangan dipangkas bila clearance turun >= rasio ini x panjang ranting'),
        DeclareLaunchArgument('smoothing', default_value='shortcut'),
        DeclareLaunchArgument('stats_csv', default_value=''),
        OpaqueFunction(function=_setup),
    ])
