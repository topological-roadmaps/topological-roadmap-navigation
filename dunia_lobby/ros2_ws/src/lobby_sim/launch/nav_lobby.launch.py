#!/usr/bin/env python3
"""Nav2 di dunia lobby: pilih global planner x lokal planner. Satu peluncur untuk keempat planner graf dan pembanding Nav2.

  ros2 launch lobby_sim nav_lobby.launch.py planner:=gng_dbl controller:=mppi
  planner:   dbl_gng | gng | prm | voronoi   (graf + A*, kode dari folder eksperimen masing-masing)
             smac | navfn | dijkstra | thetastar   (planner bawaan Nav2, pembanding)
  controller: mppi | dwb

Parameter Nav2, behavior tree (replanning 3 Hz), dan costmap SAMA untuk semua planner (hanya server aksi planner yang beda),
turunan konfigurasi robot (config/nav2_params_lobby.yaml = nav2_params_house.yaml eksperimen DBL-GNG, identik di keempat eksperimen).
Parameter graf = nilai bawaan tiap eksperimen (lihat dokumentasi metodologi). Berkas sementara ditulis ke /tmp/lobby_sim/.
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

# planner graf: (paket, executable, nama server aksi, parameter bawaan)
GRAF = {
    'dbl_gng': ('dbl_gng_exp', 'gng_planner_node', 'compute_path_to_pose_gng',
                dict(max_nodes=1200, sample_step=0.12, epochs=60)),
    'gng': ('gng_graph_exp', 'gng_planner_node', 'compute_path_to_pose_gng', dict(max_nodes=0, sinyal_per_node=110)),
    'prm': ('prm_graph_exp', 'prm_planner_node', 'compute_path_to_pose_prm',
            dict(node_density=6.0, k_neighbors=10, max_edge=1.5)),
    'voronoi': ('voronoi_graph_exp', 'voronoi_planner_node', 'compute_path_to_pose_voronoi',
                dict(node_step=0.25, sep_min=0.30, spur_len=0.5, corner_ratio=0.5)),
}
NAV2 = {'smac': 'SmacPlanner2D', 'navfn': 'GridBased', 'dijkstra': 'Dijkstra', 'thetastar': 'ThetaStar'}


def _setup(context):
    pkg = get_package_share_directory('lobby_sim')
    robot_pkg = get_package_share_directory('guide_robot_nav')
    nav2_bringup = get_package_share_directory('nav2_bringup')
    lc = lambda n: LaunchConfiguration(n).perform(context)
    planner, controller = lc('planner'), lc('controller')
    if planner not in GRAF and planner not in NAV2:
        raise RuntimeError(f'planner tidak dikenal: {planner}')
    out = '/tmp/lobby_sim'
    os.makedirs(out, exist_ok=True)
    tag = f'{planner}_{controller}'
    params = yaml.safe_load(open(os.path.join(pkg, 'config', 'nav2_params_lobby.yaml')))

    if planner in GRAF:
        bt = open(os.path.join(pkg, 'behavior_trees', 'navigate_graph.xml')).read().replace('@SERVER@', GRAF[planner][2])
    else:
        bt = open(os.path.join(pkg, 'behavior_trees', 'navigate_nav2_planner.xml')).read().replace('@PLANNER@', NAV2[planner])
    bt_path = os.path.join(out, f'bt_{tag}.xml')
    open(bt_path, 'w').write(bt)
    params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = bt_path
    params['bt_navigator']['ros__parameters']['default_server_timeout'] = 500     # server aksi planner graf = Python (lebih lambat konfirmasi)

    if controller == 'dwb':
        dwb = yaml.safe_load(open(os.path.join(robot_pkg, 'config', 'nav2_params_dwb_backup.yaml')))
        fp = dwb['controller_server']['ros__parameters']['FollowPath']
        fp['debug_trajectory_details'] = False
        params['controller_server']['ros__parameters']['FollowPath'] = fp
    elif controller == 'teb':
        # TEB (teb_local_planner, paket teb_ws). SYARAT disamakan dengan MPPI (pengambilan ulang 23 Nov 2026): vx 0,45, wz 1,2, tanpa mundur, radius 0,27,
        # toleransi tujuan 0,3 m / 0,6 rad, costmap lokal 5x5 m 0,05 m, 20 Hz, dan batas efektif velocity_smoother MPPI (percepatan 1,2 m/s2 dan 2,5 rad/s2,
        # inflasi lokal 0,55 m). Parameter rintangan/bobot = nilai awal; penyetelan terbatas (maks 12 iterasi, rute 1) lewat argumen teb_params
        # lalu DIBEKUKAN di teb_params_beku.yaml. Perbedaan arsitektural yang dibiarkan: TEB tidak membaca biaya halus social layer.
        params['controller_server']['ros__parameters']['FollowPath'] = {
            'plugin': 'teb_local_planner::TebLocalPlannerROS',
            'odom_topic': 'odom', 'map_frame': 'map',
            'teb_autosize': 1.0,   # tipe double di ROS 2
             'dt_ref': 0.3, 'dt_hysteresis': 0.1, 'global_plan_overwrite_orientation': True,
            'max_global_plan_lookahead_dist': 3.0, 'feasibility_check_no_poses': 5,
            'max_vel_x': 0.45, 'max_vel_x_backwards': 0.02, 'max_vel_y': 0.0, 'max_vel_theta': 1.2,
            'acc_lim_x': 1.2, 'acc_lim_theta': 2.5, 'min_turning_radius': 0.0,
            'footprint_model': {'type': 'circular', 'radius': 0.27},
            'xy_goal_tolerance': 0.3, 'yaw_goal_tolerance': 0.6, 'free_goal_vel': False,
            'min_obstacle_dist': 0.30, 'inflation_dist': 0.55, 'include_costmap_obstacles': True,
            'costmap_obstacles_behind_robot_dist': 1.5, 'obstacle_poses_affected': 15,
            'include_dynamic_obstacles': False, 'costmap_converter_plugin': '',
            'no_inner_iterations': 4, 'no_outer_iterations': 4,
            'weight_max_vel_x': 2.0, 'weight_max_vel_theta': 1.0, 'weight_acc_lim_x': 1.0, 'weight_acc_lim_theta': 1.0,
            'weight_kinematics_nh': 1000.0, 'weight_kinematics_forward_drive': 1000.0, 'weight_optimaltime': 1.0,
            'weight_obstacle': 50.0, 'weight_inflation': 0.1, 'weight_viapoint': 1.0,
            'enable_homotopy_class_planning': False, 'enable_multithreading': True, 'max_number_classes': 4,
        }
    elif controller != 'mppi':
        raise RuntimeError(f'controller tidak dikenal: {controller}')
    if controller == 'teb' and lc('teb_params'):
        # berkas YAML datar {parameter: nilai}; hanya parameter TEB yang sudah ada yang boleh ditimpa (mencegah salah ketik diam-diam)
        ubah = yaml.safe_load(open(lc('teb_params'))) or {}
        fp = params['controller_server']['ros__parameters']['FollowPath']
        asing = [k for k in ubah if k not in fp]
        if asing:
            raise RuntimeError(f'parameter TEB tidak dikenal di teb_params: {asing}')
        fp.update(ubah)

    if lc('lokalisasi') == 'gt':
        # Lokalisasi kebenaran Gazebo: odometri simulasi sudah berkerangka dunia (odom == dunia), jadi map->odom = identitas.
        # AMCL dimatikan siarannya agar galat lokalisasi (lorong/aula monoton, lidar 5,5 m) tidak bercampur dengan hasil planner.
        params['amcl']['ros__parameters']['tf_broadcast'] = False
    ip = params['amcl']['ros__parameters']['initial_pose']
    ip['x'], ip['y'], ip['yaw'] = float(lc('x')), float(lc('y')), float(lc('yaw'))
    params_path = os.path.join(out, f'nav2_params_{tag}.yaml')
    with open(params_path, 'w') as f:
        yaml.safe_dump(params, f, sort_keys=False, allow_unicode=True)

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={'map': lc('map'), 'use_sim_time': 'true', 'params_file': params_path,
                          'autostart': 'true', 'use_composition': 'False'}.items())
    actions = []
    if planner in GRAF:
        paket, exe, aksi, kw = GRAF[planner]
        p = dict(kw, seed=int(lc('seed')), robot_radius=0.27, smoothing=lc('smoothing'), use_sim_time=True,
                 stats_csv=lc('stats_csv'), action_name=aksi)
        actions.append(Node(package=paket, executable=exe, name=f'{planner}_planner', output='screen', parameters=[p]))
    if lc('lokalisasi') == 'gt':
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher', name='map_ke_odom_gt', output='screen',
                            arguments=['--x', '0', '--y', '0', '--z', '0', '--yaw', '0', '--pitch', '0', '--roll', '0',
                                       '--frame-id', 'map', '--child-frame-id', 'odom'],
                            parameters=[{'use_sim_time': True}]))
    actions.append(TimerAction(period=6.0 if planner in GRAF else 2.0, actions=[bringup]))

    if lc('human_aware') == 'true':          # sama dengan robot real: deteksi manusia dari lidar -> /people -> social layer
        actions.append(Node(package='guide_robot_nav', executable='human_detector', name='human_detector', output='screen',
                            parameters=[{'use_sim_time': True, 'scan_topic': '/scan_filtered', 'people_topic': '/people',
                                         'target_frame': 'odom', 'cluster_gap': 0.12, 'min_cluster_points': 3,
                                         'min_width': 0.06, 'max_width': 0.60, 'max_range': 4.0, 'match_distance': 0.45,
                                         'min_track_age_sec': 0.4, 'moving_speed_threshold': 0.25,
                                         'publish_static_tracks': False, 'linger_sec': 1.5}]))
        actions.append(Node(package='guide_robot_nav', executable='proxemics_marker', name='proxemics_marker', output='screen',
                            parameters=[{'use_sim_time': True, 'people_topic': '/people', 'marker_topic': '/proxemics_markers',
                                         'radii': [0.30, 0.60, 1.00]}]))
    actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                        condition=IfCondition(LaunchConfiguration('rviz')),
                        arguments=['-d', os.path.join(pkg, 'rviz', 'lobby.rviz')],
                        additional_env={'QT_ACCESSIBILITY': '0', 'QT_IM_MODULE': '', 'QT_QPA_PLATFORM': 'xcb'},
                        parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    pkg = get_package_share_directory('lobby_sim')
    return LaunchDescription([
        DeclareLaunchArgument('planner', default_value='dbl_gng'),
        DeclareLaunchArgument('controller', default_value='mppi'),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'lobby.yaml')),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('x', default_value='0.0'), DeclareLaunchArgument('y', default_value='-6.4'),
        DeclareLaunchArgument('yaw', default_value='1.5708'),
        DeclareLaunchArgument('seed', default_value='1'),
        DeclareLaunchArgument('human_aware', default_value='true'),
        DeclareLaunchArgument('teb_params', default_value='', description='YAML datar parameter TEB yang menimpa nilai awal (controller:=teb)'),
        DeclareLaunchArgument('lokalisasi', default_value='gt', description='gt = kebenaran Gazebo (map->odom identitas); amcl = AMCL'),
        DeclareLaunchArgument('smoothing', default_value='shortcut'),
        DeclareLaunchArgument('stats_csv', default_value=''),
        OpaqueFunction(function=_setup),
    ])
