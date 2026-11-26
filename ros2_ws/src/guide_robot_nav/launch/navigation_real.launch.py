#!/usr/bin/env python3
"""
Launch file Navigasi Nav2 untuk Robot Nyata (Mode Real).
Menjalankan:
1. nav2_bringup (AMCL + Costmap + Planner + DWB Controller + Lifecycle Manager)
2. RViz2 dengan konfigurasi visualisasi Nav2 lengkap & bebas lag.

URUTAN PENGGUNAAN:
1. Terminal 1: Hardware Robot (robot_real.launch.py) HARUS AKTIF.
2. Pastikan SLAM (mapping_real.launch.py) SUDAH DIMATIKAN agar tidak bentrok TF.
3. Terminal 2: ros2 launch guide_robot_nav navigation_real.launch.py
"""

import os

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# planner global berbasis graf: nama -> (paket, executable, nama node, aksi ComputePathToPose). `nav2` = planner bawaan Nav2 (tidak ada di tabel).
# gng = DBL-GNG (paket dbl_gng_planner, utama); voronoi/prm/gngklasik = paket eksperimen (dipasang `robot planner pasang`).
GRAPH_PLANNERS = {
    'gng': ('dbl_gng_planner', 'gng_planner_node', 'gng_planner', 'compute_path_to_pose_gng'),
    'voronoi': ('voronoi_graph_exp', 'voronoi_planner_node', 'voronoi_planner', 'compute_path_to_pose_voronoi'),
    'prm': ('prm_graph_exp', 'prm_planner_node', 'prm_planner', 'compute_path_to_pose_prm'),
    'gngklasik': ('gng_graph_exp', 'gng_planner_node', 'gng_planner', 'compute_path_to_pose_gng'),
}


def _nav2_bringup(context):
    """Nav2 bringup. Dengan global_planner:=gng: parameter Nav2 yang dipakai = salinan params_file dengan BT DBL-GNG
    (perencanaan ulang 3 Hz) dan batas tunggu konfirmasi goal 500 ms, ditambah node planner DBL-GNG (respawn bila mati).
    params_file ASLI tidak diubah. Bila paket dbl_gng_planner tidak ada, otomatis kembali ke planner bawaan Nav2."""
    pkg_share = get_package_share_directory('guide_robot_nav')
    nav2_share = get_package_share_directory('nav2_bringup')
    params_file = LaunchConfiguration('params_file').perform(context)
    map_path = LaunchConfiguration('map').perform(context)
    actions = []
    chosen = LaunchConfiguration('global_planner').perform(context)
    gng = chosen in GRAPH_PLANNERS
    if gng:
        pkg_name, executable, node_name, action = GRAPH_PLANNERS[chosen]
        try:
            get_package_share_directory(pkg_name)
        except PackageNotFoundError:
            actions.append(LogInfo(msg=f'[NAV2 REAL] paket {pkg_name} tidak ada (planner {chosen}): memakai planner bawaan Nav2'))
            gng = False
    if gng:
        params = yaml.safe_load(open(params_file))
        bt = params['bt_navigator']['ros__parameters']
        bt_xml = os.path.join(pkg_share, 'behavior_trees', 'navigate_gng.xml')
        if action != 'compute_path_to_pose_gng':   # BT sama; hanya server aksi perencananya diganti
            with open(bt_xml) as f:
                body = f.read().replace('compute_path_to_pose_gng', action)
            bt_xml = f'/tmp/navigate_{chosen}.xml'
            with open(bt_xml, 'w') as f:
                f.write(body)
        bt['default_nav_to_pose_bt_xml'] = bt_xml
        # server aksi GNG ditulis Python: beri BT waktu menunggu konfirmasi goal (bawaan 20 ms terlalu ketat)
        bt['default_server_timeout'] = max(int(bt.get('default_server_timeout', 20)), 500)
        radius = float(params['global_costmap']['global_costmap']['ros__parameters'].get('robot_radius', 0.27))
        params_file = '/tmp/nav2_real_params_gng.yaml'
        with open(params_file, 'w') as f:
            yaml.safe_dump(params, f, sort_keys=False, allow_unicode=True)
        # parameter robot nyata (satu berkas, nama parameter sama untuk keempat planner graf); yang tak dikenal sebuah planner diabaikan
        with open(os.path.join(get_package_share_directory('dbl_gng_planner'), 'config', 'gng_planner_real.yaml')) as f:
            planner_params = yaml.safe_load(f)['gng_planner']['ros__parameters']
        actions.append(Node(
            package=pkg_name, executable=executable, name=node_name, output='screen',
            respawn=True, respawn_delay=2.0,
            parameters=[planner_params, {'use_sim_time': False, 'robot_radius': radius, 'action_name': action}]))
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_path,
            'use_sim_time': 'false',
            'params_file': params_file,
            'autostart': 'true',
            'use_composition': 'True',
        }.items()
    )
    # bt_navigator memuat BT saat dikonfigurasi dan butuh server aksi GNG sudah ada: beri node GNG waktu naik dulu
    actions.append(TimerAction(period=4.0 if gng else 0.0, actions=[bringup]))
    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory('guide_robot_nav')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    # Path peta default: labros_peta.yaml (prioritas utama), labcam_peta.yaml, fallback peta_kampusku.yaml
    labros_map = os.path.join(pkg_share, 'maps', 'labros_peta.yaml')
    labcam_map = os.path.join(pkg_share, 'maps', 'labcam_peta.yaml')
    if os.path.exists(labros_map):
        default_map = labros_map
    elif os.path.exists(labcam_map):
        default_map = labcam_map
    else:
        default_map = os.path.join(pkg_share, 'maps', 'peta_kampusku.yaml')

    default_params = os.path.join(pkg_share, 'config', 'nav2_real_params.yaml')
    default_rviz_config = os.path.join(pkg_share, 'config', 'nav2_real.rviz')

    map_arg = DeclareLaunchArgument(
        'map',
        default_value=default_map,
        description='Path absolut ke file .yaml peta'
    )

    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Path ke file parameter Nav2'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Buka RViz2 Nav2 otomatis'
    )

    human_aware_arg = DeclareLaunchArgument(
        'human_aware',
        default_value='true',
        description='Deteksi manusia dari LiDAR (/people) untuk social layer costmap lokal'
    )

    global_planner_arg = DeclareLaunchArgument(
        'global_planner',
        default_value='gng',
        description="gng = DBL-GNG + A* (paket dbl_gng_planner, roadmap adaptif terhadap costmap/manusia); voronoi | prm | gngklasik = planner graf eksperimen; "
                    "nav2 = planner bawaan Nav2 (PlannerSelector, parameter apa adanya)"
    )

    map_path = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_rviz = LaunchConfiguration('rviz')
    human_aware = LaunchConfiguration('human_aware')

    # 1. Nav2 Bringup (AMCL localization + Navigation Stack). global_planner:=gng menjalankan juga node DBL-GNG.
    nav2_bringup_cmd = OpaqueFunction(function=_nav2_bringup)

    # 2. RViz2 dengan environment optimasi untuk NoMachine / Ubuntu 22.04
    rviz_cmd = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz),
        arguments=['-d', default_rviz_config],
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

    # 3. Deteksi manusia (LiDAR) -> /people -> social_layer; penanda zona proxemics di RViz
    human_detector_cmd = Node(
        package='guide_robot_nav', executable='human_detector', name='human_detector',
        output='screen', condition=IfCondition(human_aware),
        parameters=[{
            'use_sim_time': False,
            'scan_topic': '/scan_filtered',
            'people_topic': '/people',
            'target_frame': 'odom',
            'cluster_gap': 0.12,
            'min_cluster_points': 4,      # 3 -> 4 (6 Nov): kaki kursi/tiang stand TV sering hanya 3 titik
            'min_width': 0.10,          # 0,06 -> 0,10: kaki kursi/tiang tipis tidak lolos; betis manusia di bidang scan ~15 cm >= 10 cm
            'max_width': 0.60,
            'max_range': 4.0,
            'match_distance': 0.45,
            'min_track_age_sec': 1.0,     # 0,4 -> 1,0: harus terlacak stabil dulu sebelum dianggap orang
            'moving_confirm_sec': 1.0,    # gerak harus berlanjut 1 dtk (bawaan 0,6): gerak semu saat robot berputar/AMCL melompat tidak dihitung
            'map_filter_radius': 0.30,    # 0,15 -> 0,30: toleransi galat lokalisasi & tepi perabot berlabel di peta (berlaku saat peta dimuat ulang)
            'moving_speed_threshold': 0.25,
            'publish_static_tracks': False,   # perabot diam tidak dianggap orang
            'linger_sec': 1.5,
        }],
    )
    proxemics_cmd = Node(
        package='guide_robot_nav', executable='proxemics_marker', name='proxemics_marker',
        output='screen', condition=IfCondition(human_aware),
        parameters=[{'use_sim_time': False, 'people_topic': '/people',
                     'marker_topic': '/proxemics_markers',
                     'radii': [0.30, 0.60, 1.00]}],
    )

    return LaunchDescription([
        map_arg,
        params_arg,
        use_rviz_arg,
        human_aware_arg,
        global_planner_arg,
        LogInfo(msg=['[NAV2 REAL] Memulai navigasi otonom dengan peta: ', map_path]),
        nav2_bringup_cmd,
        rviz_cmd,
        human_detector_cmd,
        proxemics_cmd,
    ])
