# Topological roadmaps for indoor mobile robot navigation among pedestrians

Code accompanying the manuscript *Comparing Topological Roadmaps for Indoor Mobile Robot Navigation Among Pedestrians*.
Four roadmap constructions (DBL-GNG, GNG, PRM, Voronoi) serve A* path requests in ROS 2 Humble / Nav2, followed by MPPI or TEB.

## Layout

| Path | Content |
|---|---|
| `ros2_ws/src/dbl_gng_planner` | DBL-GNG roadmap and A* global planner |
| `ros2_ws/src/gng_graph_exp` | GNG roadmap planner |
| `ros2_ws/src/prm_graph_exp` | probabilistic roadmap planner |
| `ros2_ws/src/voronoi_graph_exp` | Voronoi roadmap planner |
| `ros2_ws/src/guide_robot_nav` | real-robot navigation: launch files, Nav2 parameters, map, URDF, LiDAR human detector, Arduino bridge and firmware |
| `ros2_ws/src/nav2_social_costmap_plugin` | social costmap layer (third party, see below) |
| `dunia_lobby` | Gazebo lobby world, pedestrian driver, launch files and trial scripts |
| `src` | analysis and figure scripts |

## Requirements

Ubuntu 22.04, ROS 2 Humble, Nav2, Gazebo 11, and Python 3 with the packages in `requirements.txt`.
`people_msgs` from <https://github.com/wg-perception/people/tree/ros2> must be placed in the workspace.
The TEB runs additionally need `teb_local_planner` built for ROS 2 Humble.

## Build (real-robot and planner packages)

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Simulation

The furniture models are in `dunia_lobby/models` and the in-place pedestrian animations in `dunia_lobby/media`
(regenerate them with `python3 dunia_lobby/buat_walk_inplace.py`). The frozen TEB parameters and the tuning protocol are in `dunia_lobby/config`.
Build `dunia_lobby/ros2_ws` after the workspace above is sourced, since `lobby_sim` uses `guide_robot_nav`.

## Notes

* Some comments, file names and script messages are in Indonesian.
* Paths such as `/home/user` and the serial-port names must be adapted to your machine.
* The trial and analysis scripts expect the layout of the original experiment folder; check the paths at the top of each script.
* The `*_house.launch.py` files of the planner packages need `aws_robomaker_small_house_world` and its map, which are not included.
* A build on a clean machine has not been verified.
* Voice interface, user interface, camera perception, raw recordings and rosbags are not part of this release.
