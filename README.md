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

Ubuntu 22.04, ROS 2 Humble, Nav2, Gazebo 11, Python 3 with `numpy`, `pandas`, `matplotlib`, `pillow`.
`people_msgs` from <https://github.com/wg-perception/people/tree/ros2> must be placed in the workspace.
The TEB runs additionally need `teb_local_planner` built for ROS 2 Humble.

## Build (real-robot and planner packages)

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Notes

* Some comments, file names and script messages are in Indonesian.
* Paths such as `/home/user` and the serial-port names must be adapted to your machine.
* The trial and analysis scripts expect the layout of the original experiment folder; check the paths at the top of each script.
* Voice interface, user interface, camera perception, raw recordings and rosbags are not part of this release.
* The simulation package is not complete as released: the furniture models referenced by `lobby.world` (`model://Sofa`, `model://NurseDesk`, ...)
  and the in-place actor animations (`dunia_lobby/media/walk_inplace.dae`, `talk_inplace.dae`) are not included. Provide them in
  `dunia_lobby/models` and `dunia_lobby/media` before building `lobby_sim`.
