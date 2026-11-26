# Lingkungan dunia lobby. Domain ROS 81 + port Gazebo 11353 + localhost: terpisah dari robot nyata dan eksperimen lain
# (DBL-GNG 88/11345, Voronoi 87/11347, PRM 85/11349, GNG 83/11351).
HERE_LOBI="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
[ -f "$HOME/explore_ws/install/setup.bash" ] && source "$HOME/explore_ws/install/setup.bash"      # guide_robot_nav
[ -f "$HOME/eksperimen_dbl_gng/ros2_ws/install/setup.bash" ] && source "$HOME/eksperimen_dbl_gng/ros2_ws/install/setup.bash"   # Pejalan (dbl_gng_exp)
for w in eksperimen_voronoi_graph eksperimen_prm_graph eksperimen_gng; do [ -f "$HOME/$w/ros2_ws/install/setup.bash" ] && source "$HOME/$w/ros2_ws/install/setup.bash"; done   # empat planner graf
source "$HERE_LOBI/ros2_ws/install/setup.bash"
[ -f "$HERE_LOBI/teb_ws/install/setup.bash" ] && source "$HERE_LOBI/teb_ws/install/setup.bash"   # teb_local_planner (controller:=teb)
export ROS_DOMAIN_ID="${EXP_DOMAIN:-81}" ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI="http://localhost:${EXP_GZ_PORT:-11353}"
unset CYCLONEDDS_URI RMW_IMPLEMENTATION
export GAZEBO_RESOURCE_PATH="${GAZEBO_RESOURCE_PATH:+$GAZEBO_RESOURCE_PATH:}/usr/share/gazebo-11"   # media bawaan Gazebo (kerangka aktor walk.dae, kamera)
