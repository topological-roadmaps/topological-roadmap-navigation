cmake_minimum_required(VERSION 3.8)
project(lobby_sim)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

add_library(actor_driver SHARED src/actor_driver.cc)
ament_target_dependencies(actor_driver gazebo_ros rclcpp geometry_msgs)
target_link_libraries(actor_driver ${GAZEBO_LIBRARIES})
install(TARGETS actor_driver LIBRARY DESTINATION lib)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/orang_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config behavior_trees rviz DESTINATION share/${PROJECT_NAME})
# dunia, peta, dan model furnitur ada di folder induk (dunia_lobby/); disalin ke share agar paket berdiri sendiri
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../../../worlds ${CMAKE_CURRENT_SOURCE_DIR}/../../../maps
        ${CMAKE_CURRENT_SOURCE_DIR}/../../../models ${CMAKE_CURRENT_SOURCE_DIR}/../../../media DESTINATION share/${PROJECT_NAME})
ament_package()
