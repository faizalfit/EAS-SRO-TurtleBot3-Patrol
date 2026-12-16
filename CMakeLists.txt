cmake_minimum_required(VERSION 3.0.2)
project(eas_5022241019)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  message_generation
)

add_message_files(
  FILES
  ObstacleStatus.msg
  PatrolStatus.msg
)

add_service_files(
  FILES
  StartPatrol.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs geometry_msgs message_runtime
)

catkin_install_python(PROGRAMS
  scripts/mission_manager.py
  scripts/safety_monitor.py
  scripts/metrics_logger.py
  scripts/save_map.py
  scripts/plot_mapping_route.py
  scripts/pose_analysis.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch maps config rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
