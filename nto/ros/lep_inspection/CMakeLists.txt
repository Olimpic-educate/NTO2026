cmake_minimum_required(VERSION 3.0.2)
project(lep_inspection)

find_package(catkin REQUIRED COMPONENTS
  clover
  cv_bridge
  mavros_msgs
  rospy
  sensor_msgs
  std_msgs
  std_srvs
  tf
  tf2_ros
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/lep_inspection_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
