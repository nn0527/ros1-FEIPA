cmake_minimum_required(VERSION 3.0.2)
project(px4_wall_ceiling_control)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  mavros_msgs
  message_generation
  nav_msgs
  rospy
  sensor_msgs
  std_msgs
  std_srvs
)

catkin_python_setup()

add_message_files(
  FILES
  # Unified attachment runtime contracts.
  AttachmentControlCandidate.msg
  CeilingAttachmentStatus.msg
  CeilingRcAssist.msg
  OperatorCommand.msg
  SensorHealth.msg
  WallPerchStatus.msg
  WallSensorFusionStatus.msg
)


generate_messages(
  DEPENDENCIES
  geometry_msgs
  mavros_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS
  geometry_msgs
  mavros_msgs
  message_runtime
  nav_msgs
  rospy
  sensor_msgs
  std_msgs
  std_srvs
)

catkin_install_python(PROGRAMS
  # Unified runtime.
  scripts/03decisions/ceiling_attachment_decision_node.py
  scripts/03decisions/wall_perch_decision_node.py
  scripts/02operator/rc_takeover.py
  scripts/02operator/terminal_operator_node.py
  scripts/02operator/ceiling_failsafe_guard_node.py
  scripts/02operator/flight_mode_manager_node.py
  scripts/02operator/wall_console_server.py
  scripts/02operator/ceiling_wall_console.py
  scripts/04outputs/attachment_output_mux_node.py
  scripts/01sensors/lidar_distance_node.py
  scripts/01sensors/sensor_range_manager_node.py
  scripts/01sensors/wall_sensor_fusion_manager_node.py
  scripts/05flight_logs/attachment_flight_logger.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config docs launch web
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(FILES README.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_ceiling.py)
  catkin_add_nosetests(test/test_wall.py)
  catkin_add_nosetests(test/test_incline.py)
endif()
