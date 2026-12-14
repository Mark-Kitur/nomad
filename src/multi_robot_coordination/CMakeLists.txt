cmake_minimum_required(VERSION 3.8)
project(multi_robot_coordination)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AreaRequest.msg"
  "msg/CoordinationState.msg"
  "srv/RequestArea.srv"
  "srv/ReleaseArea.srv"
  "srv/NavigateGoal.srv"
  "srv/PeerOverride.srv"
  "srv/DeclarePlan.srv"
  DEPENDENCIES
    builtin_interfaces
    geometry_msgs
)

install(PROGRAMS
  multi_robot_coordination/coordinator_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME coordinator_node
)

install(PROGRAMS
  multi_robot_coordination/navigation_gateway.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME navigation_gateway
)

install(PROGRAMS
  multi_robot_coordination/clearance_monitor.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME clearance_monitor
)
install(PROGRAMS
  multi_robot_coordination/goal_relay.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME goal_relay
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()