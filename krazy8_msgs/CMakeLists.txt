cmake_minimum_required(VERSION 3.8)
project(krazy8_msgs)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/SetMode.action"
  "msg/CommanderState.msg"
  "msg/DroneTrajectory.msg"
  "msg/Trajectory.msg"
  "srv/Plan.srv"
  DEPENDENCIES action_msgs geometry_msgs
)

ament_package()
