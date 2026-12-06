cmake_minimum_required(VERSION 3.8)
project(crazy8_msgs)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DroneTrajectory.msg"
  "msg/Trajectory.msg"
  "srv/Plan.srv"
  DEPENDENCIES geometry_msgs
)

ament_package()
