cmake_minimum_required(VERSION 3.16)
project(px4_camera_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CameraBox.msg"
  "msg/CameraBoxArray.msg"
  "msg/CameraObject.msg"
  "msg/CameraObjectArray.msg"
  "msg/DronePose.msg"
  "msg/WorldObject.msg"
  "msg/WorldObjectArray.msg"
  "msg/GeographicObject.msg"
  "msg/GeographicObjectArray.msg"
  "msg/FilteredObject.msg"
  "msg/FilteredObjectArray.msg"
  "msg/PersonObservation.msg"
  "msg/PersonObservationArray.msg"
  DEPENDENCIES std_msgs geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
