cmake_minimum_required(VERSION 3.8)
project(lidar_camera_fusion)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(lidar_cluster_detector REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ClusterPoint.msg" "msg/LidarCluster.msg" "msg/ClusterFrame.msg"
  "msg/PersonMatch.msg" "msg/TargetFrame.msg"
  DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
rosidl_get_typesupport_target(msg_lib ${PROJECT_NAME} rosidl_typesupport_cpp)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)

set(CMAKE_CXX_STANDARD 17)
add_executable(
  projection_node
  src/projection_node.cpp
)

ament_target_dependencies(
  projection_node
  rclcpp lidar_cluster_detector
  sensor_msgs
  cv_bridge message_filters ament_index_cpp
)
target_include_directories(projection_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(projection_node ${OpenCV_LIBS} yaml-cpp ${msg_lib})

 
install(
  TARGETS projection_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

 
install(
    DIRECTORY config
    DESTINATION share/${PROJECT_NAME}
)

ament_package()
