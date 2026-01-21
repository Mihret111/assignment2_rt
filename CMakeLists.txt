cmake_minimum_required(VERSION 3.8)
project(assignment2_rt)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)    # Find rosidl

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(turtlesim REQUIRED)
find_package(std_msgs REQUIRED) 

find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# Generate interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ClosestObstacle.msg"
  "srv/SetThreshold.srv"
  "srv/GetAverageCmd.srv"
)

add_executable(ui_node src/ui_node.cpp src/util.cpp)
ament_target_dependencies(ui_node rclcpp geometry_msgs)
add_executable(safety_node src/safety_node.cpp)

ament_target_dependencies(safety_node rclcpp geometry_msgs)
ament_target_dependencies(safety_node rclcpp geometry_msgs nav_msgs)
ament_target_dependencies(safety_node rclcpp geometry_msgs nav_msgs sensor_msgs)

rosidl_target_interfaces(ui_node ${PROJECT_NAME} "rosidl_typesupport_cpp")
rosidl_target_interfaces(safety_node ${PROJECT_NAME} "rosidl_typesupport_cpp")
# rosidl_target_interfaces() is being phased out in Jazzy.
# rosidl_get_typesupport_target(cpp_typesupport_target
#   ${PROJECT_NAME} "rosidl_typesupport_cpp")

# target_link_libraries(safety_node
#   "${cpp_typesupport_target}")


install(TARGETS
  ui_node
  safety_node
  DESTINATION lib/${PROJECT_NAME})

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
# Export runtime support
ament_export_dependencies(rosidl_default_runtime)

ament_package()
