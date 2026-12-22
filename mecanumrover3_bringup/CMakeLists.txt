cmake_minimum_required(VERSION 3.8)
project(mecanumrover3_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(builtin_interfaces REQUIRED)

# pub_odom: firmware odometry (rover_pos_stamped + rover_twist_stamped) -> odom and TF
add_executable(pub_odom src/pub_odom.cpp)
target_compile_features(pub_odom PRIVATE cxx_std_17)
target_include_directories(pub_odom PRIVATE include)
ament_target_dependencies(
  pub_odom
  rcl_interfaces
  builtin_interfaces
  rclcpp
  geometry_msgs
  nav_msgs
  tf2_ros
)

# rover_gamepad: joy -> rover_twist
add_executable(rover_gamepad src/rover_gamepad.cpp)
target_compile_features(rover_gamepad PRIVATE cxx_std_17)
ament_target_dependencies(
  rover_gamepad
  rclcpp
  geometry_msgs
  sensor_msgs
)

# twist_unstamper: mouse_vel (TwistStamped) -> rover_twist (Twist)
add_executable(twist_unstamper src/twist_unstamper.cpp)
ament_target_dependencies(
  twist_unstamper
  rclcpp
  geometry_msgs
)

install(TARGETS pub_odom rover_gamepad twist_unstamper
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch rviz params
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
