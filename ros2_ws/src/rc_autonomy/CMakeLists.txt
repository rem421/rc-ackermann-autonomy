cmake_minimum_required(VERSION 3.16)
project(rc_autonomy LANGUAGES C CXX)

set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-Wall> $<$<COMPILE_LANGUAGE:CXX>:-Wextra>)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)

# Official CEVA SH-2 C library for BNO08x sensor hub
add_library(ceva_sh2 STATIC
  third_party/sh2/sh2.c
  third_party/sh2/shtp.c
  third_party/sh2/sh2_SensorValue.c
  third_party/sh2/sh2_util.c
  third_party/sh2/euler.c
)
target_include_directories(ceva_sh2 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/sh2>
)
target_link_libraries(ceva_sh2 PUBLIC m)

# 1. BNO085 9-DOF IMU driver node (I2C via Linux /dev/i2c-1)
add_executable(bno085_imu_node src/bno085_imu_node.cpp)
target_link_libraries(bno085_imu_node ceva_sh2)
ament_target_dependencies(bno085_imu_node
  rclcpp
  sensor_msgs
  geometry_msgs
)

# 2. Priority command arbiter (E-Stop > Teleop > Nav > Idle Stop)
add_executable(twist_mux_node src/twist_mux_node.cpp)
ament_target_dependencies(twist_mux_node
  rclcpp
  geometry_msgs
  std_msgs
)

# 3. UART ASCII "<v,delta>\n" bridge to Arduino Nano with watchdog and graceful shutdown
add_executable(serial_bridge_node src/serial_bridge_node.cpp)
ament_target_dependencies(serial_bridge_node
  rclcpp
  geometry_msgs
  std_msgs
)

# 4. Variant B: C^2 cubic B-Spline trajectory optimizer with OccupancyGrid collision checking
add_executable(bspline_trajectory_node src/bspline_trajectory_node.cpp)
target_link_libraries(bspline_trajectory_node Eigen3::Eigen)
ament_target_dependencies(bspline_trajectory_node
  rclcpp
  nav_msgs
  geometry_msgs
  std_msgs
)

# 5. Variant B: Regulated Pure Pursuit controller with Ackermann speed scaling and LiDAR E-Stop
add_executable(pure_pursuit_node src/pure_pursuit_node.cpp)
ament_target_dependencies(pure_pursuit_node
  rclcpp
  nav_msgs
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
)

# 6. Variant C (P3): Custom 3D (x,y,theta) Ackermann Hybrid A* planner with reverse primitives
add_executable(hybrid_astar_node src/hybrid_astar_node.cpp)
ament_target_dependencies(hybrid_astar_node
  rclcpp
  nav_msgs
  geometry_msgs
  std_msgs
  tf2
  tf2_ros
)

# 7. CSV benchmark telemetry logger for P1 vs P2 vs P3 experiments
add_executable(nav_benchmark_logger src/nav_benchmark_logger.cpp)
ament_target_dependencies(nav_benchmark_logger
  rclcpp
  nav_msgs
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
)

install(TARGETS
  bno085_imu_node
  twist_mux_node
  serial_bridge_node
  bspline_trajectory_node
  pure_pursuit_node
  hybrid_astar_node
  nav_benchmark_logger
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/rc_keyboard_teleop.py
  scripts/plot_benchmarks.py
  scripts/goal_to_plan_client.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
