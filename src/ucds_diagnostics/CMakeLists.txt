cmake_minimum_required(VERSION 3.8)
project(ucds_diagnostics)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_executable(mock_imu_publisher src/mock_imu_publisher.cpp)
add_executable(sensor_health_monitor src/sensor_health_monitor.cpp)

ament_target_dependencies(mock_imu_publisher rclcpp sensor_msgs)
ament_target_dependencies(sensor_health_monitor rclcpp sensor_msgs rclcpp_lifecycle)

install(TARGETS mock_imu_publisher DESTINATION lib/${PROJECT_NAME})
install(TARGETS sensor_health_monitor DESTINATION lib/${PROJECT_NAME})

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

target_compile_features(mock_imu_publisher PRIVATE cxx_std_23)
target_compile_features(sensor_health_monitor PRIVATE cxx_std_23)

ament_package()
