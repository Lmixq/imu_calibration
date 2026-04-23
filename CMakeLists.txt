cmake_minimum_required(VERSION 3.8)
project(imu_calib)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosbag2_transport REQUIRED)
find_package(Eigen3 REQUIRED)

set(dependencies
  rclcpp
  sensor_msgs
  rosbag2_transport
)

add_executable(imu_calib src/imu_calib.cpp)
target_link_libraries(imu_calib Eigen3::Eigen)
ament_target_dependencies(imu_calib ${dependencies})

ament_package()
