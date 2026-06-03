cmake_minimum_required(VERSION 3.8)
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()
project(bim_scan_features)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(bim_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)
find_package(OpenCV REQUIRED COMPONENTS imgproc imgcodecs)
find_package(Eigen3 REQUIRED)

add_executable(bim_scan_features
  src/bim_scan_features_node.cpp
)

target_include_directories(bim_scan_features SYSTEM PRIVATE
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

ament_target_dependencies(bim_scan_features
  rclcpp
  sensor_msgs
  geometry_msgs
  bim_msgs
  pcl_conversions
  tf2
  tf2_ros
  tf2_sensor_msgs
)

target_link_libraries(bim_scan_features
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
  Eigen3::Eigen
)

install(TARGETS bim_scan_features
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
