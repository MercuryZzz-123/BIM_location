cmake_minimum_required(VERSION 3.8)
project(bim_pose_hough)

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
find_package(nlohmann_json REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ZLIB REQUIRED)

set(CNPY_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../bim_map_server/third_party/cnpy)

add_library(cnpy_vendor
  ${CNPY_DIR}/cnpy.cpp
)
target_include_directories(cnpy_vendor PUBLIC
  $<BUILD_INTERFACE:${CNPY_DIR}>
)
target_compile_options(cnpy_vendor PRIVATE
  -Wno-unused-variable
  -Wno-unused-but-set-variable
)
target_link_libraries(cnpy_vendor PUBLIC ZLIB::ZLIB)

add_executable(bim_pose_hough
  src/pose_hough_node.cpp
)
target_include_directories(bim_pose_hough SYSTEM PRIVATE
  ${CNPY_DIR}
)
ament_target_dependencies(bim_pose_hough
  rclcpp
  sensor_msgs
  geometry_msgs
  bim_msgs
)
target_link_libraries(bim_pose_hough
  cnpy_vendor
  nlohmann_json::nlohmann_json
  Eigen3::Eigen
)

install(TARGETS bim_pose_hough
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
