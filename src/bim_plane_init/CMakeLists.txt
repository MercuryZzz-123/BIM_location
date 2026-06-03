cmake_minimum_required(VERSION 3.8)
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()
project(bim_plane_init)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters segmentation sample_consensus)
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(ZLIB REQUIRED)
find_package(bim_msgs REQUIRED)

add_library(bim_plane_init_cnpy_vendor
  ../bim_map_server/third_party/cnpy/cnpy.cpp
)
target_include_directories(bim_plane_init_cnpy_vendor SYSTEM PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../bim_map_server/third_party/cnpy>
)
target_compile_options(bim_plane_init_cnpy_vendor PRIVATE
  -Wno-unused-variable
  -Wno-unused-but-set-variable
)
target_link_libraries(bim_plane_init_cnpy_vendor PUBLIC ZLIB::ZLIB)

add_executable(bim_plane_init_node
  src/bim_plane_init_node.cpp
)
target_include_directories(bim_plane_init_node SYSTEM PRIVATE
  ${PCL_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/../bim_map_server/third_party/cnpy
)
ament_target_dependencies(bim_plane_init_node
  rclcpp
  sensor_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_eigen
  pcl_conversions
  bim_msgs
)
target_link_libraries(bim_plane_init_node
  bim_plane_init_cnpy_vendor
  ${PCL_LIBRARIES}
  Eigen3::Eigen
  nlohmann_json::nlohmann_json
)

install(TARGETS bim_plane_init_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
