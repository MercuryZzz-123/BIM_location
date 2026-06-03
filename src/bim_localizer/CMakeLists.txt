cmake_minimum_required(VERSION 3.8)
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()
project(bim_localizer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(ZLIB REQUIRED)
find_package(bim_msgs REQUIRED)

add_library(bim_localizer_cnpy_vendor
  ../bim_map_server/third_party/cnpy/cnpy.cpp
)
target_include_directories(bim_localizer_cnpy_vendor SYSTEM PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../bim_map_server/third_party/cnpy>
)
target_compile_options(bim_localizer_cnpy_vendor PRIVATE
  -Wno-unused-variable
  -Wno-unused-but-set-variable
)
target_link_libraries(bim_localizer_cnpy_vendor PUBLIC ZLIB::ZLIB)

add_executable(bim_localizer_node
  src/localizer_node.cpp
)
target_include_directories(bim_localizer_node SYSTEM PRIVATE
  ${PCL_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/../bim_map_server/third_party/cnpy
)
ament_target_dependencies(bim_localizer_node
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_eigen
  pcl_conversions
  bim_msgs
)
target_link_libraries(bim_localizer_node
  bim_localizer_cnpy_vendor
  ${PCL_LIBRARIES}
  Eigen3::Eigen
  nlohmann_json::nlohmann_json
)

install(TARGETS bim_localizer_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
