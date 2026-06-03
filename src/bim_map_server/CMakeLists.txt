cmake_minimum_required(VERSION 3.8)
project(bim_map_server)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(ZLIB REQUIRED)

add_library(cnpy_vendor
  third_party/cnpy/cnpy.cpp
)
target_include_directories(cnpy_vendor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/cnpy>
)
target_compile_options(cnpy_vendor PRIVATE
  -Wno-unused-variable
  -Wno-unused-but-set-variable
)
target_link_libraries(cnpy_vendor PUBLIC ZLIB::ZLIB)

add_executable(bim_map_server
  src/bim_map_server_node.cpp
)
target_include_directories(bim_map_server PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/cnpy
)
ament_target_dependencies(bim_map_server
  rclcpp
  sensor_msgs
  nav_msgs
  visualization_msgs
  geometry_msgs
  pcl_conversions
)
target_link_libraries(bim_map_server
  cnpy_vendor
  nlohmann_json::nlohmann_json
)

install(TARGETS bim_map_server
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
