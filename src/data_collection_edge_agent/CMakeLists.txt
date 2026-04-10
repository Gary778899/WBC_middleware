cmake_minimum_required(VERSION 3.8)
project(data_collection_edge_agent)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(mcap_vendor REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZeroMQ REQUIRED libzmq)

add_executable(data_collection_edge_agent_node
  src/data_collection_edge_agent_node.cpp
)

target_include_directories(data_collection_edge_agent_node PRIVATE
  include
  ${ZeroMQ_INCLUDE_DIRS}
)

target_link_libraries(data_collection_edge_agent_node
  ${ZeroMQ_LIBRARIES}
)

ament_target_dependencies(data_collection_edge_agent_node
  rclcpp
  sensor_msgs
  rosbag2_cpp
  rosbag2_storage
  mcap_vendor
)

install(TARGETS data_collection_edge_agent_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
