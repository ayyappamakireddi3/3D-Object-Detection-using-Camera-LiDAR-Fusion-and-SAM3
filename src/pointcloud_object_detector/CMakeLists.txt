cmake_minimum_required(VERSION 3.8)
project(pointcloud_object_detector)

if(CMAKE_COMPILER_IS_GNUCXX OR
   CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)

add_executable(
  pointcloud_filter_node
  src/pointcloud_filter_node.cpp
)

target_include_directories(
  pointcloud_filter_node
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${PCL_INCLUDE_DIRS}
)

ament_target_dependencies(
  pointcloud_filter_node
  rclcpp
  sensor_msgs
  pcl_conversions
)

target_link_libraries(
  pointcloud_filter_node
  ${PCL_LIBRARIES}
)

add_definitions(${PCL_DEFINITIONS})

install(
  TARGETS pointcloud_filter_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()
endif()

ament_package()