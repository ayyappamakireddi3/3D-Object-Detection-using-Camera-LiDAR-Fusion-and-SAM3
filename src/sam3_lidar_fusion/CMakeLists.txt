cmake_minimum_required(VERSION 3.8)
project(sam3_lidar_fusion)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sobits_interfaces REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)

add_executable(pointcloud_filter_node src/pointcloud_filter_node.cpp)
target_include_directories(pointcloud_filter_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${PCL_INCLUDE_DIRS}
)
ament_target_dependencies(pointcloud_filter_node rclcpp sensor_msgs pcl_conversions)
target_link_libraries(pointcloud_filter_node ${PCL_LIBRARIES})
target_compile_options(pointcloud_filter_node PRIVATE ${PCL_DEFINITIONS})

add_executable(sam3_lidar_fusion_node src/sam3_lidar_fusion_node.cpp)

target_include_directories(sam3_lidar_fusion_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(sam3_lidar_fusion_node
  rclcpp
  builtin_interfaces
  std_msgs
  sensor_msgs
  vision_msgs
  geometry_msgs
  sobits_interfaces
  pcl_conversions
  pcl_ros
  tf2_ros
)

target_link_libraries(sam3_lidar_fusion_node ${OpenCV_LIBS})

install(TARGETS
  sam3_lidar_fusion_node
  pointcloud_filter_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  set(ament_cmake_copyright_FOUND TRUE)

  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
