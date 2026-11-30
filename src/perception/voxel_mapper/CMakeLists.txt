cmake_minimum_required(VERSION 3.8)
project(voxel_mapper)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(voxel_mapper SHARED src/voxel_mapper.cpp)
target_link_libraries(voxel_mapper Eigen3::Eigen)
ament_target_dependencies(voxel_mapper rclcpp rclcpp_components sensor_msgs std_srvs tf2_ros tf2_eigen)
rclcpp_components_register_node(voxel_mapper PLUGIN "voxel_mapper::VoxelMapper" EXECUTABLE voxel_mapper_node)

install(TARGETS voxel_mapper LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)

ament_package()
