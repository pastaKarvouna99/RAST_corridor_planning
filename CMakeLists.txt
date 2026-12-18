cmake_minimum_required(VERSION 3.14.4)
project(rast_corridor_planning)

add_definitions(-std=c++17 -g -O3 -ftree-vectorize -ffast-math -march=native -lpthread)

find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
set(Eigen3_INCLUDE_DIRS ${EIGEN3_INCLUDE_DIR})

# Find packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(gazebo_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(decomp_ros_msgs REQUIRED)

add_definitions(${PCL_DEFINITIONS})


find_package(osqp REQUIRED)


include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${Eigen3_INCLUDE_DIRS}
)


add_library(MINIMUM_SNAP_CORRIDOR
        src/corridor_minisnap.cpp
        )
ament_target_dependencies(MINIMUM_SNAP_CORRIDOR
        rclcpp
        )
target_link_libraries(MINIMUM_SNAP_CORRIDOR
        osqp::osqp
)
include_directories(/usr/local/include/munkres)
set(MunkresLIB
        /usr/local/lib/libmunkres.a
        )

add_executable(map_sim_example src/map_sim_example.cpp)
target_link_libraries(map_sim_example ${PCL_LIBRARIES} ${MunkresLIB})
ament_target_dependencies(map_sim_example
   rclcpp
   std_msgs
   sensor_msgs
   message_filters
   image_transport
   pcl_conversions
   visualization_msgs
   geometry_msgs
   gazebo_msgs
)


add_executable(planning_node src/planning_node.cpp)
target_link_libraries(planning_node ${PCL_LIBRARIES} ${MunkresLIB} MINIMUM_SNAP_CORRIDOR osqp::osqp)
ament_target_dependencies(planning_node
   rclcpp
   std_msgs
   sensor_msgs
   message_filters
   image_transport
   visualization_msgs
   geometry_msgs
   gazebo_msgs
   nav_msgs
   trajectory_msgs
   decomp_ros_msgs
)

# Setting installation Rules
install(TARGETS map_sim_example planning_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY cfg rviz launch
  DESTINATION share/${PROJECT_NAME}
)

# Register and export the ROS2 package
ament_package()
