add_executable(epic_upstream_guide
  guide_node.cpp
  lidar_map/src/ikd_Tree.cpp lidar_map/src/sim_lio.cpp lidar_map/src/lidar_map_interface.cpp
  pointcloud_topo/src/topo_skeleton_graph.cpp pointcloud_topo/src/historical_odom_graph.cpp
  pointcloud_topo/src/bubble_split.cpp pointcloud_topo/src/parallel_bubble_astar.cpp
  frontier_manager/src/frontier_manager.cpp frontier_manager/src/global_planning.cpp
  frontier_manager/src/raycast.cpp frontier_manager/src/frontier_viszer.cpp
  path_searching/src/bubble_astar.cpp exploration_manager/src/fast_exploration_manager.cpp)
target_include_directories(epic_upstream_guide PRIVATE
  include lidar_map/include pointcloud_topo/include frontier_manager/include
  path_searching/include exploration_manager/include
  ${PROJECT_SOURCE_DIR}/include ${G}/utils/lkh_tsp_solver/include
  ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
target_compile_options(epic_upstream_guide PRIVATE -include epic_ros2/compat.hpp)
ament_target_dependencies(epic_upstream_guide ${ROS_DEPS})
target_link_libraries(epic_upstream_guide Eigen3::Eigen ${PCL_LIBRARIES} ${OpenCV_LIBS}
  OpenMP::OpenMP_CXX epic_lkh "${message_typesupport}")
add_dependencies(epic_upstream_guide epic_lkh_worker)
