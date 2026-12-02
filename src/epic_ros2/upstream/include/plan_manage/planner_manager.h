#pragma once

#include <path_searching/bubble_astar.h>
#include <pointcloud_topo/graph_visualizer.hpp>

namespace fast_planner {

// The fields read by upstream global planning. SUPER owns trajectory generation.
class FastPlannerManager {
public:
  using Ptr = std::shared_ptr<FastPlannerManager>;
  struct CostParameters {
    double maxTiltAngle = 0.5;
    double gravAcc = 9.80665;
    double maxVelMag = 1.0;
    double yaw_max_vel = 1.0;
  };
  struct State {
    double curr_yaw_ = 0.0;
    double end_yaw_ = 0.0;
  } local_data_;

  std::unique_ptr<CostParameters> gcopter_config_ = std::make_unique<CostParameters>();
  TopoGraph::Ptr topo_graph_;
  LIOInterface::Ptr lidar_map_interface_;
  ParallelBubbleAstar::Ptr parallel_path_finder_;
  FastSearcher::Ptr fast_searcher_;
  GraphVisualizer::Ptr graph_visualizer_;
};

}  // namespace fast_planner
