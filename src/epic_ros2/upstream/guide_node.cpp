#include <epic_planner/expl_data.h>
#include <epic_planner/fast_exploration_manager.h>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <tf2/utils.h>
#include "../src/global_planner/lidar_map/src/web_map_telemetry.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

namespace {
using namespace fast_planner;
using Vec = Eigen::Vector3f;
using Clock = std::chrono::steady_clock;
using Path = nav_msgs::msg::Path;
using Odom = nav_msgs::msg::Odometry;
using Cloud = sensor_msgs::msg::PointCloud2;
using Pose = geometry_msgs::msg::PoseStamped;
using Marker = visualization_msgs::msg::Marker;
using Bool = std_msgs::msg::Bool;
using Empty = std_msgs::msg::Empty;

int64_t stamp(const std_msgs::msg::Header &header) {
  return rclcpp::Time(header.stamp).nanoseconds();
}

Vec position(const Odom &odom) {
  const auto &p = odom.pose.pose.position;
  return {float(p.x), float(p.y), float(p.z)};
}

Vec velocity(const Odom &odom) {
  const auto &p = odom.twist.twist.linear;
  return {float(p.x), float(p.y), float(p.z)};
}

std::optional<std::pair<double, double>> segmentBox(const Vec &a, const Vec &b, const Vec &lo, const Vec &hi) {
  double first = 0., last = 1.;
  for (int i = 0; i < 3; ++i) {
    const double delta = double(b[i]) - a[i];
    if (delta == 0.) {
      if (a[i] < lo[i] || a[i] > hi[i]) return {};
      continue;
    }
    const double from = (double(lo[i]) - a[i]) / delta;
    const double to = (double(hi[i]) - a[i]) / delta;
    first = std::max(first, std::min(from, to));
    last = std::min(last, std::max(from, to));
    if (first > last) return {};
  }
  return std::pair{first, last};
}

class GuideNode {
  struct FlightBand {
    double low = 1., high = 0.;
    bool contains(float z) const {
      return std::isfinite(z) && z >= low - 1.e-5 && z <= high + 1.e-5;
    }
  };
  struct CloudInput {
    Cloud::ConstSharedPtr message;
    Odom::ConstSharedPtr odom;
  };
  struct PlanRequest {
    Odom::ConstSharedPtr odom;
    uint64_t generation;
    bool explore;
    bool revisit;
  };
  struct IssuedGuide {
    PointVector cells;
    Vec goal;
    uint64_t breadcrumb;
  };
  enum class PlanOutcome {
    Retry, GuidePublished, NoFrontier, LastGoalReached, StartFailed,
    RevisitRunning, RevisitObserved, RevisitBlocked
  };
  enum class RevisitPhase { Start, Return, Observe };

 public:
  explicit GuideNode(epic_ros::NodeHandle &nh) : node_(nh.native()) {
    nh.param("flight_height/min_z", min_z_, .3);
    nh.param("flight_height/max_z", max_z_, 9.5);
    nh.param("fsm/hardware_height_guard", height_guard_, false);
    nh.param("fsm/world_floor", world_floor_, -.4);
    nh.param("fsm/world_ceiling", world_ceiling_, 1.4);
    nh.param("fsm/height_margin", height_margin_, .03);
    nh.param("exploration/odom_in_world", odom_in_world_, false);
    nh.param("exploration/no_frontier_confirmation_s", no_frontier_confirmation_s_, 0.);
    nh.param("exploration/revisit_unobserved_guide", revisit_enabled_, false);
    if (!std::isfinite(no_frontier_confirmation_s_) || no_frontier_confirmation_s_ < 0.)
      throw std::invalid_argument("Invalid upstream EPIC no-frontier confirmation time");
    if (!std::isfinite(min_z_) || !std::isfinite(max_z_) || min_z_ >= max_z_ ||
        !std::isfinite(world_floor_) || !std::isfinite(world_ceiling_) ||
        !std::isfinite(height_margin_) || height_margin_ < 0. ||
        world_floor_ + 2. * height_margin_ >= world_ceiling_)
      throw std::invalid_argument("Invalid upstream EPIC flight envelope");
    if (odom_in_world_ && !height_guard_)
      throw std::invalid_argument("World odometry requires the fixed EPIC profile transform");

    auto &p = *planner_;
    nh.getParam("MaxTiltAngle", p.gcopter_config_->maxTiltAngle);
    nh.getParam("GravAcc", p.gcopter_config_->gravAcc);
    nh.getParam("MaxVelMag", p.gcopter_config_->maxVelMag);
    nh.getParam("yaw_max_vel", p.gcopter_config_->yaw_max_vel);
    p.lidar_map_interface_ = std::make_shared<LIOInterface>();
    p.parallel_path_finder_ = std::make_shared<ParallelBubbleAstar>();
    p.topo_graph_ = std::make_shared<TopoGraph>();
    p.fast_searcher_ = std::make_shared<FastSearcher>();
    p.graph_visualizer_ = std::make_shared<GraphVisualizer>();
    p.lidar_map_interface_->init(nh);
    bool web_map_enabled;
    nh.param("web_map/enabled", web_map_enabled, false);
    if (web_map_enabled) {
      web_map_ = std::make_unique<WebMapTelemetry>(*p.lidar_map_interface_->lp_, min_z_, max_z_);
    }
    p.parallel_path_finder_->init(nh, p.lidar_map_interface_);
    if (!std::isfinite(p.parallel_path_finder_->safe_distance_) || p.parallel_path_finder_->safe_distance_ <= 0.)
      throw std::invalid_argument("Upstream EPIC requires a positive obstacle clearance");
    p.topo_graph_->init(nh, p.lidar_map_interface_, p.parallel_path_finder_);
    p.fast_searcher_->init(p.topo_graph_, {});
    p.graph_visualizer_->init(nh);
    auto frontier = std::make_shared<FrontierManager>();
    frontier->init(nh, p.lidar_map_interface_, p.topo_graph_);
    frontier->track_view_cells = revisit_enabled_;
    frontier->viewpoint_in_flight_band = [this](const Vec &v) { return worker_band_.contains(v.z()); };
    explorer_.initialize(nh, frontier, planner_);

    guides_ = node_->create_publisher<Path>("/mission/exploration_path", rclcpp::QoS(1).transient_local());
    viewpoints_ = node_->create_publisher<Pose>("/epic/upstream_viewpoint", rclcpp::QoS(1).transient_local());
    states_ = node_->create_publisher<Marker>("/planning/state", 10);
    heartbeat_ = node_->create_publisher<Empty>("/planning/heartbeat", 1);
    std::string odom_topic, cloud_topic;
    nh.getParam("odometry_topic", odom_topic);
    nh.getParam("cloud_topic", cloud_topic);
    odom_sub_ = node_->create_subscription<Odom>(odom_topic, rclcpp::SensorDataQoS().keep_last(25),
        [this](Odom::ConstSharedPtr msg) { odometry(std::move(msg)); });
    cloud_sub_ = node_->create_subscription<Cloud>(cloud_topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](Cloud::ConstSharedPtr msg) { cloud(std::move(msg)); });
    trigger_sub_ = node_->create_subscription<Path>("/waypoint_generator/waypoints", 1,
        [this](const Path &msg) { trigger(msg); });
    manual_sub_ = node_->create_subscription<Bool>("/mission/st10_manual", 10, [this](const Bool &msg) {
      if (msg.data) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (active_) ++generation_;
        active_ = false;
        if (!anchor_changed_) fault_ = false;
        last_state_ = "WAIT_TRIGGER";
      }
    });
    if (height_guard_) {
      frame_sub_ = node_->create_subscription<Pose>("/zav/epic/profile_transform", rclcpp::QoS(1).transient_local(),
          [this](const Pose &msg) { frame(msg); });
    }
    timer_ = node_->create_wall_timer(std::chrono::milliseconds(100), [this] { tick(); });
    planner_thread_ = std::thread([this] {
      try {
        runPlanner();
      } catch (const std::exception &error) {
        if (rclcpp::ok()) {
          RCLCPP_FATAL(node_->get_logger(), "Upstream EPIC planning thread: %s", error.what());
          rclcpp::shutdown();
        }
      }
    });
  }

  ~GuideNode() {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      shutting_down_ = true;
    }
    work_ready_.notify_one();
    planner_thread_.join();
  }

 private:
  bool fresh(const std_msgs::msg::Header &h, double max_age) const {
    const auto ns = stamp(h);
    const double age = (node_->now().nanoseconds() - ns) * 1.e-9;
    return ns > 0 && age >= -.03 && age <= max_age;
  }
  bool frameReady() const {
    return !height_guard_ || (anchor_ && !anchor_changed_ &&
        Clock::now() - frame_rx_ < std::chrono::milliseconds(600));
  }
  // The flight state and input queues are accessed under state_mutex_.
  FlightBand flightBand() const {
    if (!frameReady()) return {};
    const double offset = anchor_ ? anchor_->pose.position.z : 0.;
    const auto lo = height_guard_ ? std::max(min_z_, world_floor_ + offset + height_margin_) : min_z_;
    const auto hi = height_guard_ ? std::min(max_z_, world_ceiling_ + offset - height_margin_) : max_z_;
    return {lo, hi};
  }
  void frame(const Pose &msg) {
    if (msg.header.frame_id != "epic_profile" || !fresh(msg.header, .5)) return;
    const auto &p = msg.pose.position;
    const auto &q = msg.pose.orientation;
    Eigen::Vector3d point(p.x, p.y, p.z);
    Eigen::Quaterniond axis(q.w, q.x, q.y, q.z);
    if (!point.allFinite() || !axis.coeffs().allFinite() || std::abs(axis.norm() - 1.) > .02) return;
    if (odom_in_world_ && std::abs(q.x) + std::abs(q.y) > 1.e-6) return;
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (anchor_) {
      const auto &a = anchor_->pose.position;
      const auto &r = anchor_->pose.orientation;
      if ((point - Eigen::Vector3d(a.x, a.y, a.z)).norm() > 1.e-4 ||
          axis.normalized().angularDistance(Eigen::Quaterniond(r.w, r.x, r.y, r.z).normalized()) > 1.e-4) {
        anchor_changed_ = true;
        if (active_) stop("profile transform changed");
        return;
      }
    } else if (odom_in_world_) {
      world_to_profile_ = axis.normalized();
      profile_translation_ = point;
    }
    anchor_ = msg;
    frame_rx_ = Clock::now();
  }
  void odometry(Odom::ConstSharedPtr msg) {
    if (msg->header.frame_id != "world" || !fresh(msg->header, .4) ||
        !position(*msg).allFinite() || !velocity(*msg).allFinite()) return;
    const auto &q = msg->pose.pose.orientation;
    const Eigen::Quaterniond axis(q.w, q.x, q.y, q.z);
    if (!axis.coeffs().allFinite() || std::abs(axis.norm() - 1.) > .02) return;
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!odoms_.empty() && stamp(msg->header) <= stamp(odoms_.back()->header)) return;
    if (odom_in_world_) {
      if (!frameReady() || msg->child_frame_id != "argo_body" || odom_sub_->get_publisher_count() != 1) return;
      auto profile = std::make_shared<Odom>(*msg);
      auto &p = profile->pose.pose.position;
      auto &v = profile->twist.twist.linear;
      const Eigen::Vector3d shifted = world_to_profile_ * Eigen::Vector3d(p.x, p.y, p.z) + profile_translation_;
      const Eigen::Vector3d rotated = world_to_profile_ * Eigen::Vector3d(v.x, v.y, v.z);
      const Eigen::Quaterniond heading = world_to_profile_ * axis;
      p.x = shifted.x(); p.y = shifted.y(); p.z = shifted.z();
      v.x = rotated.x(); v.y = rotated.y(); v.z = rotated.z();
      auto &orientation = profile->pose.pose.orientation;
      orientation.w = heading.w(); orientation.x = heading.x();
      orientation.y = heading.y(); orientation.z = heading.z();
      // The measurement stamp and body-frame angular velocity are invariant.
      msg = std::move(profile);
    }
    if (active_ && revisit_enabled_) appendBreadcrumb(position(*msg), .20f);
    odoms_.push_back(std::move(msg));
    while (odoms_.size() > 100) odoms_.pop_front();
  }
  void cloud(Cloud::ConstSharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!frameReady() || msg->header.frame_id != "world" || !fresh(msg->header, .4) ||
        stamp(msg->header) <= last_matched_cloud_ || msg->width == 0 || msg->height == 0 ||
        msg->data.empty() || odoms_.empty()) return;
    const auto time = stamp(msg->header);
    auto pose = std::min_element(odoms_.begin(), odoms_.end(), [time](const auto &a, const auto &b) {
      return std::abs(stamp(a->header) - time) < std::abs(stamp(b->header) - time);
    });
    if (std::abs(stamp((*pose)->header) - time) > 120000000) return;
    last_matched_cloud_ = time;
    pending_cloud_ = CloudInput{std::move(msg), *pose};
    work_ready_.notify_one();
  }
  // Only the planning thread modifies the point-cloud map and its topology.
  void applyCloud(const CloudInput &input) {
    const auto &msg = input.message;
    auto &map = *planner_->lidar_map_interface_;
    map.updateCloudMapOdometry(msg, input.odom);
    if (map.ld_->first_map_flag_ || map.ld_->lidar_cloud_.empty()) return;
    if (web_map_) web_map_->observe(map.ld_->lidar_cloud_.points, position(*input.odom), msg->header);
    std::vector<ClusterInfo::Ptr> updated;
    std::vector<int> removed;
    explorer_.frontier_manager_ptr_->updateFrontierClusters(updated, removed);
    for (auto &cluster : updated) cluster->odom_id_ = int(planner_->topo_graph_->history_odom_nodes_.size()) - 1;
    applied_cloud_stamp_ = stamp(msg->header);
    std::lock_guard<std::mutex> lock(state_mutex_);
    map_ready_ = true;
  }
  const char *sensorFault() const {
    if (!frameReady()) return "profile transform unavailable or stale";
    if (odom_in_world_ && odom_sub_->get_publisher_count() != 1) return "world odometry requires one publisher";
    if (odoms_.empty() || !fresh(odoms_.back()->header, .4)) return "profile odometry unavailable or stale";
    if (!map_ready_ || node_->now().nanoseconds() - last_matched_cloud_ > 500000000)
      return "matched LiDAR cloud unavailable or stale";
    return nullptr;
  }
  bool sensorsReady() const { return sensorFault() == nullptr; }
  void trigger(const Path &msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (active_ || fault_ || last_state_ == "FINISH" || msg.poses.empty() || !fresh(msg.header, .8) ||
        !sensorsReady() || !flightBand().contains(position(*odoms_.back()).z())) return;
    ++generation_;
    active_ = true;
    revisit_active_ = false;
    breadcrumbs_.clear();
    first_breadcrumb_ = 0;
    if (revisit_enabled_) appendBreadcrumb(position(*odoms_.back()), .20f);
    last_state_ = "PLAN_TRAJ";
    next_plan_ = Clock::time_point{};
    no_frontier_since_.reset();
    emitState(last_state_);
  }
  void emitState(const std::string &state) {
    Marker msg;
    msg.header.stamp = node_->now();
    msg.header.frame_id = "world";
    msg.text = state;
    states_->publish(msg);
  }
  void stop(const char *reason, const char *state = "CAUTION") {
    ++generation_;
    active_ = false;
    fault_ = true;
    fault_state_ = state;
    emitState(fault_state_);
    RCLCPP_WARN(node_->get_logger(), "Upstream EPIC: %s; holding through SUPER", reason);
  }
  void finish(const char *reason) {
    ++generation_;
    active_ = false;
    last_state_ = "FINISH";
    emitState(last_state_);
    RCLCPP_INFO(node_->get_logger(), "Upstream EPIC: FINISH (%s)", reason);
  }
  bool clearEdge(const Vec &a, const Vec &b) const {
    auto &map = *planner_->lidar_map_interface_;
    const auto &cfg = *map.lp_;
    std::vector<std::pair<double, double>> spans;
    for (int i = 0; i < cfg.dead_area_num_; ++i) {
      if (segmentBox(a, b, cfg.dead_area_min_boundary_vec_[i], cfg.dead_area_max_boundary_vec_[i])) return false;
    }
    for (int i = 0; i < cfg.box_num_; ++i) {
      const auto span = segmentBox(a, b, cfg.global_box_min_boundary_vec_[i], cfg.global_box_max_boundary_vec_[i]);
      if (span) spans.push_back(*span);
    }
    std::sort(spans.begin(), spans.end());
    double covered = 0.;
    for (const auto &s : spans) {
      if (s.first > covered) break;
      covered = std::max(covered, s.second);
    }
    if (covered < 1.) return false;
    const float distance = (b - a).norm();
    const auto steps = std::max(1, int(std::ceil(distance / .08f)));
    const double clearance = planner_->parallel_path_finder_->safe_distance_ + .5 * distance / steps + .001;
    for (int i = 0; i <= steps; ++i) {
      const Vec sample = a + (b - a) * (float(i) / steps);
      if (map.getDisToOcc(sample) < clearance) return false;
    }
    return true;
  }
  std::vector<Vec> checkedGuide(const Vec &start, const Vec &goal, const std::vector<Vec> &raw) const {
    if (raw.size() < 2 || (raw.front() - start).norm() > .25f ||
        (raw.back() - goal).norm() > .05f) return {};
    std::vector<Vec> path{start};
    for (const auto &point : raw) {
      if (!point.allFinite() || !worker_band_.contains(point.z())) return {};
      const Vec from = path.back();
      const float length = (point - from).norm();
      if (length < .01f) continue;
      if (!std::isfinite(length) || length > 100.f || !clearEdge(from, point)) return {};
      const int pieces = int(std::ceil(length));
      for (int i = 1; i <= pieces; ++i) path.push_back(from + (point - from) * (float(i) / pieces));
      if (path.size() > 200) return {};
    }
    if (path.size() < 2 || (path.back() - start).norm() < .15f) return {};
    return path;
  }
  Pose pose(const Path &guide, const Vec &v, double yaw) const {
    Pose p;
    p.header = guide.header;
    p.pose.position.x = v.x();
    p.pose.position.y = v.y();
    p.pose.position.z = v.z();
    p.pose.orientation.z = std::sin(yaw * .5);
    p.pose.orientation.w = std::cos(yaw * .5);
    return p;
  }
  void refreshTopology(const Odom &odom) {
    auto &graph = *planner_->topo_graph_;
    Vec here = position(odom);
    float yaw = tf2::getYaw(odom.pose.pose.orientation);
    graph.getRegionsToUpdate();
    graph.updateSkeleton();
    graph.updateOdomNode(here, yaw);
    graph.updateHistoricalOdoms();
  }
  bool currentPlan(const PlanRequest &request) const {
    return !shutting_down_ && active_ && request.generation == generation_ && rclcpp::ok();
  }
  // Called under state_mutex_, preserving the index even when old points expire.
  void appendBreadcrumb(const Vec &here, float spacing) {
    if (!breadcrumbs_.empty() && (breadcrumbs_.back() - here).squaredNorm() < spacing * spacing) return;
    breadcrumbs_.push_back(here);
    if (breadcrumbs_.size() > 160) {
      breadcrumbs_.pop_front();
      ++first_breadcrumb_;
    }
  }

  void rememberGuide(const Vec &departure, const Vec &goal, const PointVector &cells) {
    auto &frontier = *explorer_.frontier_manager_ptr_;
    if (deferred_ && frontier.unobservedCells(deferred_->cells).empty()) deferred_.reset();
    const bool same_region = issued_ && frontier.sameFrontier(issued_->cells, cells);
    if (issued_ && !same_region) {
      auto remaining = frontier.unobservedCells(issued_->cells);
      // Keep one target. Prefer the region with more unconfirmed sightlines;
      // ties keep the most recent abandoned guide.
      if (!remaining.empty() && (!deferred_ || deferred_->breadcrumb < first_breadcrumb_ ||
          remaining.size() >= frontier.unobservedCells(deferred_->cells).size())) {
        deferred_ = IssuedGuide{std::move(remaining), issued_->goal, issued_->breadcrumb};
        RCLCPP_INFO(node_->get_logger(), "Upstream EPIC: deferred guide [%.2f %.2f %.2f] (%zu unobserved cells)",
                    deferred_->goal.x(), deferred_->goal.y(), deferred_->goal.z(), deferred_->cells.size());
      }
    }
    if (!same_region) {
      appendBreadcrumb(departure, .03f);
      issued_ = IssuedGuide{cells, goal, first_breadcrumb_ + breadcrumbs_.size() - 1};
    } else {
      issued_->goal = goal;
      if (frontier.unobservedCells(issued_->cells).empty()) issued_->cells = cells;
    }
    frontier.watchFrontiers(&issued_->cells, deferred_ ? &deferred_->cells : nullptr);
  }

  PlanOutcome planFrontier(const PlanRequest &request) {
    const auto begin = Clock::now();
    const auto &odom = *request.odom;
    const Vec here = position(odom);
    const Vec moving = velocity(odom);
    auto &p = *planner_;
    const double yaw = tf2::getYaw(odom.pose.pose.orientation);
    p.local_data_.curr_yaw_ = yaw;
    const auto &graph = p.topo_graph_;
    refreshTopology(odom);
    if (graph->odom_node_->neighbors_.empty()) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                           "Upstream EPIC: odometry has no connection to the topology");
      return PlanOutcome::Retry;
    }
    const auto &tour = explorer_.ed_->global_tour_;
    // Match the upstream PLAN_TRAJ check against the current tour before
    // a new global solve can replace its last viewpoint.
    if (tour_generation_ == request.generation && tour.size() == 2) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (currentPlan(request) && (tour[1] - position(*odoms_.back())).norm() < .10f)
        return PlanOutcome::LastGoalReached;
    }
    const auto result = explorer_.planGlobalPath(here.cast<double>(), moving.cast<double>());
    if (result == NO_FRONTIER) return PlanOutcome::NoFrontier;
    if (result == START_FAIL) return PlanOutcome::StartFailed;
    if (result != SUCCEED) return PlanOutcome::Retry;
    tour_generation_ = request.generation;
    if (tour.size() < 2) return PlanOutcome::NoFrontier;
    const Vec goal = tour[1];
    if (!goal.allFinite() || !worker_band_.contains(goal.z())) return PlanOutcome::Retry;

    Path message;
    message.header.frame_id = "world";
    message.header.stamp = node_->now();
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!currentPlan(request)) return PlanOutcome::Retry;
      if (tour.size() == 2 && (goal - position(*odoms_.back())).norm() < .10f)
        return PlanOutcome::LastGoalReached;
      viewpoints_->publish(pose(message, goal, p.local_data_.end_yaw_));
    }
    std::vector<Vec> raw;
    auto &end = explorer_.ed_->next_goal_node_;
    if ((end->center_ - goal).norm() < .01f) {
      if (p.fast_searcher_->search(graph->odom_node_, moving, end, .2, raw) != BubbleAstar::REACH_END) raw.clear();
    }
    auto route = checkedGuide(here, goal, raw);
    if (route.empty()) {
      const int status = p.parallel_path_finder_->search(here, goal, raw, .2);
      if (status == ParallelBubbleAstar::START_FAIL) return PlanOutcome::StartFailed;
      if (status != ParallelBubbleAstar::REACH_END) return PlanOutcome::Retry;
      route = checkedGuide(here, goal, raw);
    }
    const auto *selected = explorer_.selected_frontier_.get();
    const auto *cells = revisit_enabled_ && selected ? &selected->best_view_cells_ : nullptr;
    if (route.empty() || !publishGuide(request, begin, goal, p.local_data_.end_yaw_, std::move(route), cells))
      return PlanOutcome::Retry;
    return PlanOutcome::GuidePublished;
  }

  PlanOutcome revisitGuide(const PlanRequest &request) {
    const auto begin = Clock::now();
    auto &frontier = *explorer_.frontier_manager_ptr_;
    const auto remaining = frontier.unobservedCells(deferred_->cells);
    if (remaining.empty()) {
      deferred_.reset();
      issued_.reset();
      frontier.watchFrontiers(nullptr, nullptr);
      tour_generation_ = 0;
      RCLCPP_INFO(node_->get_logger(), "Upstream EPIC: deferred frontier observed");
      return PlanOutcome::RevisitObserved;
    }
    const auto &odom = *request.odom;
    const Vec here = position(odom);
    if (revisit_phase_ != RevisitPhase::Start && begin >= revisit_deadline_)
      return PlanOutcome::RevisitBlocked;
    const bool settled = revisit_phase_ != RevisitPhase::Start &&
        (here - revisit_goal_).norm() <= .35f && velocity(odom).norm() <= .25f;
    if (revisit_phase_ != RevisitPhase::Start && !settled) {
      revisit_arrived_.reset();
      return PlanOutcome::RevisitRunning;
    }
    if (revisit_phase_ == RevisitPhase::Observe) {
      if (!revisit_arrived_) revisit_arrived_ = begin;
      return begin - *revisit_arrived_ < std::chrono::milliseconds(1500) ?
          PlanOutcome::RevisitRunning : PlanOutcome::RevisitBlocked;
    }

    refreshTopology(odom);
    if (const auto view = frontier.revisitViewpoint(remaining, deferred_->goal)) {
      const auto &[goal, yaw] = *view;
      std::vector<Vec> raw{here, goal};
      auto route = checkedGuide(here, goal, raw);
      if (route.empty() && planner_->parallel_path_finder_->search(here, goal, raw, .2) == ParallelBubbleAstar::REACH_END)
        route = checkedGuide(here, goal, raw);
      if (publishRevisit(request, begin, goal, yaw, std::move(route), RevisitPhase::Observe))
        return PlanOutcome::GuidePublished;
    }
    if (revisit_phase_ == RevisitPhase::Return) return PlanOutcome::RevisitBlocked;

    std::vector<Vec> reverse_path{here};
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!currentPlan(request) || deferred_->breadcrumb < first_breadcrumb_ || breadcrumbs_.empty())
        return PlanOutcome::RevisitBlocked;
      const auto anchor = deferred_->breadcrumb - first_breadcrumb_;
      if (anchor >= breadcrumbs_.size()) return PlanOutcome::RevisitBlocked;
      for (size_t i = breadcrumbs_.size(); i > anchor; --i) reverse_path.push_back(breadcrumbs_[i - 1]);
    }
    const Vec goal = reverse_path.back();
    auto route = checkedGuide(here, goal, reverse_path);
    const double yaw = tf2::getYaw(odom.pose.pose.orientation);
    return publishRevisit(request, begin, goal, yaw, std::move(route), RevisitPhase::Return) ?
        PlanOutcome::GuidePublished : PlanOutcome::RevisitBlocked;
  }

  bool publishRevisit(const PlanRequest &request, Clock::time_point begin, const Vec &goal, double yaw,
                      std::vector<Vec> route, RevisitPhase phase) {
    if (route.empty()) return false;
    double length = 0.;
    for (size_t i = 1; i < route.size(); ++i) length += (route[i] - route[i - 1]).norm();
    if (!publishGuide(request, begin, goal, yaw, std::move(route))) return false;
    revisit_phase_ = phase;
    revisit_goal_ = goal;
    revisit_arrived_.reset();
    revisit_deadline_ = Clock::now() + std::chrono::seconds(int(std::clamp(10. + 4. * length, 12., 60.)));
    RCLCPP_INFO(node_->get_logger(), "Upstream EPIC: %s to [%.2f %.2f %.2f], %.2f m",
                phase == RevisitPhase::Return ? "returning along checked flight history" : "revisiting unobserved frontier",
                goal.x(), goal.y(), goal.z(), length);
    return true;
  }

  bool publishGuide(const PlanRequest &request, Clock::time_point begin, const Vec &goal,
                    double goal_yaw, std::vector<Vec> route, const PointVector *cells = nullptr) {
    // A new scan may have arrived during the solve. Apply it before checking
    // the route again from the latest aircraft position.
    std::optional<CloudInput> cloud;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!currentPlan(request) || !sensorsReady()) return false;
      cloud = std::exchange(pending_cloud_, std::nullopt);
      worker_band_ = flightBand();
    }
    if (cloud) applyCloud(*cloud);
    Vec departure;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!currentPlan(request) || !sensorsReady()) return false;
      departure = position(*odoms_.back());
      worker_band_ = flightBand();
    }
    route.front() = departure;
    route = checkedGuide(departure, goal, route);
    if (route.empty()) return false;
    Path message;
    message.header.frame_id = "world";
    message.header.stamp = node_->now();
    for (size_t i = 0; i < route.size(); ++i) {
      double heading = goal_yaw;
      if (i + 1 < route.size()) {
        const Vec delta = route[i + 1] - route[i];
        if (delta.head<2>().norm() > .01f) heading = std::atan2(delta.y(), delta.x());
      }
      message.poses.push_back(pose(message, route[i], heading));
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!currentPlan(request) || !sensorsReady() ||
        !flightBand().contains(position(*odoms_.back()).z()) ||
        (position(*odoms_.back()) - departure).norm() > .25f ||
        node_->now().nanoseconds() - applied_cloud_stamp_ > 500000000 ||
        Clock::now() - begin > std::chrono::milliseconds(750)) return false;
    guides_->publish(message);
    if (cells && !cells->empty()) rememberGuide(departure, goal, *cells);
    return true;
  }

  void requestPlan(bool explore) {
    planning_ = true;
    pending_plan_ = PlanRequest{odoms_.back(), generation_, explore, revisit_active_};
    work_ready_.notify_one();
  }
  void runPlanner() {
    for (;;) {
      std::optional<CloudInput> cloud;
      std::optional<PlanRequest> request;
      {
        std::unique_lock<std::mutex> lock(state_mutex_);
        work_ready_.wait(lock, [this] { return shutting_down_ || pending_cloud_ || pending_plan_; });
        if (shutting_down_) return;
        cloud = std::exchange(pending_cloud_, std::nullopt);
        request = std::exchange(pending_plan_, std::nullopt);
        worker_band_ = flightBand();
      }
      if (cloud) applyCloud(*cloud);
      if (!request) continue;

      if (revisit_enabled_ && memory_generation_ != request->generation) {
        memory_generation_ = request->generation;
        issued_.reset();
        deferred_.reset();
        revisit_attempted_ = false;
        explorer_.frontier_manager_ptr_->watchFrontiers(nullptr, nullptr);
      }
      PlanOutcome outcome = PlanOutcome::Retry;
      if (request->explore)
        outcome = request->revisit ? revisitGuide(*request) : planFrontier(*request);
      else refreshTopology(*request->odom);

      std::lock_guard<std::mutex> lock(state_mutex_);
      planning_ = false;
      if (shutting_down_ || request->generation != generation_ || !rclcpp::ok()) continue;
      const auto now = Clock::now();
      next_plan_ = now + std::chrono::milliseconds(request->explore ? 350 : 500);
      if (!request->explore) continue;
      if (outcome == PlanOutcome::NoFrontier) {
        if (!no_frontier_since_) {
          no_frontier_since_ = now;
          if (no_frontier_confirmation_s_ > 0.)
            RCLCPP_INFO(node_->get_logger(), "Upstream EPIC: no reachable frontier viewpoint; replanning for %.2f s before FINISH",
                        no_frontier_confirmation_s_);
        }
      } else {
        if (no_frontier_since_ && outcome == PlanOutcome::GuidePublished)
          RCLCPP_INFO(node_->get_logger(), "Upstream EPIC: guide recovered during no-frontier confirmation");
        no_frontier_since_.reset();
      }
      if (const auto reason = sensorFault()) {
        stop(reason);
      } else if (!flightBand().contains(position(*odoms_.back()).z())) {
        stop("measured altitude outside the flight envelope");
      } else if (outcome == PlanOutcome::RevisitBlocked) {
        stop("deferred frontier remains unobserved", "UNEXPLORED_BLOCKED");
      } else if (outcome == PlanOutcome::RevisitObserved) {
        revisit_active_ = false;
        last_state_ = "PLAN_TRAJ";
        emitState(last_state_);
      } else if (outcome == PlanOutcome::LastGoalReached ||
                 (no_frontier_since_ && now - *no_frontier_since_ >=
                  std::chrono::duration<double>(no_frontier_confirmation_s_))) {
        if (deferred_ && !explorer_.frontier_manager_ptr_->unobservedCells(deferred_->cells).empty()) {
          if (revisit_attempted_) {
            stop("deferred frontier remains after the allowed revisit", "UNEXPLORED_BLOCKED");
          } else {
            revisit_active_ = revisit_attempted_ = true;
            revisit_phase_ = RevisitPhase::Start;
            no_frontier_since_.reset();
            last_state_ = "REVISIT";
            emitState(last_state_);
            RCLCPP_INFO(node_->get_logger(), "Upstream EPIC: checking deferred frontier before FINISH");
          }
        } else {
          explorer_.frontier_manager_ptr_->watchFrontiers(nullptr, nullptr);
          finish(outcome == PlanOutcome::LastGoalReached ? "within 0.10 m of the last viewpoint" :
                 "no reachable frontier viewpoint");
        }
      } else if (outcome == PlanOutcome::StartFailed) {
        stop("path search could not start from the current position");
      } else {
        last_state_ = request->revisit ? "REVISIT" :
            outcome == PlanOutcome::GuidePublished ? "EXEC_TRAJ" : "PLAN_TRAJ";
        emitState(last_state_);
      }
    }
  }
  void tick() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    heartbeat_->publish(Empty{});
    if (fault_) {
      emitState(fault_state_);
      return;
    }
    if (!active_) {
      // SUPER acknowledges FINISH by publishing a manual reset.
      if (last_state_ == "FINISH") {
        emitState(last_state_);
        return;
      }
      const bool ready = sensorsReady();
      emitState(ready ? "WAIT_TRIGGER" : "INIT");
      // The original planner builds topology while waiting for the trigger.
      // Keep the aircraft idle, but let its first solve use the observed map.
      if (ready && !planning_ && Clock::now() >= next_plan_) requestPlan(false);
      return;
    }
    if (const auto *reason = sensorFault()) {
      stop(reason);
      return;
    }
    if (!flightBand().contains(position(*odoms_.back()).z())) {
      stop("measured altitude outside the flight envelope");
      return;
    }
    const auto now = Clock::now();
    if (planning_ || now < next_plan_) {
      emitState(last_state_);
      return;
    }
    last_state_ = revisit_active_ ? "REVISIT" : "PLAN_TRAJ";
    emitState(last_state_);
    requestPlan(true);
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<FastPlannerManager> planner_ = std::make_shared<FastPlannerManager>();
  std::unique_ptr<WebMapTelemetry> web_map_;
  FastExplorationManager explorer_;
  FlightBand worker_band_;
  int64_t applied_cloud_stamp_ = 0;
  std::mutex state_mutex_;
  std::condition_variable work_ready_;
  std::thread planner_thread_;
  std::optional<CloudInput> pending_cloud_;
  std::optional<PlanRequest> pending_plan_;
  uint64_t generation_ = 0;
  uint64_t tour_generation_ = 0;
  uint64_t memory_generation_ = 0;
  uint64_t first_breadcrumb_ = 0;
  std::deque<Vec> breadcrumbs_;
  std::optional<IssuedGuide> issued_, deferred_;
  bool revisit_enabled_ = false, revisit_active_ = false, revisit_attempted_ = false;
  RevisitPhase revisit_phase_ = RevisitPhase::Start;
  Vec revisit_goal_;
  Clock::time_point revisit_deadline_;
  std::optional<Clock::time_point> revisit_arrived_;
  bool shutting_down_ = false, planning_ = false, map_ready_ = false;
  std::deque<Odom::ConstSharedPtr> odoms_;
  rclcpp::Publisher<Path>::SharedPtr guides_;
  rclcpp::Publisher<Pose>::SharedPtr viewpoints_;
  rclcpp::Publisher<Marker>::SharedPtr states_;
  rclcpp::Publisher<Empty>::SharedPtr heartbeat_;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
  rclcpp::Subscription<Path>::SharedPtr trigger_sub_;
  rclcpp::Subscription<Bool>::SharedPtr manual_sub_;
  rclcpp::Subscription<Pose>::SharedPtr frame_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::optional<Pose> anchor_;
  Eigen::Quaterniond world_to_profile_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d profile_translation_ = Eigen::Vector3d::Zero();
  bool odom_in_world_ = false;
  bool anchor_changed_ = false, active_ = false, fault_ = false, height_guard_ = false;
  double min_z_, max_z_, world_floor_, world_ceiling_, height_margin_;
  double no_frontier_confirmation_s_;
  int64_t last_matched_cloud_ = 0;
  Clock::time_point frame_rx_{}, next_plan_{};
  std::optional<Clock::time_point> no_frontier_since_;
  std::string last_state_ = "INIT";
  std::string fault_state_ = "CAUTION";
};
}

int main(int argc, char **argv) {
  epic_ros::init(argc, argv, "epic_upstream_guide");
  try {
    epic_ros::NodeHandle nh("~");
    GuideNode guide(nh);
    epic_ros::spin();
  } catch (const std::exception &error) {
    RCLCPP_FATAL(epic_ros::node()->get_logger(), "%s", error.what());
    return 1;
  }
  return 0;
}
