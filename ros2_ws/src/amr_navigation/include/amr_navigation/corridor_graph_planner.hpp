#ifndef AMR_NAVIGATION__CORRIDOR_GRAPH_PLANNER_HPP_
#define AMR_NAVIGATION__CORRIDOR_GRAPH_PLANNER_HPP_

#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"

namespace amr_navigation
{

struct GraphNode
{
  std::string id;
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  bool is_terminal{false};
  std::string station_type{"waypoint"};
  bool has_approach_pose{false};
  double approach_x{0.0};
  double approach_y{0.0};
  double approach_yaw{0.0};
};

struct GraphEdge
{
  int from_idx{-1};
  int to_idx{-1};
  std::string from_id;
  std::string to_id;
  double length{0.0};
  double width{2.0};
  double speed_limit{0.55};
  bool narrow_aisle{false};
  bool is_station_spur{false};
  std::string mutex_group;
};

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

class CorridorGraphPlanner : public nav2_core::GlobalPlanner
{
public:
  CorridorGraphPlanner() = default;
  ~CorridorGraphPlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override;

private:
  bool loadLayoutGraph(const std::string & yaml_path);
  void onConstraintsMsg(const std_msgs::msg::String::SharedPtr msg);

  bool isEdgeBlockedLocked(
    const GraphEdge & edge,
    const std::set<std::pair<std::string, std::string>> & blocked_edges,
    const std::unordered_map<std::string, std::string> & narrow_owners) const;

  bool isPointCollisionFree(double wx, double wy) const;
  bool isSegmentCollisionFree(const Point2D & a, const Point2D & b, double step = 0.08) const;

  std::vector<Point2D> smoothAndDensify(
    const std::vector<Point2D> & raw_pts,
    double fillet_radius,
    double resolution) const;

  void publishPlanMeta(
    const std::vector<std::string> & wp_seq,
    double total_len_m,
    size_t blocked_count,
    const std::string & goal_station,
    uint64_t plan_version,
    bool strategic_aligned,
    const std::string & replan_reason);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("CorridorGraphPlanner")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};

  std::string name_;
  std::string global_frame_{"map"};
  std::string layout_config_;
  std::string robot_id_;
  std::string constraints_topic_{"/fleet/corridor_constraints"};
  double path_resolution_{0.05};
  double corner_fillet_radius_{0.48};
  double direct_goal_threshold_{1.25};
  bool costmap_check_enabled_{true};
  double replan_cooldown_s_{3.0};
  double replan_hysteresis_s_{2.5};
  double replan_hysteresis_ratio_{0.12};

  // Unified graph loaded from single-source-of-truth warehouse layout YAML
  std::vector<GraphNode> nodes_;
  std::unordered_map<std::string, int> id_to_idx_;
  std::vector<GraphEdge> edges_;
  std::vector<std::vector<int>> adj_;

  // Live Open-RMF / CorridorNetworkManager dynamic constraints & strategic corridor route
  mutable std::mutex constraints_mutex_;
  std::set<std::pair<std::string, std::string>> blocked_edges_;
  std::unordered_map<std::string, std::string> narrow_mutex_owners_;
  std::set<std::pair<std::string, std::string>> strategic_edges_;
  uint64_t strategic_version_{0};

  // Coherent Global Plan state (route versioning + cooldown + hysteresis -> zero route flicker!)
  std::vector<int> cached_chain_;
  Point2D cached_goal_{0.0, 0.0};
  bool has_cached_plan_{false};
  bool last_was_direct_same_edge_{false};
  double cached_plan_time_s_{-1e9};
  uint64_t cached_strategic_version_{0};
  uint64_t plan_version_{0};

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr constraints_sub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr plan_meta_pub_;
};

}  // namespace amr_navigation

#endif  // AMR_NAVIGATION__CORRIDOR_GRAPH_PLANNER_HPP_
