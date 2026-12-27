#include "amr_navigation/corridor_graph_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <sstream>

#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "yaml-cpp/yaml.h"

namespace amr_navigation
{

namespace
{
double hypot2d(const Point2D & a, const Point2D & b)
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

double quatToYaw(const geometry_msgs::msg::Quaternion & q)
{
  const double siny = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny, cosy);
}

geometry_msgs::msg::Quaternion yawToQuat(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw * 0.5);
  q.w = std::cos(yaw * 0.5);
  return q;
}

double projectOntoSegment(
  const Point2D & p,
  const Point2D & a,
  const Point2D & b,
  Point2D & proj_out)
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double len2 = dx * dx + dy * dy;
  if (len2 < 1e-9) {
    proj_out = a;
    return 0.0;
  }
  double t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;
  t = std::max(0.0, std::min(1.0, t));
  proj_out.x = a.x + t * dx;
  proj_out.y = a.y + t * dy;
  return t;
}
}  // namespace

void CorridorGraphPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("CorridorGraphPlanner: unable to lock lifecycle node");
  }

  name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ros_ = std::move(costmap_ros);
  costmap_ = costmap_ros_->getCostmap();
  global_frame_ = costmap_ros_->getGlobalFrameID();
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".layout_config",
    rclcpp::ParameterValue(std::string("/workspace/config/warehouse/warehouse_large_layout.yaml")));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".robot_id", rclcpp::ParameterValue(std::string("")));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".constraints_topic",
    rclcpp::ParameterValue(std::string("/fleet/corridor_constraints")));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".path_resolution", rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".corner_fillet_radius", rclcpp::ParameterValue(0.48));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".direct_goal_threshold", rclcpp::ParameterValue(1.25));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".costmap_check_enabled", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".replan_cooldown_s", rclcpp::ParameterValue(3.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".replan_hysteresis_s", rclcpp::ParameterValue(2.5));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".replan_hysteresis_ratio", rclcpp::ParameterValue(0.12));

  node->get_parameter(name_ + ".layout_config", layout_config_);
  node->get_parameter(name_ + ".robot_id", robot_id_);
  node->get_parameter(name_ + ".constraints_topic", constraints_topic_);
  node->get_parameter(name_ + ".path_resolution", path_resolution_);
  node->get_parameter(name_ + ".corner_fillet_radius", corner_fillet_radius_);
  node->get_parameter(name_ + ".direct_goal_threshold", direct_goal_threshold_);
  node->get_parameter(name_ + ".costmap_check_enabled", costmap_check_enabled_);
  node->get_parameter(name_ + ".replan_cooldown_s", replan_cooldown_s_);
  node->get_parameter(name_ + ".replan_hysteresis_s", replan_hysteresis_s_);
  node->get_parameter(name_ + ".replan_hysteresis_ratio", replan_hysteresis_ratio_);

  if (robot_id_.empty()) {
    std::string ns = node->get_namespace();
    while (!ns.empty() && ns.front() == '/') {
      ns.erase(ns.begin());
    }
    robot_id_ = ns;
  }

  if (!loadLayoutGraph(layout_config_)) {
    throw std::runtime_error(
      "CorridorGraphPlanner: failed to load warehouse layout graph from " + layout_config_);
  }

  auto qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable().transient_local();
  constraints_sub_ = node->create_subscription<std_msgs::msg::String>(
    constraints_topic_, qos,
    std::bind(&CorridorGraphPlanner::onConstraintsMsg, this, std::placeholders::_1));

  plan_meta_pub_ = node->create_publisher<std_msgs::msg::String>("corridor_plan_meta", 10);

  RCLCPP_INFO(
    logger_,
    "CorridorGraphPlanner[%s] configured from %s (%zu nodes, %zu directed edges, fillet=%.2fm)",
    robot_id_.c_str(), layout_config_.c_str(), nodes_.size(), edges_.size(),
    corner_fillet_radius_);
}

void CorridorGraphPlanner::cleanup()
{
  constraints_sub_.reset();
  plan_meta_pub_.reset();
  nodes_.clear();
  id_to_idx_.clear();
  edges_.clear();
  adj_.clear();
}

void CorridorGraphPlanner::activate()
{
  if (plan_meta_pub_) {
    plan_meta_pub_->on_activate();
  }
}

void CorridorGraphPlanner::deactivate()
{
  if (plan_meta_pub_) {
    plan_meta_pub_->on_deactivate();
  }
}

bool CorridorGraphPlanner::loadLayoutGraph(const std::string & yaml_path)
{
  nodes_.clear();
  id_to_idx_.clear();
  edges_.clear();
  adj_.clear();

  YAML::Node root;
  try {
    root = YAML::LoadFile(yaml_path);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "YAML load failed for %s: %s", yaml_path.c_str(), e.what());
    return false;
  }

  if (root["stations"] && root["stations"].IsSequence()) {
    for (const auto & st : root["stations"]) {
      GraphNode gn;
      gn.id = st["id"].as<std::string>();
      gn.x = st["x"].as<double>();
      gn.y = st["y"].as<double>();
      gn.yaw = st["yaw"] ? st["yaw"].as<double>() : 0.0;
      gn.station_type = st["type"] ? st["type"].as<std::string>() : "station";
      gn.is_terminal = true;
      if (st["approach_pose"] && st["approach_pose"].IsSequence() &&
        st["approach_pose"].size() >= 2)
      {
        gn.has_approach_pose = true;
        gn.approach_x = st["approach_pose"][0].as<double>();
        gn.approach_y = st["approach_pose"][1].as<double>();
        gn.approach_yaw = st["approach_pose"].size() >= 3 ? st["approach_pose"][2].as<double>() : gn.yaw;
      }
      int idx = static_cast<int>(nodes_.size());
      id_to_idx_[gn.id] = idx;
      nodes_.push_back(gn);
    }
  }

  if (root["waypoints"] && root["waypoints"].IsSequence()) {
    for (const auto & wp : root["waypoints"]) {
      GraphNode gn;
      gn.id = wp["id"].as<std::string>();
      if (id_to_idx_.count(gn.id) > 0) {
        continue;
      }
      gn.x = wp["x"].as<double>();
      gn.y = wp["y"].as<double>();
      gn.yaw = wp["yaw"] ? wp["yaw"].as<double>() : 0.0;
      gn.station_type = "waypoint";
      gn.is_terminal = false;
      int idx = static_cast<int>(nodes_.size());
      id_to_idx_[gn.id] = idx;
      nodes_.push_back(gn);
    }
  }

  adj_.resize(nodes_.size());

  auto add_directed = [&](int u, int v, double width, bool narrow, const std::string & mutex_grp) {
    GraphEdge e;
    e.from_idx = u;
    e.to_idx = v;
    e.from_id = nodes_[u].id;
    e.to_id = nodes_[v].id;
    e.length = std::hypot(nodes_[v].x - nodes_[u].x, nodes_[v].y - nodes_[u].y);
    e.width = width;
    e.narrow_aisle = narrow;
    e.mutex_group = mutex_grp;
    e.is_station_spur = nodes_[u].is_terminal || nodes_[v].is_terminal;
    if (narrow) {
      e.speed_limit = 0.40;
    } else if (e.is_station_spur) {
      e.speed_limit = 0.35;
    } else {
      e.speed_limit = 0.55;
    }
    int eidx = static_cast<int>(edges_.size());
    edges_.push_back(e);
    adj_[u].push_back(eidx);
  };

  if (root["lanes"] && root["lanes"].IsSequence()) {
    for (const auto & ln : root["lanes"]) {
      const std::string u_id = ln["from"].as<std::string>();
      const std::string v_id = ln["to"].as<std::string>();
      auto it_u = id_to_idx_.find(u_id);
      auto it_v = id_to_idx_.find(v_id);
      if (it_u == id_to_idx_.end() || it_v == id_to_idx_.end()) {
        continue;
      }
      const bool bidir = ln["bidirectional"] ? ln["bidirectional"].as<bool>() : true;
      const double width = ln["width"] ? ln["width"].as<double>() : 2.0;
      const bool narrow = ln["narrow_aisle"] ? ln["narrow_aisle"].as<bool>() : (width < 2.0);
      const std::string mutex_grp = ln["mutex_group"] ? ln["mutex_group"].as<std::string>() : "";
      add_directed(it_u->second, it_v->second, width, narrow, mutex_grp);
      if (bidir) {
        add_directed(it_v->second, it_u->second, width, narrow, mutex_grp);
      }
    }
  }

  return !nodes_.empty() && !edges_.empty();
}

void CorridorGraphPlanner::onConstraintsMsg(const std_msgs::msg::String::SharedPtr msg)
{
  try {
    // JSON is a strict subset of YAML 1.2 -> yaml-cpp parses it cleanly with zero extra deps!
    YAML::Node doc = YAML::Load(msg->data);
    std::set<std::pair<std::string, std::string>> next_blocked;
    std::unordered_map<std::string, std::string> next_owners;

    if (doc["blocked_edges"] && doc["blocked_edges"].IsSequence()) {
      for (const auto & item : doc["blocked_edges"]) {
        if (item.IsSequence() && item.size() >= 2) {
          next_blocked.insert({item[0].as<std::string>(), item[1].as<std::string>()});
        }
      }
    }
    if (doc["narrow_mutex_owners"] && doc["narrow_mutex_owners"].IsMap()) {
      for (const auto & kv : doc["narrow_mutex_owners"]) {
        next_owners[kv.first.as<std::string>()] = kv.second.as<std::string>();
      }
    }
    std::set<std::pair<std::string, std::string>> next_strategic;
    if (doc["strategic_routes"] && doc["strategic_routes"].IsMap()) {
      auto rseq = doc["strategic_routes"][robot_id_];
      if (rseq && rseq.IsSequence() && rseq.size() >= 2) {
        for (size_t i = 0; i + 1 < rseq.size(); ++i) {
          next_strategic.insert({rseq[i].as<std::string>(), rseq[i + 1].as<std::string>()});
        }
      }
    }

    std::lock_guard<std::mutex> lock(constraints_mutex_);
    blocked_edges_ = std::move(next_blocked);
    narrow_mutex_owners_ = std::move(next_owners);
    // Only bump strategic_version_ when a genuinely NEW strategic corridor edge appears
    // (NOT when the robot simply advances and trims passed edges off the front of the same route!)
    bool has_new_strategic_edge = false;
    for (const auto & se : next_strategic) {
      if (strategic_edges_.count(se) == 0) {
        has_new_strategic_edge = true;
        break;
      }
    }
    strategic_edges_ = std::move(next_strategic);
    if (has_new_strategic_edge) {
      strategic_version_++;
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "CorridorGraphPlanner[%s] constraint parse error: %s",
      robot_id_.c_str(), e.what());
  }
}

bool CorridorGraphPlanner::isEdgeBlockedLocked(
  const GraphEdge & edge,
  const std::set<std::pair<std::string, std::string>> & blocked_edges,
  const std::unordered_map<std::string, std::string> & narrow_owners) const
{
  // Hard exclusion for any blocked corridor edge (TEMPORARY_OBSTACLE, PERSISTENT_BLOCKAGE,
  // ROBOT_FAULT, OPERATOR_BLOCK, CLEARING) — robot NEVER enters a blocked corridor!
  if (blocked_edges.count({edge.from_id, edge.to_id}) > 0) {
    return true;
  }
  // If a narrow-corridor mutex is actively held by ANOTHER robot, avoid entering it
  if (edge.narrow_aisle && !edge.mutex_group.empty()) {
    auto it = narrow_owners.find(edge.mutex_group);
    if (it != narrow_owners.end() && !it->second.empty() && it->second != robot_id_) {
      return true;
    }
  }
  return false;
}

bool CorridorGraphPlanner::isPointCollisionFree(double wx, double wy) const
{
  if (!costmap_check_enabled_ || costmap_ == nullptr) {
    return true;
  }
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap_->worldToMap(wx, wy, mx, my)) {
    return false;
  }
  const unsigned char cost = costmap_->getCost(mx, my);
  // Reject lethal, inscribed, and high-inflation cells (>= 140) so corner fillets & lane
  // entries stay centered in safe free space and never hug storage rack corners!
  return cost < 140;
}

bool CorridorGraphPlanner::isSegmentCollisionFree(
  const Point2D & a, const Point2D & b, double step) const
{
  if (!costmap_check_enabled_ || costmap_ == nullptr) {
    return true;
  }
  const double dist = hypot2d(a, b);
  const int n = std::max(1, static_cast<int>(std::ceil(dist / std::max(0.02, step))));
  // Skip very first/last endpoint cell if robot starts slightly near an inflated bay border
  for (int i = 1; i < n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(n);
    const double wx = a.x + t * (b.x - a.x);
    const double wy = a.y + t * (b.y - a.y);
    if (!isPointCollisionFree(wx, wy)) {
      return false;
    }
  }
  return true;
}

std::vector<Point2D> CorridorGraphPlanner::smoothAndDensify(
  const std::vector<Point2D> & raw_pts,
  double fillet_radius,
  double resolution) const
{
  // 1. Deduplicate near-identical points
  std::vector<Point2D> clean;
  for (const auto & p : raw_pts) {
    if (clean.empty() || hypot2d(clean.back(), p) >= 0.05) {
      clean.push_back(p);
    }
  }
  if (clean.size() >= 2 && hypot2d(clean.back(), raw_pts.back()) > 1e-4) {
    clean.back() = raw_pts.back();
  }
  if (clean.size() <= 2) {
    // Densify straight segment
    std::vector<Point2D> out;
    if (clean.empty()) {
      return out;
    }
    if (clean.size() == 1) {
      out.push_back(clean[0]);
      return out;
    }
    const double d = hypot2d(clean[0], clean[1]);
    const int steps = std::max(1, static_cast<int>(std::ceil(d / resolution)));
    for (int i = 0; i <= steps; ++i) {
      const double t = static_cast<double>(i) / static_cast<double>(steps);
      out.push_back({
        clean[0].x + t * (clean[1].x - clean[0].x),
        clean[0].y + t * (clean[1].y - clean[0].y)});
    }
    return out;
  }

  // 2. Remove nearly collinear intermediate nodes (keep turns >= 5 deg)
  std::vector<Point2D> simplified;
  simplified.push_back(clean.front());
  for (size_t i = 1; i + 1 < clean.size(); ++i) {
    const auto & a = simplified.back();
    const auto & b = clean[i];
    const auto & c = clean[i + 1];
    const double ux = b.x - a.x;
    const double uy = b.y - a.y;
    const double vx = c.x - b.x;
    const double vy = c.y - b.y;
    const double lu = std::hypot(ux, uy);
    const double lv = std::hypot(vx, vy);
    if (lu < 0.04 || lv < 0.04) {
      continue;
    }
    const double cos_a = std::max(-1.0, std::min(1.0, (ux * vx + uy * vy) / (lu * lv)));
    const double ang = std::acos(cos_a);
    if (ang > 0.09) {  // > ~5 deg turn
      simplified.push_back(b);
    }
  }
  simplified.push_back(clean.back());

  // 3. Apply corridor-bounded quadratic Bezier fillets at corners (verified against global costmap!)
  std::vector<Point2D> filleted;
  filleted.push_back(simplified.front());
  for (size_t i = 1; i + 1 < simplified.size(); ++i) {
    const auto & a = simplified[i - 1];
    const auto & b = simplified[i];
    const auto & c = simplified[i + 1];
    const double len_ab = hypot2d(a, b);
    const double len_bc = hypot2d(b, c);
    const double ux = (b.x - a.x) / std::max(1e-6, len_ab);
    const double uy = (b.y - a.y) / std::max(1e-6, len_ab);
    const double vx = (c.x - b.x) / std::max(1e-6, len_bc);
    const double vy = (c.y - b.y) / std::max(1e-6, len_bc);
    const double cos_a = std::max(-1.0, std::min(1.0, ux * vx + uy * vy));
    const double turn_ang = std::acos(cos_a);

    if (turn_ang < 0.18 || len_ab < 0.30 || len_bc < 0.30) {
      filleted.push_back(b);
      continue;
    }

    double r = std::min({fillet_radius, 0.38 * len_ab, 0.38 * len_bc});
    bool ok = false;
    std::vector<Point2D> arc_pts;
    for (int attempt = 0; attempt < 4; ++attempt) {
      Point2D p0{b.x - ux * r, b.y - uy * r};
      Point2D p2{b.x + vx * r, b.y + vy * r};
      arc_pts.clear();
      bool collision = false;
      const int n_arc = 8;
      for (int k = 0; k <= n_arc; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(n_arc);
        const double omt = 1.0 - t;
        Point2D pt{
          omt * omt * p0.x + 2.0 * omt * t * b.x + t * t * p2.x,
          omt * omt * p0.y + 2.0 * omt * t * b.y + t * t * p2.y};
        if (!isPointCollisionFree(pt.x, pt.y)) {
          collision = true;
          break;
        }
        arc_pts.push_back(pt);
      }
      if (!collision) {
        ok = true;
        break;
      }
      r *= 0.5;
    }

    if (ok && !arc_pts.empty()) {
      for (const auto & ap : arc_pts) {
        if (hypot2d(filleted.back(), ap) >= 0.03) {
          filleted.push_back(ap);
        }
      }
    } else {
      filleted.push_back(b);
    }
  }
  if (hypot2d(filleted.back(), simplified.back()) >= 0.02) {
    filleted.push_back(simplified.back());
  } else {
    filleted.back() = simplified.back();
  }

  // 4. Densify to exact uniform path resolution
  std::vector<Point2D> dense;
  dense.push_back(filleted.front());
  for (size_t i = 0; i + 1 < filleted.size(); ++i) {
    const auto & p0 = filleted[i];
    const auto & p1 = filleted[i + 1];
    const double d = hypot2d(p0, p1);
    if (d < 1e-4) {
      continue;
    }
    const int steps = std::max(1, static_cast<int>(std::ceil(d / resolution)));
    for (int k = 1; k <= steps; ++k) {
      const double t = static_cast<double>(k) / static_cast<double>(steps);
      dense.push_back({p0.x + t * (p1.x - p0.x), p0.y + t * (p1.y - p0.y)});
    }
  }
  return dense;
}

void CorridorGraphPlanner::publishPlanMeta(
  const std::vector<std::string> & wp_seq,
  double total_len_m,
  size_t blocked_count,
  const std::string & goal_station,
  uint64_t plan_version,
  bool strategic_aligned,
  const std::string & replan_reason)
{
  if (!plan_meta_pub_ || !plan_meta_pub_->is_activated()) {
    return;
  }
  std::ostringstream oss;
  oss << "{\"robot_id\":\"" << robot_id_ << "\",\"planner\":\"CorridorGraphPlanner\""
      << ",\"goal_station\":\"" << goal_station << "\""
      << ",\"plan_version\":" << plan_version
      << ",\"strategic_aligned\":" << (strategic_aligned ? "true" : "false")
      << ",\"replan_reason\":\"" << replan_reason << "\""
      << ",\"length_m\":" << total_len_m
      << ",\"blocked_edges_count\":" << blocked_count
      << ",\"waypoints\":[";
  for (size_t i = 0; i < wp_seq.size(); ++i) {
    if (i > 0) {
      oss << ",";
    }
    oss << "\"" << wp_seq[i] << "\"";
  }
  oss << "]}";
  std_msgs::msg::String msg;
  msg.data = oss.str();
  plan_meta_pub_->publish(msg);
}

nav_msgs::msg::Path CorridorGraphPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  nav_msgs::msg::Path path;
  path.header.stamp = clock_->now();
  path.header.frame_id = global_frame_;

  if (nodes_.empty() || edges_.empty()) {
    throw nav2_core::NoValidPathCouldBeFound("CorridorGraphPlanner has empty navigation graph");
  }
  if (cancel_checker && cancel_checker()) {
    return path;
  }

  // Snapshot live constraints & RMF-accepted strategic route under mutex
  std::set<std::pair<std::string, std::string>> blocked_edges;
  std::unordered_map<std::string, std::string> narrow_owners;
  std::set<std::pair<std::string, std::string>> strategic_edges;
  uint64_t cur_strategic_ver = 0;
  {
    std::lock_guard<std::mutex> lock(constraints_mutex_);
    blocked_edges = blocked_edges_;
    narrow_owners = narrow_mutex_owners_;
    strategic_edges = strategic_edges_;
    cur_strategic_ver = strategic_version_;
  }
  const double now_s = clock_->now().seconds();

  const Point2D p_start{start.pose.position.x, start.pose.position.y};
  const Point2D p_goal{goal.pose.position.x, goal.pose.position.y};
  const double start_yaw = quatToYaw(start.pose.orientation);
  const double hx = std::cos(start_yaw);
  const double hy = std::sin(start_yaw);

  // 1. Identify whether start or goal belongs to a terminal station bay (or its pre-docking approach pose)
  int allowed_start_station = -1;
  double best_start_st_d = 1.65;
  int allowed_goal_station = -1;
  double best_goal_st_d = 0.65;

  for (int i = 0; i < static_cast<int>(nodes_.size()); ++i) {
    const auto & nd = nodes_[i];
    if (!nd.is_terminal) {
      continue;
    }
    const double ds = std::hypot(p_start.x - nd.x, p_start.y - nd.y);
    if (ds < best_start_st_d) {
      best_start_st_d = ds;
      allowed_start_station = i;
    }
    double dg = std::hypot(p_goal.x - nd.x, p_goal.y - nd.y);
    if (nd.has_approach_pose) {
      const double dg_app = std::hypot(p_goal.x - nd.approach_x, p_goal.y - nd.approach_y);
      dg = std::min(dg, dg_app);
    }
    if (dg < best_goal_st_d) {
      best_goal_st_d = dg;
      allowed_goal_station = i;
    }
  }

  auto node_allowed = [&](int idx) -> bool {
    if (!nodes_[idx].is_terminal) {
      return true;
    }
    return idx == allowed_start_station || idx == allowed_goal_station;
  };

  auto edge_allowed = [&](const GraphEdge & e) -> bool {
    if (!node_allowed(e.from_idx) || !node_allowed(e.to_idx)) {
      return false;
    }
    return !isEdgeBlockedLocked(e, blocked_edges, narrow_owners);
  };

  // 2. Check if start and goal lie cleanly on the SAME unblocked directed edge (or very close local docking hop)
  const double direct_dist = hypot2d(p_start, p_goal);
  if (direct_dist < 0.08) {
    geometry_msgs::msg::PoseStamped ps = goal;
    ps.header = path.header;
    path.poses.push_back(ps);
    return path;
  }

  for (const auto & e : edges_) {
    if (!edge_allowed(e)) {
      continue;
    }
    const Point2D a{nodes_[e.from_idx].x, nodes_[e.from_idx].y};
    const Point2D b{nodes_[e.to_idx].x, nodes_[e.to_idx].y};
    Point2D proj_s, proj_g;
    const double ts = projectOntoSegment(p_start, a, b, proj_s);
    const double tg = projectOntoSegment(p_goal, a, b, proj_g);
    if (hypot2d(p_start, proj_s) <= 1.05 && hypot2d(p_goal, proj_g) <= 0.75 &&
      tg >= ts - 0.02 && isSegmentCollisionFree(p_start, p_goal))
    {
      std::vector<Point2D> raw = {p_start, proj_s, proj_g, p_goal};
      if (direct_dist <= direct_goal_threshold_) {
        raw = {p_start, p_goal};
      }
      auto dense = smoothAndDensify(raw, corner_fillet_radius_, path_resolution_);
      double len_m = 0.0;
      for (size_t i = 0; i < dense.size(); ++i) {
        geometry_msgs::msg::PoseStamped ps;
        ps.header = path.header;
        ps.pose.position.x = dense[i].x;
        ps.pose.position.y = dense[i].y;
        if (i + 1 < dense.size()) {
          len_m += hypot2d(dense[i], dense[i + 1]);
          ps.pose.orientation = yawToQuat(
            std::atan2(dense[i + 1].y - dense[i].y, dense[i + 1].x - dense[i].x));
        } else {
          ps.pose.orientation = goal.pose.orientation;
        }
        path.poses.push_back(ps);
      }
      if (!(last_was_direct_same_edge_ && hypot2d(p_goal, cached_goal_) < 0.25)) {
        plan_version_++;
      }
      cached_goal_ = p_goal;
      has_cached_plan_ = false;
      last_was_direct_same_edge_ = true;
      publishPlanMeta(
        {e.from_id, e.to_id}, len_m, blocked_edges.size(),
        allowed_goal_station >= 0 ? nodes_[allowed_goal_station].id : "",
        plan_version_, true, "direct_same_edge");
      return path;
    }
  }

  // 3. Multi-source edge-projected Dijkstra on the directed corridor graph
  const int n_nodes = static_cast<int>(nodes_.size());
  const double INF = std::numeric_limits<double>::infinity();
  std::vector<double> dist(n_nodes, INF);
  std::vector<int> parent_node(n_nodes, -1);
  std::vector<Point2D> entry_proj(n_nodes, p_start);
  std::vector<bool> has_entry_proj(n_nodes, false);

  using PQItem = std::pair<double, int>;
  std::priority_queue<PQItem, std::vector<PQItem>, std::greater<PQItem>> pq;

  struct StartCand
  {
    int to_idx;
    double cost;
    Point2D proj;
    double d_perp;
  };
  std::vector<StartCand> start_cands;

  for (const auto & e : edges_) {
    if (!edge_allowed(e)) {
      continue;
    }
    const Point2D a{nodes_[e.from_idx].x, nodes_[e.from_idx].y};
    const Point2D b{nodes_[e.to_idx].x, nodes_[e.to_idx].y};
    Point2D proj;
    const double t = projectOntoSegment(p_start, a, b, proj);
    const double d_perp = hypot2d(p_start, proj);
    if (d_perp > 2.40) {
      continue;
    }
    // Never jump across a storage rack or into a live costmap obstacle along the entry lane!
    if (!isSegmentCollisionFree(p_start, proj)) {
      continue;
    }
    // Check first 2.2m along proj -> b against global_costmap:
    // On wide corridors (>=2.0m), only disqualify if BOTH centerline AND lateral bypass (+-0.75m)
    // are obstructed (true full-aisle barricade). For a partial obstacle/stopped robot with free
    // bypass clearance, KEEP the corridor Global Path so MPPI actively steers around it!
    const double seg_rem = hypot2d(proj, b);
    if (seg_rem > 0.25) {
      const double check_frac = std::min(1.0, 2.2 / seg_rem);
      const Point2D check_pt{
        proj.x + check_frac * (b.x - proj.x),
        proj.y + check_frac * (b.y - proj.y)};
      if (!isSegmentCollisionFree(proj, check_pt)) {
        bool bypass_open = false;
        if (e.width >= 2.0 && !e.narrow_aisle && !e.is_station_spur) {
          const double ux = (b.x - proj.x) / seg_rem;
          const double uy = (b.y - proj.y) / seg_rem;
          const double nx = -uy;
          const double ny = ux;
          for (double lat : {0.75, -0.75}) {
            Point2D p1{proj.x + nx * lat, proj.y + ny * lat};
            Point2D p2{check_pt.x + nx * lat, check_pt.y + ny * lat};
            if (isSegmentCollisionFree(p1, p2)) {
              bypass_open = true;
              break;
            }
          }
        }
        if (!bypass_open) {
          continue;
        }
      }
    }
    const double d_rem = hypot2d(proj, b);
    // Heading alignment bonus/penalty so robot prefers its current keep-right lane direction
    const double edx = b.x - a.x;
    const double edy = b.y - a.y;
    const double elen = std::max(1e-6, std::hypot(edx, edy));
    const double cos_h = (edx * hx + edy * hy) / elen;
    double heading_pen = 0.0;
    if (cos_h < -0.25 && t < 0.85 && !nodes_[e.from_idx].is_terminal) {
      heading_pen = 1.8;
    }
    // Strongly prefer leaving the current station bay cleanly along its outgoing spur
    double station_bonus = (e.from_idx == allowed_start_station) ? -1.0 : 0.0;
    const double c = (d_perp / 0.30) + (d_rem / std::max(0.15, e.speed_limit)) + heading_pen + station_bonus;
    start_cands.push_back({e.to_idx, std::max(0.0, c), proj, d_perp});
  }

  // Fallback if robot started far from all edges (>2.4m): seed nearest reachable allowed node
  if (start_cands.empty()) {
    int best_u = -1;
    double best_d = INF;
    for (int i = 0; i < n_nodes; ++i) {
      if (!node_allowed(i)) {
        continue;
      }
      const double d = std::hypot(nodes_[i].x - p_start.x, nodes_[i].y - p_start.y);
      if (d < best_d) {
        best_d = d;
        best_u = i;
      }
    }
    if (best_u >= 0) {
      start_cands.push_back({best_u, best_d / 0.35, {nodes_[best_u].x, nodes_[best_u].y}, best_d});
    }
  }

  // Keep entry candidates close to the robot (avoid grabbing parallel corridors across racks)
  double min_perp = INF;
  for (const auto & sc : start_cands) {
    min_perp = std::min(min_perp, sc.d_perp);
  }
  for (const auto & sc : start_cands) {
    if (sc.d_perp > min_perp + 1.35 && allowed_start_station < 0) {
      continue;
    }
    if (sc.cost < dist[sc.to_idx]) {
      dist[sc.to_idx] = sc.cost;
      parent_node[sc.to_idx] = -1;
      entry_proj[sc.to_idx] = sc.proj;
      has_entry_proj[sc.to_idx] = true;
      pq.push({sc.cost, sc.to_idx});
    }
  }

  // Standard directed Dijkstra
  while (!pq.empty()) {
    if (cancel_checker && cancel_checker()) {
      return path;
    }
    const auto [d_cur, u] = pq.top();
    pq.pop();
    if (d_cur > dist[u] + 1e-9) {
      continue;
    }
    for (int eidx : adj_[u]) {
      const auto & e = edges_[eidx];
      if (!edge_allowed(e)) {
        continue;
      }
      double w = e.length / std::max(0.15, e.speed_limit);
      // Coherent Global Plan (Phase 7.8.2 P0): modestly favor the robot's Open-RMF accepted
      // strategic corridor so Nav2 Global Path & Open-RMF stay aligned on the same corridor
      // unless a real blockage/costmap obstacle makes an alternative strictly better!
      if (!strategic_edges.empty() && strategic_edges.count({e.from_id, e.to_id}) > 0) {
        w *= 0.82;
      }
      const double nd = d_cur + w;
      if (nd < dist[e.to_idx]) {
        dist[e.to_idx] = nd;
        parent_node[e.to_idx] = u;
        has_entry_proj[e.to_idx] = false;
        pq.push({nd, e.to_idx});
      }
    }
  }

  // 4. Select best collision-free exit edge/node reaching goal
  double best_total = INF;
  int best_exit_node = -1;
  Point2D best_exit_proj = p_goal;
  bool use_exit_proj = false;

  for (const auto & e : edges_) {
    if (!edge_allowed(e)) {
      continue;
    }
    if (!std::isfinite(dist[e.from_idx])) {
      continue;
    }
    // If targeting a specific station, prefer its incoming spur edge cleanly
    if (allowed_goal_station >= 0 && e.to_idx != allowed_goal_station &&
      e.from_idx != allowed_goal_station)
    {
      continue;
    }
    const Point2D a{nodes_[e.from_idx].x, nodes_[e.from_idx].y};
    const Point2D b{nodes_[e.to_idx].x, nodes_[e.to_idx].y};
    Point2D proj;
    projectOntoSegment(p_goal, a, b, proj);
    const double d_perp = hypot2d(proj, p_goal);
    if (d_perp > 1.80) {
      continue;
    }
    if (!isSegmentCollisionFree(proj, p_goal)) {
      continue;
    }
    const double d_along = hypot2d(a, proj);
    const double total = dist[e.from_idx] + (d_along / std::max(0.15, e.speed_limit)) + (d_perp / 0.30);
    if (total < best_total) {
      best_total = total;
      best_exit_node = e.from_idx;
      best_exit_proj = proj;
      use_exit_proj = true;
    }
  }

  // Also check reaching a reachable vertex directly near goal
  for (int i = 0; i < n_nodes; ++i) {
    if (!std::isfinite(dist[i]) || !node_allowed(i)) {
      continue;
    }
    if (allowed_goal_station >= 0 && i != allowed_goal_station) {
      continue;
    }
    const Point2D ni{nodes_[i].x, nodes_[i].y};
    const double d = hypot2d(ni, p_goal);
    if (d <= 1.25 && isSegmentCollisionFree(ni, p_goal)) {
      const double total = dist[i] + (d / 0.30);
      if (total < best_total) {
        best_total = total;
        best_exit_node = i;
        best_exit_proj = ni;
        use_exit_proj = false;
      }
    }
  }

  if (best_exit_node < 0 || !std::isfinite(best_total)) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 2000,
      "CorridorGraphPlanner[%s]: NO unobstructed graph path from (%.2f,%.2f) to (%.2f,%.2f) "
      "(blocked_edges=%zu)",
      robot_id_.c_str(), p_start.x, p_start.y, p_goal.x, p_goal.y, blocked_edges.size());
    throw nav2_core::NoValidPathCouldBeFound(
      "CorridorGraphPlanner: no unobstructed directed corridor path to goal");
  }

  // 5. Reconstruct candidate node chain + apply Coherent Route Versioning / Cooldown / Hysteresis
  // (Phase 7.8.2 P0: eliminates 1 Hz route flicker while allowing IMMEDIATE safety/blockage replans!)
  std::vector<int> chain;
  int cur = best_exit_node;
  while (cur >= 0) {
    chain.push_back(cur);
    cur = parent_node[cur];
  }
  std::reverse(chain.begin(), chain.end());

  bool same_goal = has_cached_plan_ && hypot2d(p_goal, cached_goal_) < 0.25;
  last_was_direct_same_edge_ = false;
  std::string replan_reason = same_goal ? "periodic_refresh" : "new_goal";
  std::vector<int> next_cached_chain = chain;

  if (same_goal && cached_chain_.size() >= 2) {
    // Validate whether the currently active cached corridor chain is still unobstructed & valid
    bool cached_valid = true;
    int best_seg_idx = -1;
    double best_seg_perp = INF;
    Point2D best_seg_proj = p_start;
    for (size_t i = 0; i + 1 < cached_chain_.size(); ++i) {
      int u = cached_chain_[i];
      int v = cached_chain_[i + 1];
      bool found_ok = false;
      for (int eidx : adj_[u]) {
        const auto & e = edges_[eidx];
        if (e.to_idx == v && edge_allowed(e)) {
          found_ok = true;
          break;
        }
      }
      if (!found_ok) {
        cached_valid = false;
        break;
      }
      Point2D proj;
      projectOntoSegment(p_start, {nodes_[u].x, nodes_[u].y}, {nodes_[v].x, nodes_[v].y}, proj);
      double dp = hypot2d(p_start, proj);
      if (dp < best_seg_perp) {
        best_seg_perp = dp;
        best_seg_idx = static_cast<int>(i);
        best_seg_proj = proj;
      }
    }
    if (cached_valid && (best_seg_idx < 0 || best_seg_perp > 1.35)) {
      cached_valid = false;
    }
    if (cached_valid && best_seg_idx >= 0) {
      // Check immediate 2.0m ahead along cached segment against global_costmap
      // (preserve cached path on wide corridors if +-0.75m lateral bypass is free for MPPI!)
      const auto & nb = nodes_[cached_chain_[best_seg_idx + 1]];
      const Point2D pb{nb.x, nb.y};
      const double rem_seg = hypot2d(best_seg_proj, pb);
      if (rem_seg > 0.25) {
        const double cf = std::min(1.0, 2.0 / rem_seg);
        const Point2D chk{
          best_seg_proj.x + cf * (pb.x - best_seg_proj.x),
          best_seg_proj.y + cf * (pb.y - best_seg_proj.y)};
        if (!isSegmentCollisionFree(best_seg_proj, chk)) {
          bool bypass_open = false;
          const double ux = (pb.x - best_seg_proj.x) / rem_seg;
          const double uy = (pb.y - best_seg_proj.y) / rem_seg;
          const double nx = -uy;
          const double ny = ux;
          for (double lat : {0.75, -0.75}) {
            Point2D p1{best_seg_proj.x + nx * lat, best_seg_proj.y + ny * lat};
            Point2D p2{chk.x + nx * lat, chk.y + ny * lat};
            if (isSegmentCollisionFree(p1, p2)) {
              bypass_open = true;
              break;
            }
          }
          if (!bypass_open) {
            cached_valid = false;
          }
        }
      }
    }

    if (cached_valid) {
      // Trim already-passed prefix from cached_chain_ and compute its remaining time cost
      std::vector<int> trimmed_cached(cached_chain_.begin() + best_seg_idx + 1, cached_chain_.end());
      double cached_rem_cost =
        (best_seg_perp / 0.30) +
        (hypot2d(best_seg_proj, {nodes_[trimmed_cached.front()].x, nodes_[trimmed_cached.front()].y}) / 0.55);
      for (size_t i = 0; i + 1 < trimmed_cached.size(); ++i) {
        int u = trimmed_cached[i];
        int v = trimmed_cached[i + 1];
        for (int eidx : adj_[u]) {
          const auto & e = edges_[eidx];
          if (e.to_idx == v) {
            double w = e.length / std::max(0.15, e.speed_limit);
            if (!strategic_edges.empty() && strategic_edges.count({e.from_id, e.to_id}) > 0) {
              w *= 0.82;
            }
            cached_rem_cost += w;
            break;
          }
        }
      }
      const double cached_tail_d = hypot2d({nodes_[trimmed_cached.back()].x, nodes_[trimmed_cached.back()].y}, p_goal);
      cached_rem_cost += cached_tail_d / 0.30;

      const bool strategic_changed = (cur_strategic_ver != cached_strategic_version_);
      const bool cooldown_active = (now_s - cached_plan_time_s_) < replan_cooldown_s_;
      const bool significantly_better =
        (best_total + replan_hysteresis_s_ < cached_rem_cost) &&
        (best_total < cached_rem_cost * (1.0 - replan_hysteresis_ratio_));

      // Check whether candidate `chain` is identical to OR a contiguous suffix of `cached_chain_`
      bool is_same_or_suffix = (trimmed_cached == chain);
      if (!is_same_or_suffix && !chain.empty() && chain.size() <= cached_chain_.size()) {
        const size_t offset = cached_chain_.size() - chain.size();
        bool match = true;
        for (size_t k = 0; k < chain.size(); ++k) {
          if (cached_chain_[offset + k] != chain[k]) {
            match = false;
            break;
          }
        }
        is_same_or_suffix = match;
      }

      if (is_same_or_suffix) {
        replan_reason = "stable_cached";
        // Preserve segment start node `cached_chain_[best_seg_idx]` in `next_cached_chain` so
        // the robot's active segment never drops out on the next 1 Hz refresh!
        next_cached_chain.assign(cached_chain_.begin() + best_seg_idx, cached_chain_.end());
      } else if (!strategic_changed && (cooldown_active || !significantly_better)) {
        // Keep current valid corridor plan -> ZERO corridor flip-flopping!
        chain = trimmed_cached;
        entry_proj[chain.front()] = best_seg_proj;
        has_entry_proj[chain.front()] = true;
        use_exit_proj = false;
        replan_reason = cooldown_active ? "cooldown_hold" : "hysteresis_hold";
        next_cached_chain.assign(cached_chain_.begin() + best_seg_idx, cached_chain_.end());
      } else {
        replan_reason = strategic_changed ? "rmf_strategic_update" : "faster_corridor";
        plan_version_++;
        cached_plan_time_s_ = now_s;
        next_cached_chain = chain;
      }
    } else {
      // Safety/blockage invalidation: replan IMMEDIATELY without waiting for cooldown!
      replan_reason = "blockage_or_deviation_replan";
      plan_version_++;
      cached_plan_time_s_ = now_s;
      next_cached_chain = chain;
    }
  } else {
    plan_version_++;
    cached_plan_time_s_ = now_s;
    next_cached_chain = chain;
  }

  cached_chain_ = std::move(next_cached_chain);
  cached_goal_ = p_goal;
  has_cached_plan_ = !cached_chain_.empty();
  cached_strategic_version_ = cur_strategic_ver;

  // Check whether chosen chain follows the same strategic corridor as Open-RMF (when provided)
  bool strategic_aligned = true;
  if (!strategic_edges.empty() && chain.size() >= 2) {
    std::set<std::string> strategic_nodes;
    for (const auto & se : strategic_edges) {
      strategic_nodes.insert(se.first);
      strategic_nodes.insert(se.second);
    }
    size_t matched = 0;
    size_t total_n = 0;
    for (int idx : chain) {
      if (nodes_[idx].is_terminal) {
        continue;
      }
      total_n++;
      if (strategic_nodes.count(nodes_[idx].id) > 0) {
        matched++;
      }
    }
    if (total_n >= 3 && matched * 2 < total_n) {
      strategic_aligned = false;
    }
  }

  std::vector<Point2D> raw_pts;
  std::vector<std::string> wp_seq;
  raw_pts.push_back(p_start);
  if (!chain.empty() && has_entry_proj[chain.front()]) {
    raw_pts.push_back(entry_proj[chain.front()]);
  }
  for (int idx : chain) {
    raw_pts.push_back({nodes_[idx].x, nodes_[idx].y});
    wp_seq.push_back(nodes_[idx].id);
  }
  if (use_exit_proj) {
    raw_pts.push_back(best_exit_proj);
  }
  raw_pts.push_back(p_goal);
  if (allowed_goal_station >= 0 && (wp_seq.empty() || wp_seq.back() != nodes_[allowed_goal_station].id)) {
    wp_seq.push_back(nodes_[allowed_goal_station].id);
  }

  // 6. Corridor-bounded corner filleting + uniform dense resampling
  auto dense = smoothAndDensify(raw_pts, corner_fillet_radius_, path_resolution_);
  if (dense.size() < 2) {
    throw nav2_core::NoValidPathCouldBeFound("CorridorGraphPlanner: empty smoothed path");
  }

  double total_len_m = 0.0;
  path.poses.reserve(dense.size());
  for (size_t i = 0; i < dense.size(); ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = dense[i].x;
    ps.pose.position.y = dense[i].y;
    ps.pose.position.z = 0.0;
    if (i + 1 < dense.size()) {
      total_len_m += hypot2d(dense[i], dense[i + 1]);
      ps.pose.orientation = yawToQuat(
        std::atan2(dense[i + 1].y - dense[i].y, dense[i + 1].x - dense[i].x));
    } else {
      ps.pose.orientation = goal.pose.orientation;
    }
    path.poses.push_back(ps);
  }

  publishPlanMeta(
    wp_seq, total_len_m, blocked_edges.size(),
    allowed_goal_station >= 0 ? nodes_[allowed_goal_station].id : "",
    plan_version_, strategic_aligned, replan_reason);

  return path;
}

}  // namespace amr_navigation

PLUGINLIB_EXPORT_CLASS(amr_navigation::CorridorGraphPlanner, nav2_core::GlobalPlanner)
