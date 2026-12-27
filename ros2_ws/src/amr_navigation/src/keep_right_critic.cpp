#include "amr_navigation/keep_right_critic.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace amr_navigation
{

namespace
{
constexpr double kDegToRad = M_PI / 180.0;
}

double KeepRightCritic::normalizeAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

bool KeepRightCritic::isDockingOrStationaryState(
  const std::string & state, const std::string & nav_state)
{
  if (
    state == "DOCKING" || state == "ALIGNING" || state == "UNDOCKING" ||
    state == "DOCKED" || state == "CHARGING" || state == "PICKING_UP" ||
    state == "DROPPING_OFF" || state == "IDLE" || state == "SAFE_STOP" ||
    state == "FAULT")
  {
    return true;
  }
  if (
    nav_state.find("DOCK") != std::string::npos ||
    nav_state.find("ALIGN") != std::string::npos ||
    nav_state.find("UNDOCK") != std::string::npos)
  {
    return true;
  }
  return false;
}

bool KeepRightCritic::isPeerEligibleOpposing(const PeerTelemetryState & peer)
{
  if (!peer.connected) {
    return false;
  }
  if (
    peer.state == "DOCKED" || peer.state == "CHARGING" ||
    peer.state == "PICKING_UP" || peer.state == "DROPPING_OFF" ||
    peer.state == "DOCKING" || peer.state == "ALIGNING" ||
    peer.state == "UNDOCKING" || peer.state == "FAULT" ||
    peer.state == "SAFE_STOP")
  {
    return false;
  }
  // Treat active navigating peers or peers actually translating as dynamic opposing AMRs.
  // Stationary IDLE robots are handled naturally by local_costmap + CostCritic.
  return peer.state == "NAVIGATING" || std::abs(peer.linear_vel) >= 0.08;
}

void KeepRightCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(keep_right_enabled_, "keep_right_enabled", true);
  getParam(robot_id_, "robot_id", std::string(""));
  getParam(telemetry_topic_, "telemetry_topic", std::string("/fleet/robot_telemetry"));
  getParam(detection_distance_, "detection_distance", 4.5);
  getParam(head_on_angle_threshold_deg_, "head_on_angle_threshold", 120.0);
  getParam(time_to_collision_threshold_, "time_to_collision_threshold", 8.0);
  getParam(right_side_preference_weight_, "right_side_preference_weight", 14.0f);
  getParam(peer_repulsion_weight_, "peer_repulsion_weight", 18.0f);
  getParam(peer_safety_radius_, "peer_safety_radius", 0.82);
  getParam(minimum_passing_clearance_, "minimum_passing_clearance", 1.65);
  getParam(min_side_clearance_m_, "min_side_clearance_m", 0.42);
  getParam(unsafe_flip_clearance_m_, "unsafe_flip_clearance_m", 0.30);
  getParam(max_lateral_offset_m_, "max_lateral_offset_m", 0.55);
  getParam(lateral_conflict_band_, "lateral_conflict_band", 1.45);
  getParam(avoidance_release_distance_, "avoidance_release_distance", 0.65);
  getParam(commit_hysteresis_s_, "commit_hysteresis_s", 0.35);
  getParam(goal_disable_distance_, "goal_disable_distance", 0.75);
  getParam(telemetry_timeout_s_, "telemetry_timeout_s", 1.5);
  getParam(robot_half_width_, "robot_half_width", 0.19);
  getParam(cost_power_, "cost_power", 1);

  head_on_angle_threshold_rad_ = head_on_angle_threshold_deg_ * kDegToRad;

  auto node = parent_.lock();
  if (!node) {
    RCLCPP_ERROR(logger_, "KeepRightCritic failed to lock parent lifecycle node.");
    return;
  }

  if (robot_id_.empty()) {
    std::string ns = node->get_namespace();
    while (!ns.empty() && ns.front() == '/') {
      ns.erase(ns.begin());
    }
    robot_id_ = ns;
  }

  telemetry_sub_ = node->create_subscription<amr_interfaces::msg::RobotTelemetry>(
    telemetry_topic_,
    rclcpp::QoS(40),
    std::bind(&KeepRightCritic::onTelemetry, this, std::placeholders::_1));

  status_pub_ = node->create_publisher<std_msgs::msg::String>(
    "keep_right_status", rclcpp::QoS(10));

  RCLCPP_INFO(
    logger_,
    "KeepRightCritic initialized for '%s' (enabled=%s, det=%.2fm, angle=%.0fdeg, "
    "ttc=%.1fs, weight=%.1f, min_pass=%.2fm, release=%.2fm, hyst=%.2fs)",
    robot_id_.c_str(),
    keep_right_enabled_ ? "true" : "false",
    detection_distance_,
    head_on_angle_threshold_deg_,
    time_to_collision_threshold_,
    right_side_preference_weight_,
    minimum_passing_clearance_,
    avoidance_release_distance_,
    commit_hysteresis_s_);
}

void KeepRightCritic::onTelemetry(const amr_interfaces::msg::RobotTelemetry::SharedPtr msg)
{
  auto node = parent_.lock();
  if (!node) {
    return;
  }
  const rclcpp::Time now = node->now();
  std::lock_guard<std::mutex> lock(peers_mutex_);

  if (!robot_id_.empty() && msg->robot_id == robot_id_) {
    own_state_ = msg->state;
    own_nav_state_ = msg->nav_state;
    own_stamp_ = now;
    return;
  }

  PeerTelemetryState st;
  st.robot_id = msg->robot_id;
  st.state = msg->state;
  st.nav_state = msg->nav_state;
  st.x = msg->x;
  st.y = msg->y;
  st.yaw = msg->yaw;
  st.linear_vel = msg->linear_vel;
  st.angular_vel = msg->angular_vel;
  st.connected = msg->connected;
  st.localization_ok = msg->localization_ok;
  st.stamp = now;
  peers_[msg->robot_id] = std::move(st);
}

double KeepRightCritic::probeDirectionalFreeClearance(
  double origin_x, double origin_y,
  double fwd_x, double fwd_y,
  double dir_x, double dir_y,
  double max_forward_m,
  double max_lateral_m,
  const std::vector<std::pair<double, double>> & peer_positions_odom) const
{
  if (!costmap_) {
    return max_lateral_m;
  }

  const double slices[5] = {0.45, 0.85, 1.25, 1.65, 2.05};
  const double step_m = 0.08;
  // Cover oncoming peer body (0.22m) + inscribed inflation (0.19m) + AMCL/LiDAR latency (~0.25m)
  const double peer_mask_r2 = 0.68 * 0.68;

  double worst_free = max_lateral_m;
  bool any_slice_checked = false;

  for (double s : slices) {
    if (s > max_forward_m) {
      break;
    }
    const double base_x = origin_x + fwd_x * s;
    const double base_y = origin_y + fwd_y * s;

    // Confirm slice origin is inside local costmap
    unsigned int mx0 = 0, my0 = 0;
    if (!costmap_->worldToMap(base_x, base_y, mx0, my0)) {
      continue;
    }
    any_slice_checked = true;

    double slice_free = max_lateral_m;
    for (double lat = step_m; lat <= max_lateral_m; lat += step_m) {
      const double wx = base_x + dir_x * lat;
      const double wy = base_y + dir_y * lat;
      unsigned int mx = 0, my = 0;
      if (!costmap_->worldToMap(wx, wy, mx, my)) {
        // Reached edge of local rolling window -> treat as open up to window edge
        slice_free = std::max(lat, 0.85);
        break;
      }

      const unsigned char cost = costmap_->getCost(mx, my);
      if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE &&
        cost != nav2_costmap_2d::NO_INFORMATION)
      {
        // Ignore the oncoming peer robot's own LiDAR footprint when measuring wall/static clearance
        bool is_peer_cell = false;
        for (const auto & pp : peer_positions_odom) {
          const double ddx = wx - pp.first;
          const double ddy = wy - pp.second;
          if ((ddx * ddx + ddy * ddy) <= peer_mask_r2) {
            is_peer_cell = true;
            break;
          }
        }
        if (!is_peer_cell) {
          slice_free = std::max(0.0, lat - step_m);
          break;
        }
      }
    }
    worst_free = std::min(worst_free, slice_free);
  }

  return any_slice_checked ? worst_free : max_lateral_m;
}

bool KeepRightCritic::isForwardLaneBlocked(
  double ego_x, double ego_y,
  double fwd_x, double fwd_y,
  double right_x, double right_y,
  double max_forward_m,
  const std::vector<std::pair<double, double>> & peer_positions_odom) const
{
  if (!costmap_) {
    return false;
  }
  const double slices[4] = {0.40, 0.75, 1.10, 1.45};
  const double lat_offsets[3] = {-0.08, 0.0, 0.08};
  const double peer_mask_r2 = 0.68 * 0.68;

  for (double s : slices) {
    if (s > max_forward_m) {
      break;
    }
    for (double lat : lat_offsets) {
      const double wx = ego_x + fwd_x * s + right_x * lat;
      const double wy = ego_y + fwd_y * s + right_y * lat;
      unsigned int mx = 0, my = 0;
      if (!costmap_->worldToMap(wx, wy, mx, my)) {
        continue;
      }
      const unsigned char cost = costmap_->getCost(mx, my);
      if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE &&
        cost != nav2_costmap_2d::NO_INFORMATION)
      {
        bool is_peer_cell = false;
        for (const auto & pp : peer_positions_odom) {
          const double ddx = wx - pp.first;
          const double ddy = wy - pp.second;
          if ((ddx * ddx + ddy * ddy) <= peer_mask_r2) {
            is_peer_cell = true;
            break;
          }
        }
        if (!is_peer_cell) {
          return true;
        }
      }
    }
  }
  return false;
}

void KeepRightCritic::publishStatus(
  const rclcpp::Time & now,
  bool active,
  const std::string & peer_id,
  int committed_side,
  double dist_m,
  double ttc_s,
  double right_free_m,
  double left_free_m,
  bool corridor_passable,
  const std::string & reason)
{
  if (!status_pub_) {
    return;
  }
  const double now_s = now.seconds();
  const bool changed =
    (active != last_pub_active_) ||
    (committed_side != last_pub_side_) ||
    (peer_id != last_pub_peer_);
  if (!changed && (!active || (now_s - last_pub_time_s_) < 0.5)) {
    return;
  }

  last_pub_active_ = active;
  last_pub_side_ = committed_side;
  last_pub_peer_ = peer_id;
  last_pub_time_s_ = now_s;

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "{\"robot_id\":\"" << robot_id_ << "\""
      << ",\"active\":" << (active ? "true" : "false")
      << ",\"peer_id\":\"" << peer_id << "\""
      << ",\"committed_side\":\""
      << (committed_side > 0 ? "RIGHT" : (committed_side < 0 ? "LEFT" : "NONE")) << "\""
      << ",\"side_flip_count\":" << side_flip_count_
      << ",\"dist_m\":" << dist_m
      << ",\"ttc_s\":" << ttc_s
      << ",\"right_free_m\":" << right_free_m
      << ",\"left_free_m\":" << left_free_m
      << ",\"corridor_passable\":" << (corridor_passable ? "true" : "false")
      << ",\"reason\":\"" << reason << "\"}";

  std_msgs::msg::String msg;
  msg.data = oss.str();
  status_pub_->publish(msg);
}

void KeepRightCritic::score(mppi::CriticData & data)
{
  if (!enabled_ || !keep_right_enabled_) {
    return;
  }

  auto node = parent_.lock();
  if (!node) {
    return;
  }
  const rclcpp::Time now = node->now();
  const double now_s = now.seconds();

  // Refresh dynamic head-on angle parameter in radians
  head_on_angle_threshold_rad_ = head_on_angle_threshold_deg_ * kDegToRad;

  // Snapshot telemetry under short lock
  std::string own_state_copy;
  std::string own_nav_state_copy;
  std::vector<PeerTelemetryState> fresh_peers;
  {
    std::lock_guard<std::mutex> lock(peers_mutex_);
    own_state_copy = own_state_;
    own_nav_state_copy = own_nav_state_;
    fresh_peers.reserve(peers_.size());
    for (const auto & kv : peers_) {
      const double age = (now - kv.second.stamp).seconds();
      if (age >= -0.5 && age <= telemetry_timeout_s_ && isPeerEligibleOpposing(kv.second)) {
        fresh_peers.push_back(kv.second);
      }
    }
  }

  // Strictly disable during docking, undocking, alignment, or stationary states
  if (isDockingOrStationaryState(own_state_copy, own_nav_state_copy)) {
    committed_peer_id_.clear();
    committed_side_ = 0;
    blocked_since_s_ = -1.0;
    narrow_since_s_ = -1.0;
    publishStatus(now, false, "", 0, 0.0, 0.0, 0.0, 0.0, true, "DOCKING_OR_STATIONARY");
    return;
  }

  // Ego pose in local_costmap frame (<ns>/odom)
  const double ego_x = data.state.pose.pose.position.x;
  const double ego_y = data.state.pose.pose.position.y;
  const double ego_yaw = tf2::getYaw(data.state.pose.pose.orientation);

  // Disable close to mission goal / bay approach pose so robot aligns straight cleanly
  const double goal_dx = data.goal.position.x - ego_x;
  const double goal_dy = data.goal.position.y - ego_y;
  if (std::hypot(goal_dx, goal_dy) < goal_disable_distance_) {
    committed_peer_id_.clear();
    committed_side_ = 0;
    blocked_since_s_ = -1.0;
    narrow_since_s_ = -1.0;
    publishStatus(now, false, "", 0, 0.0, 0.0, 0.0, 0.0, true, "NEAR_GOAL");
    return;
  }

  if (fresh_peers.empty()) {
    committed_peer_id_.clear();
    committed_side_ = 0;
    blocked_since_s_ = -1.0;
    narrow_since_s_ = -1.0;
    publishStatus(now, false, "", 0, 0.0, 0.0, 0.0, 0.0, true, "NO_PEERS");
    return;
  }

  // Transform peer poses from map -> local_costmap frame (<ns>/odom) once per score tick
  const std::string costmap_frame = costmap_ros_->getGlobalFrameID();
  double tx = 0.0, ty = 0.0, cos_t = 1.0, sin_t = 0.0, t_yaw = 0.0;
  if (costmap_frame != "map" && costmap_frame != "/map") {
    auto tf_buf = costmap_ros_->getTfBuffer();
    if (!tf_buf) {
      return;
    }
    try {
      const auto tf = tf_buf->lookupTransform(costmap_frame, "map", tf2::TimePointZero);
      tx = tf.transform.translation.x;
      ty = tf.transform.translation.y;
      t_yaw = tf2::getYaw(tf.transform.rotation);
      cos_t = std::cos(t_yaw);
      sin_t = std::sin(t_yaw);
    } catch (const tf2::TransformException &) {
      return;
    }
  }

  // Compute reference corridor tangent from pruned Global Path (prevents spiral over-steering)
  double ref_yaw = ego_yaw;
  double p0_x = ego_x;
  double p0_y = ego_y;
  const size_t path_size = data.path.x.shape(0);
  if (path_size >= 2) {
    size_t nearest_idx = 0;
    double best_d2 = std::numeric_limits<double>::max();
    for (size_t k = 0; k < path_size; ++k) {
      const double dx = static_cast<double>(data.path.x(k)) - ego_x;
      const double dy = static_cast<double>(data.path.y(k)) - ego_y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        nearest_idx = k;
      }
    }
    p0_x = static_cast<double>(data.path.x(nearest_idx));
    p0_y = static_cast<double>(data.path.y(nearest_idx));

    size_t look_idx = nearest_idx;
    for (size_t k = nearest_idx + 1; k < path_size; ++k) {
      const double d = std::hypot(
        static_cast<double>(data.path.x(k)) - p0_x,
        static_cast<double>(data.path.y(k)) - p0_y);
      look_idx = k;
      if (d >= 1.2) {
        break;
      }
    }
    if (look_idx > nearest_idx) {
      const double seg_dx = static_cast<double>(data.path.x(look_idx)) - p0_x;
      const double seg_dy = static_cast<double>(data.path.y(look_idx)) - p0_y;
      if (std::hypot(seg_dx, seg_dy) >= 0.15) {
        const double path_yaw = std::atan2(seg_dy, seg_dx);
        if (std::abs(normalizeAngle(path_yaw - ego_yaw)) < 1.22) {  // within ~70 deg
          ref_yaw = path_yaw;
        }
      }
    }
  }

  // Ego-centric orthonormal basis (ROS REP-103: +X forward, +Y left, -Y right)
  const double fx = std::cos(ref_yaw);
  const double fy = std::sin(ref_yaw);
  const double rx = std::sin(ref_yaw);
  const double ry = -std::cos(ref_yaw);

  const double ego_eff_spd = std::max(0.25, std::abs(data.state.speed.linear.x));
  const double ego_vx = ego_eff_spd * fx;
  const double ego_vy = ego_eff_spd * fy;

  struct TransformedPeer
  {
    std::string id;
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    double vx{0.0};
    double vy{0.0};
    double dist{0.0};
    double rel_fwd{0.0};
    double rel_right{0.0};
    double ttc{999.0};
    bool opposing{false};
  };

  std::vector<std::pair<double, double>> all_peer_positions;
  all_peer_positions.reserve(fresh_peers.size());

  TransformedPeer best_peer;
  bool found_conflict = false;
  double best_urgency = std::numeric_limits<double>::max();

  for (const auto & p : fresh_peers) {
    const double px = cos_t * p.x - sin_t * p.y + tx;
    const double py = sin_t * p.x + cos_t * p.y + ty;
    const double pyaw = normalizeAngle(p.yaw + t_yaw);
    all_peer_positions.emplace_back(px, py);

    const double dx = px - ego_x;
    const double dy = py - ego_y;
    const double dist = std::hypot(dx, dy);
    const bool is_committed = (!committed_peer_id_.empty() && p.robot_id == committed_peer_id_);
    const double max_d = is_committed ? (detection_distance_ + 0.8) : detection_distance_;
    if (dist <= 0.05 || dist > max_d) {
      continue;
    }

    const double rel_fwd = dx * fx + dy * fy;
    const double rel_right = dx * rx + dy * ry;

    const double min_fwd = is_committed ? -avoidance_release_distance_ : 0.10;
    const double max_lat = is_committed ? (lateral_conflict_band_ + 0.85) : lateral_conflict_band_;
    if (rel_fwd < min_fwd || std::abs(rel_right) > max_lat) {
      continue;
    }

    const double delta_yaw = std::abs(normalizeAngle(pyaw - ref_yaw));
    const double peer_eff_spd =
      (p.state == "NAVIGATING") ? std::max(0.18, std::abs(p.linear_vel)) : std::abs(p.linear_vel);
    const double pvx = peer_eff_spd * std::cos(pyaw);
    const double pvy = peer_eff_spd * std::sin(pyaw);

    // Closing velocity along line of sight (ego -> peer)
    const double ux = dx / dist;
    const double uy = dy / dist;
    const double closing_speed = (ego_vx - pvx) * ux + (ego_vy - pvy) * uy;

    const bool head_on_heading = (delta_yaw >= head_on_angle_threshold_rad_);
    const bool strong_opposing =
      (delta_yaw >= (head_on_angle_threshold_rad_ - 20.0 * kDegToRad)) &&
      (closing_speed >= 0.25);

    if (!head_on_heading && !strong_opposing && !is_committed) {
      continue;
    }
    if (is_committed && delta_yaw < (95.0 * kDegToRad)) {
      continue;
    }

    const double eff_closing = std::max(0.10, closing_speed);
    const double ttc = (rel_fwd > 0.0) ? (dist / eff_closing) : 0.5;
    if (!is_committed && ttc > time_to_collision_threshold_) {
      continue;
    }

    // Prefer already-committed peer slightly to prevent peer-switching oscillation
    const double urgency = ttc - (is_committed ? 1.0 : 0.0);
    if (urgency < best_urgency) {
      best_urgency = urgency;
      found_conflict = true;
      best_peer.id = p.robot_id;
      best_peer.x = px;
      best_peer.y = py;
      best_peer.yaw = pyaw;
      best_peer.vx = std::max(0.0, p.linear_vel) * std::cos(pyaw);
      best_peer.vy = std::max(0.0, p.linear_vel) * std::sin(pyaw);
      best_peer.dist = dist;
      best_peer.rel_fwd = rel_fwd;
      best_peer.rel_right = rel_right;
      best_peer.ttc = ttc;
      best_peer.opposing = true;
    }
  }

  if (!found_conflict) {
    committed_peer_id_.clear();
    committed_side_ = 0;
    blocked_since_s_ = -1.0;
    narrow_since_s_ = -1.0;
    publishStatus(now, false, "", 0, 0.0, 0.0, 0.0, 0.0, true, "CLEAR");
    return;
  }

  // Probe live local costmap for right vs left physical clearance (map-agnostic!)
  const double probe_fwd = std::clamp(best_peer.dist + 0.4, 1.25, 2.10);
  const double right_free_m = probeDirectionalFreeClearance(
    p0_x, p0_y, fx, fy, rx, ry, probe_fwd, 1.40, all_peer_positions);
  const double left_free_m = probeDirectionalFreeClearance(
    p0_x, p0_y, fx, fy, -rx, -ry, probe_fwd, 1.40, all_peer_positions);
  const bool forward_lane_blocked = isForwardLaneBlocked(
    ego_x, ego_y, fx, fy, rx, ry, std::min(1.50, probe_fwd), all_peer_positions);

  const double est_corridor_width = right_free_m + left_free_m + 2.0 * robot_half_width_;
  const bool raw_corridor_passable = (est_corridor_width >= minimum_passing_clearance_);
  const bool right_feasible = (right_free_m >= min_side_clearance_m_);
  const bool left_feasible = (left_free_m >= min_side_clearance_m_);

  // Debounce narrow-corridor transitions when already committed in a wide corridor
  bool corridor_passable = raw_corridor_passable;
  if (!raw_corridor_passable && committed_side_ != 0 && committed_peer_id_ == best_peer.id) {
    if (narrow_since_s_ < 0.0) {
      narrow_since_s_ = now_s;
    }
    if ((now_s - narrow_since_s_) < commit_hysteresis_s_) {
      corridor_passable = true;
    }
  } else {
    narrow_since_s_ = -1.0;
  }

  std::string reason = "KEEP_RIGHT";

  if (!corridor_passable) {
    // Narrow corridor (< minimum_passing_clearance): do NOT force aggressive side push into walls!
    committed_peer_id_ = best_peer.id;
    committed_side_ = 0;
    blocked_since_s_ = -1.0;
    reason = "NARROW_CORRIDOR_YIELD";
  } else {
    const bool new_peer = (committed_peer_id_ != best_peer.id) || (committed_side_ == 0);
    if (new_peer) {
      committed_peer_id_ = best_peer.id;
      blocked_since_s_ = -1.0;
      if (right_feasible) {
        committed_side_ = +1;
        reason = "COMMIT_RIGHT";
      } else if (left_feasible) {
        committed_side_ = -1;
        reason = "RIGHT_BLOCKED_FALLBACK_LEFT";
      } else {
        committed_side_ = 0;
        reason = "BOTH_SIDES_TIGHT";
      }
    } else if (committed_side_ == +1) {
      // Hold RIGHT unless a real obstacle blocks our forward right lane while LEFT is clearly safe.
      // (Do NOT flip merely because the robot is already shifted near the right corridor wall!)
      const bool right_truly_blocked =
        forward_lane_blocked &&
        (right_free_m < unsafe_flip_clearance_m_) &&
        (left_free_m >= (min_side_clearance_m_ + 0.12));
      if (right_truly_blocked) {
        if (blocked_since_s_ < 0.0) {
          blocked_since_s_ = now_s;
        }
        if ((now_s - blocked_since_s_) >= commit_hysteresis_s_) {
          committed_side_ = -1;
          ++side_flip_count_;
          last_flip_s_ = now_s;
          blocked_since_s_ = -1.0;
          reason = "SAFETY_FLIP_RIGHT_TO_LEFT";
        } else {
          reason = "HOLD_RIGHT_HYSTERESIS";
        }
      } else {
        blocked_since_s_ = -1.0;
        reason = "HOLD_RIGHT";
      }
    } else if (committed_side_ == -1) {
      // Hold LEFT until peer clears, unless forward left lane becomes truly blocked and RIGHT is open
      const bool left_truly_blocked =
        forward_lane_blocked &&
        (left_free_m < unsafe_flip_clearance_m_) &&
        (right_free_m >= (min_side_clearance_m_ + 0.12));
      if (left_truly_blocked) {
        if (blocked_since_s_ < 0.0) {
          blocked_since_s_ = now_s;
        }
        if ((now_s - blocked_since_s_) >= commit_hysteresis_s_) {
          committed_side_ = +1;
          ++side_flip_count_;
          last_flip_s_ = now_s;
          blocked_since_s_ = -1.0;
          reason = "SAFETY_FLIP_LEFT_TO_RIGHT";
        } else {
          reason = "HOLD_LEFT_HYSTERESIS";
        }
      } else {
        blocked_since_s_ = -1.0;
        reason = "HOLD_LEFT";
      }
    }
  }

  publishStatus(
    now, true, best_peer.id, committed_side_, best_peer.dist, best_peer.ttc,
    right_free_m, left_free_m, corridor_passable, reason);

  // Score candidate MPPI rollouts (strictly bounded soft preference; safety critics dominate)
  const size_t batch_size = data.trajectories.x.shape(0);
  const size_t time_steps = data.trajectories.x.shape(1);
  if (batch_size == 0 || time_steps < 4) {
    return;
  }

  const float urgency_scale = static_cast<float>(std::clamp(
    (detection_distance_ - best_peer.dist) / (0.55 * detection_distance_), 0.35, 1.0));

  // Leave generous >= 0.45m wall clearance even if Global Path refreshed after robot shifted right
  const double chosen_free = (committed_side_ > 0) ? right_free_m : left_free_m;
  const float target_offset = static_cast<float>(
    std::clamp(chosen_free - 0.45, 0.15, max_lateral_offset_m_));

  const size_t t_start = std::min<size_t>(4, time_steps - 1);
  const size_t t_stride = 2;
  const float dt = data.model_dt;
  const float safety_r = static_cast<float>(peer_safety_radius_);
  const float safety_r2 = safety_r * safety_r;

  // Precompute constant-velocity predicted peer trajectory at evaluated steps
  std::vector<size_t> eval_steps;
  std::vector<float> peer_px;
  std::vector<float> peer_py;
  for (size_t t = t_start; t < time_steps; t += t_stride) {
    eval_steps.push_back(t);
    const float pred_dt = std::min(static_cast<float>(t) * dt, 2.0f);
    peer_px.push_back(static_cast<float>(best_peer.x + best_peer.vx * pred_dt));
    peer_py.push_back(static_cast<float>(best_peer.y + best_peer.vy * pred_dt));
  }
  if (eval_steps.empty()) {
    return;
  }

  const float inv_steps = 1.0f / static_cast<float>(eval_steps.size());
  const float f_p0_x = static_cast<float>(p0_x);
  const float f_p0_y = static_cast<float>(p0_y);
  const float f_rx = static_cast<float>(rx);
  const float f_ry = static_cast<float>(ry);
  const float side_sign = static_cast<float>(committed_side_);

  for (size_t i = 0; i < batch_size; ++i) {
    float deficit_sum = 0.0f;
    float peer_pen_max = 0.0f;

    for (size_t idx = 0; idx < eval_steps.size(); ++idx) {
      const size_t t = eval_steps[idx];
      const float tx_pt = data.trajectories.x(i, t);
      const float ty_pt = data.trajectories.y(i, t);

      if (committed_side_ != 0) {
        const float lat_right = (tx_pt - f_p0_x) * f_rx + (ty_pt - f_p0_y) * f_ry;
        const float lat_committed = side_sign * lat_right;
        const float deficit = std::max(0.0f, target_offset - lat_committed);
        deficit_sum += deficit;
      }

      // Dynamic predicted peer separation penalty
      const float dpx = tx_pt - peer_px[idx];
      const float dpy = ty_pt - peer_py[idx];
      const float d2 = dpx * dpx + dpy * dpy;
      if (d2 < safety_r2) {
        const float dist_p = std::sqrt(d2);
        const float norm_pen = (safety_r - dist_p) / safety_r;
        const float pen = norm_pen * norm_pen;
        if (pen > peer_pen_max) {
          peer_pen_max = pen;
        }
      }
    }

    float total_add = 0.0f;
    if (committed_side_ != 0) {
      const float mean_deficit = deficit_sum * inv_steps;
      const float side_term =
        (cost_power_ > 1) ? std::pow(mean_deficit, static_cast<float>(cost_power_)) : mean_deficit;
      total_add += right_side_preference_weight_ * urgency_scale * side_term;
    }
    if (peer_pen_max > 0.0f) {
      total_add += peer_repulsion_weight_ * peer_pen_max;
    }

    // Soft cap well below CostCritic critical_cost (300.0) and collision_cost (1e6)
    data.costs(i) += std::min(total_add, 45.0f);
  }
}

}  // namespace amr_navigation

PLUGINLIB_EXPORT_CLASS(amr_navigation::KeepRightCritic, mppi::critics::CriticFunction)
