#ifndef AMR_NAVIGATION__KEEP_RIGHT_CRITIC_HPP_
#define AMR_NAVIGATION__KEEP_RIGHT_CRITIC_HPP_

#include <mutex>
#include <string>
#include <unordered_map>

#include "amr_interfaces/msg/robot_telemetry.hpp"
#include "nav2_mppi_controller/critic_function.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace amr_navigation
{

struct PeerTelemetryState
{
  std::string robot_id;
  std::string state;
  std::string nav_state;
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double linear_vel{0.0};
  double angular_vel{0.0};
  bool connected{false};
  bool localization_ok{true};
  rclcpp::Time stamp;
};

/**
 * @class amr_navigation::KeepRightCritic
 * @brief Ego-centric Keep-Right soft preference critic for Nav2 MPPI.
 *
 * Uses localized fleet telemetry (/fleet/robot_telemetry from AMCL+EKF, zero Gazebo
 * ground truth) together with the robot's live local costmap and TF to detect
 * head-on opposing AMRs, verify corridor passability and right-side clearance,
 * commit to a hysteresis-stabilized passing side (preferring ego's RIGHT), and
 * add a bounded soft cost to MPPI candidate rollouts strictly subordinate to
 * obstacle/safety and kinematic critics.
 */
class KeepRightCritic : public mppi::critics::CriticFunction
{
public:
  void initialize() override;
  void score(mppi::CriticData & data) override;

protected:
  static double normalizeAngle(double angle);
  static bool isDockingOrStationaryState(
    const std::string & state, const std::string & nav_state);
  static bool isPeerEligibleOpposing(const PeerTelemetryState & peer);

  void onTelemetry(const amr_interfaces::msg::RobotTelemetry::SharedPtr msg);

  double probeDirectionalFreeClearance(
    double origin_x, double origin_y,
    double fwd_x, double fwd_y,
    double dir_x, double dir_y,
    double max_forward_m,
    double max_lateral_m,
    const std::vector<std::pair<double, double>> & peer_positions_odom) const;

  bool isForwardLaneBlocked(
    double ego_x, double ego_y,
    double fwd_x, double fwd_y,
    double right_x, double right_y,
    double max_forward_m,
    const std::vector<std::pair<double, double>> & peer_positions_odom) const;

  void publishStatus(
    const rclcpp::Time & now,
    bool active,
    const std::string & peer_id,
    int committed_side,
    double dist_m,
    double ttc_s,
    double right_free_m,
    double left_free_m,
    bool corridor_passable,
    const std::string & reason);

  // Configurable YAML parameters
  bool keep_right_enabled_{true};
  std::string robot_id_;
  std::string telemetry_topic_{"/fleet/robot_telemetry"};
  double detection_distance_{4.5};
  double head_on_angle_threshold_deg_{120.0};
  double head_on_angle_threshold_rad_{2.0943951};
  double time_to_collision_threshold_{8.0};
  float right_side_preference_weight_{14.0f};
  float peer_repulsion_weight_{18.0f};
  double peer_safety_radius_{0.82};
  double minimum_passing_clearance_{1.65};
  double min_side_clearance_m_{0.42};
  double unsafe_flip_clearance_m_{0.30};
  double max_lateral_offset_m_{0.55};
  double lateral_conflict_band_{1.45};
  double avoidance_release_distance_{0.65};
  double commit_hysteresis_s_{0.35};
  double goal_disable_distance_{0.75};
  double telemetry_timeout_s_{1.5};
  double robot_half_width_{0.19};
  unsigned int cost_power_{1};

  // ROS interfaces
  rclcpp::Subscription<amr_interfaces::msg::RobotTelemetry>::SharedPtr telemetry_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

  // Thread-safe telemetry cache
  mutable std::mutex peers_mutex_;
  std::unordered_map<std::string, PeerTelemetryState> peers_;
  std::string own_state_{"IDLE"};
  std::string own_nav_state_{"IDLE"};
  rclcpp::Time own_stamp_{0, 0, RCL_ROS_TIME};

  // Hysteresis / avoidance commitment state
  std::string committed_peer_id_;
  int committed_side_{0};  // 0 = NONE, +1 = RIGHT, -1 = LEFT
  double blocked_since_s_{-1.0};
  double narrow_since_s_{-1.0};
  double last_flip_s_{-100.0};
  int side_flip_count_{0};

  // Diagnostic throttling
  bool last_pub_active_{false};
  int last_pub_side_{0};
  std::string last_pub_peer_;
  double last_pub_time_s_{-100.0};
};

}  // namespace amr_navigation

#endif  // AMR_NAVIGATION__KEEP_RIGHT_CRITIC_HPP_
