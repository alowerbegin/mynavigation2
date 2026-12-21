// 实现半自主冻结路径控制器：内联跟踪核心，叠加分段/换向、暂停恢复、障碍检查与终点复核。
// 与 fixed_path 模式的 FixedPathController 完全独立，不共享实现。
#include "nav2_regulated_modules/autonomous_fixed_controller.hpp"
#include "nav2_regulated_modules/detail/autonomous_navigation.hpp"
#include "nav2_regulated_modules/detail/braking_margin.hpp"
#include "nav2_regulated_modules/detail/fixed_path_progress.hpp"
#include "nav2_regulated_modules/detail/terminal_lookahead.hpp"
#include "nav2_regulated_modules/detail/terminal_position.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "spdlog_wrapper.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

namespace nav2_regulated_modules
{
void AutonomousFixedPathController::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name, std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap)
{
  node_ = parent.lock();
  if (!node_)
  {
    throw nav2_core::PlannerException("Autonomous fixed controller has no parent");
  }
  tf_ = tf;
  costmap_ = costmap;
  const auto parameter = [&](const std::string & key, const double value)
  {
    nav2_util::declare_parameter_if_not_declared(node_, name + "." + key, rclcpp::ParameterValue(value));
    const double result = node_->get_parameter(name + "." + key).as_double();
    if (!std::isfinite(result) || result <= 0.0)
    {
      throw std::invalid_argument("Autonomous fixed controller parameter must be positive: " + key);
    }
    return result;
  };
  settle_duration_ = parameter("settle_duration", 0.5);
  brake_stable_duration_ = parameter("brake_stable_duration", 0.2);
  cusp_settle_duration_ = parameter("cusp_settle_duration", 0.25);
  cusp_brake_stable_duration_ = parameter("cusp_brake_stable_duration", 0.15);
  terminal_review_timeout_ = parameter("terminal_review_timeout", 2.0);
  terminal_capture_margin_ = parameter("terminal_capture_margin", 0.02);
  trim_limits_.max_speed = parameter("terminal_trim_max_speed", 0.02);
  trim_limits_.max_step = parameter("terminal_trim_max_step", 0.02);
  trim_limits_.max_distance = parameter("terminal_trim_max_distance", 0.03);
  trim_limits_.timeout = parameter("terminal_trim_timeout", 5.0);
  trim_confirm_duration_ = parameter("terminal_trim_confirm_duration", 0.2);
  nav2_util::declare_parameter_if_not_declared(node_, name + ".terminal_trim_max_attempts", rclcpp::ParameterValue(2));
  const auto attempts = node_->get_parameter(name + ".terminal_trim_max_attempts").as_int();
  if (attempts < 1 || attempts > 2 || trim_limits_.max_speed > 0.02 || trim_limits_.max_step > 0.02 || trim_limits_.max_distance > 0.03 || trim_limits_.max_step > trim_limits_.max_distance || trim_limits_.timeout > 5.0 || trim_confirm_duration_ >= terminal_review_timeout_)
  {
    throw std::invalid_argument("Autonomous fixed trim exceeds bounded speed, distance, attempts or review limits");
  }
  trim_limits_.max_attempts = static_cast<unsigned int>(attempts);
  // 跟踪核心参数：沿用 tracker. 前缀，与原 launch 的 tracker 字典一致。
  const auto track = [&](const std::string & key, const double value)
  {
    nav2_util::declare_parameter_if_not_declared(node_, name + ".tracker." + key, rclcpp::ParameterValue(value));
    return node_->get_parameter(name + ".tracker." + key).as_double();
  };
  const auto track_bool = [&](const std::string & key, const bool value)
  {
    nav2_util::declare_parameter_if_not_declared(node_, name + ".tracker." + key, rclcpp::ParameterValue(value));
    return node_->get_parameter(name + ".tracker." + key).as_bool();
  };
  const auto track_int = [&](const std::string & key, const int value)
  {
    nav2_util::declare_parameter_if_not_declared(node_, name + ".tracker." + key, rclcpp::ParameterValue(value));
    return node_->get_parameter(name + ".tracker." + key).as_int();
  };
  base_linear_speed_ = track("desired_linear_vel", 1.5);
  speed_limit_ = base_linear_speed_;
  lookahead_dist_ = track("lookahead_dist", 0.45);
  min_lookahead_dist_ = track("min_lookahead_dist", 0.25);
  max_lookahead_dist_ = track("max_lookahead_dist", 0.75);
  lookahead_time_ = track("lookahead_time", 1.5);
  start_position_tolerance_ = track("start_position_tolerance", 1.20);
  direct_tracking_lateral_tolerance_ = track("direct_tracking_lateral_tolerance", 0.20);
  start_offset_speed_limit_ = track("start_offset_speed_limit", 0.30);
  start_speed_limit_distance_ = track("start_speed_limit_distance", 0.50);
  start_speed_release_yaw_tolerance_ = track("start_speed_release_yaw_tolerance", 0.3490658503988659);
  start_speed_release_stable_cycles_ = track_int("start_speed_release_stable_cycles", 10);
  direct_tracking_max_yaw_error_ = track("direct_tracking_max_yaw_error", 0.2617993877991494);
  initial_yaw_tolerance_ = track("initial_yaw_tolerance", 0.05235987755982989);
  rotate_to_heading_angular_vel_ = track("rotate_to_heading_angular_vel", 0.4);
  tracking_angular_vel_limit_ = track("tracking_angular_vel_limit", rotate_to_heading_angular_vel_);
  tracking_max_angular_accel_ = track("max_angular_accel", 0.8);
  rotate_to_heading_kp_ = track("rotate_to_heading_kp", 1.5);
  min_approach_linear_velocity_ = track("min_approach_linear_velocity", 0.005);
  approach_velocity_scaling_dist_ = track("approach_velocity_scaling_dist", 0.8);
  goal_linear_deceleration_ = track("goal_linear_deceleration", 0.25);
  goal_final_approach_velocity_ = track("goal_final_approach_velocity", 0.01);
  goal_stop_entry_tolerance_ = track("goal_stop_entry_tolerance", 0.0);
  terminal_convergence_enabled_ = track_bool("terminal_convergence_enabled", true);
  goal_braking_reaction_time_ = track("goal_braking_reaction_time", 0.1);
  goal_braking_distance_margin_ = track("goal_braking_distance_margin", 0.1);
  dynamic_goal_braking_margin_enabled_ = track_bool("dynamic_goal_braking_margin_enabled", true);
  goal_braking_min_distance_margin_ = track("goal_braking_min_distance_margin", 0.03);
  goal_braking_margin_transition_speed_ = track("goal_braking_margin_transition_speed", 0.3);
  goal_terminal_lookahead_dist_ = track("goal_terminal_lookahead_dist", 0.2);
  goal_terminal_lookahead_reference_speed_ = track("goal_terminal_lookahead_reference_speed", 0.75);
  goal_terminal_lookahead_speed_gain_ = track("goal_terminal_lookahead_speed_gain", 0.1);
  goal_terminal_lookahead_min_dist_ = track("goal_terminal_lookahead_min_dist", 0.15);
  goal_terminal_lookahead_max_dist_ = track("goal_terminal_lookahead_max_dist", 0.25);
  alignment_stable_cycles_ = track_int("alignment_stable_cycles", 1);
  transform_tolerance_ = track("transform_tolerance", 0.2);
  if (!std::isfinite(base_linear_speed_) || base_linear_speed_ <= 0.0 ||
    lookahead_dist_ <= 0.0 || min_lookahead_dist_ <= 0.0 || max_lookahead_dist_ < min_lookahead_dist_ ||
    !std::isfinite(tracking_angular_vel_limit_) || tracking_angular_vel_limit_ <= 0.0 ||
    !std::isfinite(tracking_max_angular_accel_) || tracking_max_angular_accel_ <= 0.0 ||
    !std::isfinite(goal_linear_deceleration_) || goal_linear_deceleration_ <= 0.0 ||
    !std::isfinite(goal_final_approach_velocity_) || goal_final_approach_velocity_ < 0.0 ||
    !std::isfinite(goal_stop_entry_tolerance_) || goal_stop_entry_tolerance_ < 0.0 ||
    !std::isfinite(goal_terminal_lookahead_dist_) || goal_terminal_lookahead_min_dist_ <= 0.0 ||
    goal_terminal_lookahead_max_dist_ < goal_terminal_lookahead_min_dist_ ||
    goal_terminal_lookahead_dist_ < goal_terminal_lookahead_min_dist_ ||
    goal_terminal_lookahead_dist_ > goal_terminal_lookahead_max_dist_ ||
    min_approach_linear_velocity_ <= 0.0 || min_approach_linear_velocity_ > base_linear_speed_ ||
    !std::isfinite(start_offset_speed_limit_) || start_offset_speed_limit_ <= 0.0 ||
    !std::isfinite(start_speed_limit_distance_) || start_speed_limit_distance_ <= 0.0 ||
    start_speed_release_stable_cycles_ < 1)
  {
    throw std::invalid_argument("Autonomous fixed tracker parameters are invalid");
  }
  trim_speed_limit_ = std::min(base_linear_speed_, trim_limits_.max_speed);
  if (terminal_review_timeout_ <= settle_duration_)
  {
    throw std::invalid_argument("Terminal position review timeout must exceed settle duration");
  }
  if (cusp_settle_duration_ > settle_duration_ || cusp_brake_stable_duration_ > brake_stable_duration_)
  {
    throw std::invalid_argument("Cusp settle and brake durations must not exceed terminal durations");
  }
  max_angular_ = parameter("max_angular_velocity", 0.4);
  max_accel_ = parameter("max_angular_acceleration", 0.8);
  obstacle_timeout_ = parameter("obstacle_timeout", 60.0);
  // 局部 Costmap 足迹停车开关：false时不再因代价地图障碍下发零速
  nav2_util::declare_parameter_if_not_declared(node_, name + ".obstacle_check_enabled", rclcpp::ParameterValue(true));
  obstacle_check_enabled_ = node_->get_parameter(name + ".obstacle_check_enabled").as_bool();
  localization_timeout_ = parameter("localization_timeout", 0.3);
  tracking_localization_timeout_ = parameter("tracking_localization_timeout", std::max(0.6, localization_timeout_));
  terminal_localization_distance_ = parameter("terminal_localization_distance", 0.5);
  short_pause_timeout_ = parameter("short_pause_timeout", 0.5);
  resume_stable_duration_ = parameter("resume_stable_duration", 0.15);
  resume_distance_ = parameter("resume_distance", 0.2);
  resume_linear_acceleration_ = parameter("resume_linear_acceleration", 0.5);
  start_release_jerk_ = parameter("start_release_jerk", 1.0);
  nav2_util::declare_parameter_if_not_declared(node_, name + ".rotation_distance", rclcpp::ParameterValue(1e-6));
  rotation_distance_ = node_->get_parameter(name + ".rotation_distance").as_double();
  nav2_util::declare_parameter_if_not_declared(node_, name + ".rotation_position_tolerance", rclcpp::ParameterValue(0.0));
  rotation_position_tolerance_ = node_->get_parameter(name + ".rotation_position_tolerance").as_double();
  // 换向链路：换向点捕获半径、实测过零速度门限与前一段的换向减速度。
  reversal_capture_radius_ = parameter("reversal_capture_radius", 0.01);
  reversal_cross_speed_ = parameter("reversal_cross_speed", 0.03);
  // 旋转段到位门限：航向误差、残余角速度和位置捕获半径三项同时满足才交接。
  rotation_gate_yaw_ = parameter("rotation_gate_yaw", 0.0349065850398866);
  rotation_gate_rate_ = parameter("rotation_gate_rate", 0.05);
  rotation_timeout_ = parameter("rotation_timeout", 8.0);
  rotation_capture_radius_ = parameter("rotation_capture_radius", 0.01);
  if (resume_stable_duration_ >= short_pause_timeout_)
  {
    throw std::invalid_argument("Autonomous fixed resume stability must fit inside the short pause window");
  }
  if (tracking_localization_timeout_ < localization_timeout_)
  {
    throw std::invalid_argument("Autonomous fixed tracking localization timeout must cover the strict timeout");
  }
  period_ = 1.0 / node_->get_parameter("controller_frequency").as_double();
  control_duration_ = period_;  // 跟踪核心与包装器共用同一控制周期
  collision_ = std::make_unique<nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>(costmap_->getCostmap());
  status_pub_ = node_->create_publisher<std_msgs::msg::String>("autonomous_fixed/execution_status", rclcpp::QoS(10));
  // Controller Server 在加载插件后才构造 OdomSubscriber，故在这里先声明同一参数。
  nav2_util::declare_parameter_if_not_declared(node_, "odom_topic", rclcpp::ParameterValue(std::string("odom")));
  const auto odom_topic = node_->get_parameter("odom_topic").as_string();
  // 与 Controller Server 一致：motion_state 使用底盘反馈，其余话题保留 Odometry 兼容。
  if (odom_topic.substr(odom_topic.find_last_of('/') + 1) == "motion_state")
  {
    odom_sub_ = node_->create_subscription<byd_custom_msgs::msg::MotionState>(odom_topic, rclcpp::SensorDataQoS(), [this](byd_custom_msgs::msg::MotionState::ConstSharedPtr sample)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      odom_ = nav_msgs::msg::Odometry();
      odom_.header = sample->header;
      odom_.twist.twist.linear.x = sample->v_car;
      odom_.twist.twist.angular.z = sample->w_car;
      odom_received_ = std::chrono::steady_clock::now();
      has_odom_ = true;
    });
  }
  else
  {
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(odom_topic, rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr sample)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      odom_ = *sample;
      odom_received_ = std::chrono::steady_clock::now();
      has_odom_ = true;
    });
  }
}

void AutonomousFixedPathController::activate()
{
}

void AutonomousFixedPathController::deactivate()
{
  std::lock_guard<std::mutex> lock(mutex_);
  ready_ = false;
  terminal_review_.reset();
  trim_.reset();
  localization_pause_.reset();
  last_localized_pose_.reset();
  resume_ramp_active_ = false;
  rotation_leg_active_ = false;
  rotation_leg_since_ = -1.0;
  rotation_budget_ = 0.0;
  rotation_log_time_ = -1.0;
  handover_wait_since_ = -1.0;
  phase_ = Phase::STOPPED;
  track_stop_latched_ = false;
}

void AutonomousFixedPathController::cleanup()
{
  odom_sub_.reset();
  status_pub_.reset();
  collision_.reset();
  costmap_.reset();
  tf_.reset();
  node_.reset();
}

void AutonomousFixedPathController::setPlan(const nav_msgs::msg::Path & path)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto segments = detail::splitFixedPath(path, rotation_distance_);
  // 一次派发允许 1~4 段：单段、反方向平移对、[平移][旋转][平移]、[平移][平移][旋转][平移]
  // 等连续序列；旋转段最多一个且不能是末段（末段旋转仍按单段纯旋转处理）。
  const std::size_t rotations = static_cast<std::size_t>(std::count_if(
      segments.begin(), segments.end(), [](const detail::FixedSegment & segment) {return segment.rotation;}));
  const bool single = segments.size() == 1;
  const bool sequence_ok = segments.size() >= 2 && segments.size() <= 4 && rotations <= 1 && !segments.back().rotation;
  if (!single && !sequence_ok)
  {
    throw nav2_core::PlannerException(
            "Autonomous fixed controller requires one segment or a contiguous sequence of at most four segments with one inner rotation");
  }
  path_ = path;
  cursor_ = 0;
  legs_.clear();
  leg_kinds_.clear();
  leg_directions_.clear();
  leg_ = 0;
  rotation_leg_active_ = false;
  rotation_leg_since_ = -1.0;
  rotation_budget_ = 0.0;
  rotation_log_time_ = -1.0;
  handover_wait_since_ = -1.0;
  rotation_only_ = single && segments.front().rotation;
  for (const auto & segment : segments)
  {
    nav_msgs::msg::Path leg;
    leg.header = path.header;
    leg.poses.assign(path.poses.begin() + segment.first, path.poses.begin() + segment.last + 1);
    legs_.push_back(std::move(leg));
    leg_kinds_.push_back(segment.rotation ? LegKind::ROTATION : LegKind::TRANSLATION);
    leg_directions_.push_back(segment.direction);
  }
  if (!rotation_only_)
  {
    if (leg_kinds_.front() == LegKind::ROTATION)
    {
      // 序列以旋转开头：先原地转到目标朝向，再交给后续平移段。
      rotation_leg_active_ = true;
      trim_direction_ = leg_directions_.back();
      status("ROTATING");
    }
    else
    {
      // 链条第一段是穿越段性质：段末不锁停，按换向减速度直接降到捕获半径。
      trim_direction_ = leg_directions_.front();
      loadTrackPath(legs_.front(), false);
    }
  }
  tracker_loaded_ = !rotation_only_ && leg_kinds_.front() == LegKind::TRANSLATION;
  terminal_ = rotation_only_;
  ready_ = false;
  terminal_review_.reset();
  trim_.reset();
  stable_terminal_pose_.reset();
  trim_paused_ = false;
  trim_confirm_stamp_.reset();
  trim_resume_since_.reset();
  blocked_.reset();
  clear_.reset();
  localization_hard_wait_ = false;
  localization_hard_reason_.clear();
  localization_pause_.reset();
  localization_fresh_since_.reset();
  localization_fresh_frames_ = 0;
  localization_latest_stamp_ = 0.0;
  last_localized_pose_.reset();
  last_localized_stamp_ = 0.0;
  resume_ramp_active_ = false;
  localization_reason_ = "NONE";
  last_status_reason_.clear();
  diagnostic_pause_duration_ = 0.0;
  diagnostic_tf_stamp_ = 0;
  diagnostic_tf_age_ = 1e9;
  diagnostic_odom_age_ = 1e9;
  diagnostic_receive_age_ = 1e9;
  collision_log_time_ = -1.0;
  health_log_time_ = -1.0;
  collision_reason_.clear();
  last_phase_.clear();
  terminal_log_phase_.clear();
  terminal_log_time_ = -1.0;
  // 以旋转开头的序列首拍就是原地转向，状态不能报成 TRACKING。
  status(rotation_leg_active_ ? "ROTATING" : "TRACKING");
}

void AutonomousFixedPathController::setSpeedLimit(const double & speed, const bool & percentage)
{
  std::lock_guard<std::mutex> lock(mutex_);
  // 与跟踪核心一致：无限速哨兵恢复基础速度，非有限或被拒绝的负值忽略。
  if (speed == nav2_costmap_2d::NO_SPEED_LIMIT)
  {
    speed_limit_ = base_linear_speed_;
  }
  else if (std::isfinite(speed) && speed >= 0.0)
  {
    const double limit = percentage ? base_linear_speed_ * std::clamp(speed / 100.0, 0.0, 1.0) : speed;
    speed_limit_ = std::min(base_linear_speed_, limit);
  }
  else
  {
    return;
  }
  trim_speed_limit_ = std::min(base_linear_speed_, std::min(trim_limits_.max_speed, speed_limit_));
}

bool AutonomousFixedPathController::isTerminalStopLatched()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return ready_;
}

bool AutonomousFixedPathController::isTerminalPositionAccurate()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return ready_;
}

// 发布带执行标识的控制阶段状态，供协调器区分当前段心跳与迟到消息。
void AutonomousFixedPathController::status(const std::string & phase)
{
  const double time = node_->now().seconds();
  const std::string reason = phase == "WAIT_OBSTACLE" ? (collision_reason_.empty() ? "OBSTACLE_CLEARING" : collision_reason_) : localization_reason_;
  if (phase == last_phase_ && reason == last_status_reason_ && time >= last_status_time_ && time - last_status_time_ < 0.2)
  {
    return;
  }
  std::ostringstream stream;
  const auto finite_age = [](const double value)
  {
    return std::isfinite(value) ? value : 1e9;
  };
  stream << std::fixed << std::setprecision(6);
  stream << "{\"execution_id\":" << rclcpp::Time(path_.header.stamp).nanoseconds() << ",\"point_index\":" << cursor_ << ",\"phase\":\"" << phase << "\",\"reason\":\"" << reason << "\",\"tf_stamp_ns\":" << diagnostic_tf_stamp_ << ",\"tf_age\":" << finite_age(diagnostic_tf_age_) << ",\"odom_age\":" << finite_age(diagnostic_odom_age_) << ",\"receive_age\":" << finite_age(diagnostic_receive_age_) << ",\"pause_duration\":" << diagnostic_pause_duration_ << "}";
  std_msgs::msg::String message;
  message.data = stream.str();
  status_pub_->publish(message);
  const bool hard_transition = phase == "WAIT_LOCALIZATION" && phase != last_phase_;
  if (hard_transition || ((reason != last_status_reason_ || reason != "NONE") && (health_log_time_ < 0.0 || time < health_log_time_ || time - health_log_time_ >= 1.0)))
  {
    RCLCPP_INFO(node_->get_logger(), "Autonomous fixed execution health: execution=%lld phase=%s reason=%s tf_age=%.6f odom_age=%.6f receive_age=%.6f pause=%.3f", static_cast<long long>(rclcpp::Time(path_.header.stamp).nanoseconds()), phase.c_str(), reason.c_str(), diagnostic_tf_age_, diagnostic_odom_age_, diagnostic_receive_age_, diagnostic_pause_duration_);
    health_log_time_ = time;
  }
  last_phase_ = phase;
  last_status_reason_ = reason;
  last_status_time_ = time;
}

// 将定位失效转换为受控暂停，连续有效样本满足恢复条件后继续本段，持续异常交由超时处理。
bool AutonomousFixedPathController::pauseForLocalization(const bool valid, const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & measured, const double stamp, const double steady_time)
{
  if (!valid || localization_pause_.paused_since || localization_hard_wait_)
  {
    const bool invalid_expired = localization_pause_.update(valid, steady_time, short_pause_timeout_);
    diagnostic_pause_duration_ = localization_pause_.duration(steady_time);
    // 只清连续验收；已消耗的位置复核时间、微调次数／位移／截止时间继续保留。
    ready_ = false;
    terminal_review_.brake_complete = false;
    terminal_review_.brake_since.reset();
    terminal_review_.settled_since.reset();
    terminal_review_.last_time.reset();
    trim_paused_ = trim_.active;
    trim_confirm_stamp_.reset();
    trim_resume_since_.reset();
    clear_.reset();
    if (!localization_hard_wait_ && invalid_expired)
    {
      localization_hard_wait_ = true;
      localization_hard_reason_ = "SHORT_PAUSE_EXPIRED";
    }
    if (valid && !localization_hard_wait_)
    {
      // 首次启动曾缺数据时，用第一帧新鲜定位建立恢复基准，仍等待后续源帧稳定。
      if (!last_localized_pose_)
      {
        last_localized_pose_ = pose;
        last_localized_time_ = steady_time;
        last_localized_stamp_ = stamp;
      }
      // 旧位姿可能已滞后接近 TF 门限；按源时间间隔允许真实运动，不能只用本地接收间隔。
      const double elapsed = std::max(std::max(0.0, steady_time - last_localized_time_), stamp - last_localized_stamp_);
      detail::FixedSegment segment;
      segment.last = path_.poses.size() - 1;
      const auto nearest = detail::advanceFixedCursor(path_, segment, cursor_, pose);
      if (stamp < last_localized_stamp_ || (localization_fresh_since_ && stamp < localization_latest_stamp_) || (!rotation_only_ && !rotation_leg_active_ && measured.linear.x * trim_direction_ < -0.01) || detail::fixedDistance(pose, *last_localized_pose_) > base_linear_speed_ * elapsed + 0.05 || std::abs(detail::fixedAngle(tf2::getYaw(pose.pose.orientation) - tf2::getYaw(last_localized_pose_->pose.orientation))) > max_angular_ * elapsed + 0.1 || detail::fixedDistance(pose, path_.poses[nearest]) > resume_distance_)
      {
        localization_hard_wait_ = true;
        localization_hard_reason_ = "RESUME_POSE_DISCONTINUITY";
      }
      else if (stamp > last_localized_stamp_)
      {
        if (!localization_fresh_since_)
        {
          localization_fresh_since_ = steady_time;
          localization_first_fresh_stamp_ = stamp;
          localization_latest_stamp_ = stamp;
          localization_fresh_frames_ = 1;
        }
        else if (stamp > localization_latest_stamp_)
        {
          localization_latest_stamp_ = stamp;
          ++localization_fresh_frames_;
        }
        if (localization_fresh_frames_ >= 2 && stamp > localization_first_fresh_stamp_ && steady_time - *localization_fresh_since_ >= resume_stable_duration_)
        {
          localization_pause_.reset();
          localization_fresh_since_.reset();
          resume_command_ = measured;
          resume_command_time_ = steady_time;
          resume_ramp_active_ = true;
          localization_reason_ = "RESUMED";
          last_localized_pose_ = pose;
          last_localized_time_ = steady_time;
          last_localized_stamp_ = stamp;
          return false;
        }
        localization_reason_ = "RESUME_STABILIZING";
      }
      else
      {
        localization_fresh_since_.reset();
        localization_fresh_frames_ = 0;
        localization_reason_ = "RESUME_WAIT_NEW_TF";
      }
    }
    else if (!valid)
    {
      localization_fresh_since_.reset();
      localization_fresh_frames_ = 0;
    }
    if (localization_hard_wait_)
    {
      localization_reason_ = localization_hard_reason_;
    }
    status(localization_hard_wait_ ? "WAIT_LOCALIZATION" : "PAUSED_LOCALIZATION");
    return true;
  }
  diagnostic_pause_duration_ = 0.0;
  if (!last_localized_pose_ || stamp > last_localized_stamp_)
  {
    last_localized_pose_ = pose;
    last_localized_time_ = steady_time;
    last_localized_stamp_ = stamp;
  }
  return false;
}

// 对定位恢复后的指令逐周期限幅，避免暂停前后速度不连续。
geometry_msgs::msg::Twist AutonomousFixedPathController::limitResumeCommand(const geometry_msgs::msg::Twist & command, const double steady_time)
{
  if (!resume_ramp_active_)
  {
    return command;
  }
  const double dt = std::clamp(steady_time - resume_command_time_, 0.0, 0.05);
  const auto increase = [dt](const double previous, const double target, const double acceleration)
  {
    // 安全停车／降低限速立即生效；仅对恢复时幅值增加限加速度。
    if (previous * target < 0.0)
    {
      return 0.0;
    }
    return std::copysign(std::min(std::abs(target), std::abs(previous) + acceleration * dt), target);
  };
  auto result = command;
  result.linear.x = increase(resume_command_.linear.x, command.linear.x, resume_linear_acceleration_);
  result.angular.z = increase(resume_command_.angular.z, command.angular.z, max_accel_);
  resume_command_ = result;
  resume_command_time_ = steady_time;
  if (std::abs(result.linear.x - command.linear.x) < 1e-6 && std::abs(result.angular.z - command.angular.z) < 1e-6)
  {
    resume_ramp_active_ = false;
  }
  return result;
}

// 记录终点位置、航向、停稳及定位和反馈时间信息，便于逐项复核末端状态。
void AutonomousFixedPathController::logTerminalReview(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & measured, const double xy, const double yaw, const double xy_tolerance, const bool stationary, const double tf_stamp, const double tf_age, const double odom_age, const double receive_age)
{
  const double time = node_->now().seconds();
  const std::string phase = detail::fixedReviewPhaseName(terminal_review_.phase);
  if (phase == terminal_log_phase_ && time >= terminal_log_time_ && time - terminal_log_time_ < 1.0)
  {
    return;
  }
  const auto elapsed = [time](const std::optional<double> & since)
  {
    return since ? std::max(0.0, time - *since) : 0.0;
  };
  const double dx = pose.pose.position.x - path_.poses.back().pose.position.x;
  const double dy = pose.pose.position.y - path_.poses.back().pose.position.y;
  RCLCPP_INFO(node_->get_logger(), "Autonomous fixed terminal review: execution=%lld phase=%s xy=%.6fm tolerance=%.6fm dx=%.6fm dy=%.6fm yaw_error=%.6frad vx=%.6fm/s wz=%.6frad/s stopped=%s brake=%.3fs settle=%.3fs position_wait=%.3fs trim_attempts=%u trim_step=%.6fm trim_total=%.6fm pose_stamp=%.9f tf_stamp=%.9f tf_age=%.6fs odom_stamp=%.9f odom_age=%.6fs receive_age=%.6fs", static_cast<long long>(rclcpp::Time(path_.header.stamp).nanoseconds()), phase.c_str(), xy, xy_tolerance, dx, dy, yaw, measured.linear.x, measured.angular.z, stationary ? "true" : "false", elapsed(terminal_review_.brake_since), elapsed(terminal_review_.settled_since), elapsed(terminal_review_.position_since), trim_.attempts, trim_.step_distance, trim_.distance, rclcpp::Time(pose.header.stamp).seconds(), tf_stamp, tf_age, rclcpp::Time(odom_.header.stamp).seconds(), odom_age, receive_age);
  terminal_log_phase_ = phase;
  terminal_log_time_ = time;
}

// 按预测运动检查车体足迹和扫掠区域，覆盖当前命令与制动相关的运动范围。
bool AutonomousFixedPathController::trajectoryFree(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & measured, const geometry_msgs::msg::Twist & command)
{
  const auto reject = [&](const std::string & reason, const double x, const double y, const double yaw, const double cost, const int cell_x, const int cell_y, const int center_cost, const double predicted_time)
  {
    collision_reason_ = reason;
    const double time = node_->now().seconds();
    if (collision_log_time_ < 0.0 || time < collision_log_time_ || time - collision_log_time_ >= 1.0)
    {
      // 栅格是拒绝足迹的中心索引，不能把它等同于足迹边界的具体障碍点。
      RCLCPP_WARN(node_->get_logger(), "Autonomous fixed trajectory blocked: execution=%lld reason=%s frame=%s x=%.6f y=%.6f yaw=%.6f predicted_time=%.3f footprint_cost=%.1f center_cell=(%d,%d) center_cost=%d map_current=%s measured=(%.6f,%.6f) command=(%.6f,%.6f)", static_cast<long long>(rclcpp::Time(path_.header.stamp).nanoseconds()), reason.c_str(), pose.header.frame_id.c_str(), x, y, yaw, predicted_time, cost, cell_x, cell_y, center_cost, costmap_->isCurrent() ? "true" : "false", measured.linear.x, measured.angular.z, command.linear.x, command.angular.z);
      collision_log_time_ = time;
    }
    return false;
  };
  if (!costmap_->isCurrent())
  {
    return reject("COSTMAP_STALE", pose.pose.position.x, pose.pose.position.y, tf2::getYaw(pose.pose.orientation), -1.0, -1, -1, -1, 0.0);
  }
  auto * map = costmap_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(map->getMutex()));
  const auto footprint = costmap_->getRobotFootprint();
  if (footprint.size() < 3)
  {
    throw nav2_core::PlannerException("Autonomous fixed footprint unavailable");
  }
  double path_x = 0.0;
  double path_y = 0.0;
  double path_yaw = 0.0;
  const bool trim_motion = trim_.active || (trim_.started && std::abs(measured.linear.x) > 0.001);
  if (trim_motion && pose.header.frame_id != path_.header.frame_id)
  {
    const auto transform = tf_->lookupTransform(path_.header.frame_id, pose.header.frame_id, tf2::TimePointZero);
    path_x = transform.transform.translation.x;
    path_y = transform.transform.translation.y;
    path_yaw = tf2::getYaw(transform.transform.rotation);
  }
  std::size_t samples = 0;
  const auto free = [&](const double x, const double y, const double yaw)
  {
    const double predicted_time = static_cast<double>(samples++) * std::min(period_, 0.02);
    unsigned int mx = 0;
    unsigned int my = 0;
    const bool inside = map->worldToMap(x, y, mx, my);
    const int cell_x = inside ? static_cast<int>(mx) : -1;
    const int cell_y = inside ? static_cast<int>(my) : -1;
    const int center_cost = inside ? static_cast<int>(map->getCost(mx, my)) : -1;
    if (trim_motion && !trimPoseAllowed(path_x + x * std::cos(path_yaw) - y * std::sin(path_yaw), path_y + x * std::sin(path_yaw) + y * std::cos(path_yaw)))
    {
      return reject("TRIM_CORRIDOR", x, y, yaw, -1.0, cell_x, cell_y, center_cost, predicted_time);
    }
    const double cost = collision_->footprintCostAtPose(x, y, yaw, footprint);
    if (cost >= 0.0 && cost < nav2_costmap_2d::LETHAL_OBSTACLE)
    {
      return true;
    }
    const double reaction = 0.1 + std::max(0.25 / 8.0, max_accel_ / 6.0);
    const std::string reason = predicted_time == 0.0 ? "CURRENT_FOOTPRINT" : predicted_time < reaction ? "REACTION_FOOTPRINT" : predicted_time < 0.5 + reaction ? "COMMAND_FOOTPRINT" : "BRAKING_FOOTPRINT";
    return reject(reason, x, y, yaw, cost, cell_x, cell_y, center_cost, predicted_time);
  };
  const bool safe = detail::autonomousTerminalTrajectory(pose.pose.position.x, pose.pose.position.y, tf2::getYaw(pose.pose.orientation), measured.linear.x, measured.angular.z, command.linear.x, command.angular.z, max_accel_, period_, free);
  if (safe)
  {
    collision_reason_.clear();
  }
  return safe;
}

// 检查末端微调候选位置的几何与成本地图条件。
bool AutonomousFixedPathController::trimPoseAllowed(const double x, const double y) const
{
  if (rotation_only_ || path_.poses.size() < 2)
  {
    return false;
  }
  const auto & goal = path_.poses.back().pose.position;
  double tail = 0.0;
  double nearest = 1e9;
  bool end_plane = false;
  for (std::size_t i = path_.poses.size() - 1; i > 0 && tail < 0.2; --i)
  {
    const auto & a = path_.poses[i - 1].pose.position;
    const auto & b = path_.poses[i].pose.position;
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length = std::hypot(dx, dy);
    if (length < 1e-6)
    {
      continue;
    }
    if (!end_plane)
    {
      // 不越过本段终点平面；微调也不能提前进入下一换向段。
      if ((x - goal.x) * dx / length + (y - goal.y) * dy / length > 0.0001)
      {
        return false;
      }
      end_plane = true;
    }
    const double first = std::max(0.0, 1.0 - (0.2 - tail) / length);
    const double projection = std::clamp(((x - a.x) * dx + (y - a.y) * dy) / (length * length), first, 1.0);
    nearest = std::min(nearest, std::hypot(x - a.x - projection * dx, y - a.y - projection * dy));
    tail += length;
  }
  return end_plane && nearest <= std::min(0.02, terminal_capture_margin_);
}

// 在末端微调阶段生成受限平移或转向命令，结合误差与反馈速度决定动作。
geometry_msgs::msg::Twist AutonomousFixedPathController::trimCommand(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & measured, const double xy_tolerance)
{
  geometry_msgs::msg::Twist command;
  const auto & goal = path_.poses.back().pose.position;
  const double dx = goal.x - pose.pose.position.x;
  const double dy = goal.y - pose.pose.position.y;
  const double distance = std::hypot(dx, dy);
  // 在成功半径内留出停车余量；完成后必须重新执行 BRAKE 和完整精度验收。
  if (distance <= 0.5 * xy_tolerance + 0.2 * std::abs(measured.linear.x))
  {
    trim_.active = false;
    terminal_review_.reset();
    trim_confirm_stamp_.reset();
    return command;
  }
  const double bearing = std::atan2(dy, dx) + (trim_direction_ < 0 ? M_PI : 0.0);
  const double error = detail::fixedAngle(bearing - tf2::getYaw(pose.pose.orientation));
  command.angular.z = detail::autonomousHeadingCommand(error, measured.angular.z, max_angular_, max_accel_, period_, 0.04);
  command.linear.x = detail::fixedTrimLinear(trim_, trim_limits_, distance, xy_tolerance, error, measured.linear.x, measured.angular.z, trim_direction_, trim_speed_limit_, period_);
  terminal_review_.phase = std::abs(error) > 0.08 || std::abs(measured.angular.z) > 0.08 ? detail::FixedReviewPhase::TRIM_ALIGN : detail::FixedReviewPhase::POSITION_TRIM;
  return command;
}

geometry_msgs::msg::TwistStamped AutonomousFixedPathController::computeVelocityCommands(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity, nav2_core::GoalChecker * checker)
{
  std::lock_guard<std::mutex> lock(mutex_);
  ready_ = false;
  geometry_msgs::msg::TwistStamped command;
  command.header.frame_id = costmap_->getBaseFrameID();
  command.header.stamp = node_->now();
  if (path_.poses.empty() || !checker)
  {
    throw nav2_core::PlannerException("Autonomous fixed path or goal checker unavailable");
  }
  const double time = node_->now().seconds();
  const double odom_age = has_odom_ ? time - rclcpp::Time(odom_.header.stamp).seconds() : 1e9;
  const double receive_age = has_odom_ ? std::chrono::duration<double>(std::chrono::steady_clock::now() - odom_received_).count() : 1e9;
  const auto & measured = odom_.twist.twist;
  const bool fresh = odom_age >= -0.05 && odom_age <= 0.2 && receive_age <= 0.2 && std::isfinite(measured.linear.x) && std::isfinite(measured.linear.y) && std::isfinite(measured.angular.z);
  const double steady_time = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  if (fresh && !detail::accountFixedTrim(trim_, steady_time, measured.linear.x))
  {
    status("FAILED");
    throw nav2_core::PlannerException("Autonomous fixed trim feedback gap or invalid budget timing");
  }
  if (trim_.started && (trim_.distance >= trim_limits_.max_distance || trim_.step_distance >= trim_limits_.max_step))
  {
    status("FAILED");
    throw nav2_core::PlannerException("Autonomous fixed trim displacement including brake coast exceeded budget");
  }
  double tf_stamp = 0.0;
  double tf_age = 1e9;
  bool transform_available = false;
  // 定位门控使用源时间戳，不能把查询缓存成功当作定位仍在更新。
  try
  {
    const auto transform = tf_->lookupTransform(path_.header.frame_id, costmap_->getBaseFrameID(), tf2::TimePointZero);
    tf_stamp = rclcpp::Time(transform.header.stamp).seconds();
    tf_age = time - tf_stamp;
    diagnostic_tf_stamp_ = std::max<int64_t>(0, rclcpp::Time(transform.header.stamp).nanoseconds());
    transform_available = tf_stamp > 0.0;
  }
  catch (const tf2::TransformException &)
  {
    diagnostic_tf_stamp_ = 0;
  }
  diagnostic_tf_age_ = tf_age;
  diagnostic_odom_age_ = odom_age;
  diagnostic_receive_age_ = receive_age;
  localization_reason_ = "NONE";
  if (!fresh)
  {
    localization_reason_ = !has_odom_ ? "ODOM_MISSING" : !std::isfinite(measured.linear.x) || !std::isfinite(measured.linear.y) || !std::isfinite(measured.angular.z) ? "ODOM_INVALID" : odom_age < -0.05 ? "ODOM_FUTURE" : odom_age > 0.2 ? "ODOM_STAMP_STALE" : "ODOM_RECEIVE_STALE";
  }
  else if (!transform_available)
  {
    localization_reason_ = "TF_UNAVAILABLE";
  }
  geometry_msgs::msg::PoseStamped robot;
  if (localization_reason_ != "NONE" || pose.header.frame_id == path_.header.frame_id)
  {
    robot = pose;
  }
  else
  {
    tf_->transform(pose, robot, path_.header.frame_id, tf2::durationFromSec(0.0));
  }
  const double goal_distance = detail::fixedDistance(robot, path_.poses.back());
  const double allowed_tf_age = detail::fixedLocalizationTimeout(last_localized_pose_.has_value(), terminal_, goal_distance, localization_timeout_, tracking_localization_timeout_, terminal_localization_distance_, base_linear_speed_, terminal_capture_margin_);
  if (localization_reason_ == "NONE" && !detail::freshAutonomousTransform(tf_age, allowed_tf_age))
  {
    localization_reason_ = tf_age < -0.05 ? "TF_FUTURE" : "TF_STALE";
  }
  const bool localized = localization_reason_ == "NONE";
  if (localized && tf_age > localization_timeout_)
  {
    localization_reason_ = "TF_DELAY_TOLERATED";
  }
  if (pauseForLocalization(localized, robot, measured, tf_stamp, steady_time))
  {
    stable_terminal_pose_.reset();
    resume_ramp_active_ = false;
    return command;
  }
  geometry_msgs::msg::Pose tolerance;
  geometry_msgs::msg::Twist stopped;
  if (!checker->getTolerances(tolerance, stopped))
  {
    throw nav2_core::PlannerException("Autonomous fixed goal tolerances unavailable");
  }
  const double xy = detail::fixedDistance(robot, path_.poses.back());
  const double yaw = detail::fixedAngle(tf2::getYaw(path_.poses.back().pose.orientation) - tf2::getYaw(robot.pose.orientation));
  const double yaw_tolerance = tf2::getYaw(tolerance.orientation);
  const double position_tolerance = (rotation_only_ && rotation_position_tolerance_ > 0.0) ? std::max(tolerance.position.x, rotation_position_tolerance_) : tolerance.position.x;
  const bool stationary = std::hypot(measured.linear.x, measured.linear.y) <= stopped.linear.x && std::abs(measured.angular.z) <= stopped.angular.z;
  const bool cusp_segment = dynamic_cast<const AutonomousCuspGoalChecker *>(checker) != nullptr;
  const double settle_duration = cusp_segment ? cusp_settle_duration_ : settle_duration_;
  const double brake_stable_duration = cusp_segment ? cusp_brake_stable_duration_ : brake_stable_duration_;
  detail::FixedSegment segments;
  segments.last = path_.poses.size() - 1;
  segments.rotation = rotation_only_;
  cursor_ = detail::advanceFixedCursor(path_, segments, cursor_, robot, std::max(0.10, std::abs(measured.linear.x) * period_ * 3.0 + 0.05));
  if (!terminal_ && tracker_loaded_)
  {
    // 段间交接：到达当前段末捕获半径且实测线速度过零后切换下一段。
    // 下一段是平移则直接翻转方向继续加速；下一段是旋转则停住后原地转到目标朝向。
    // 全程不做停稳计时、不做位置／朝向复核、也不重新启用起步限速。
    // 判据同时看欧氏距离与沿路径剩余弧长：路径点间距大于捕获半径时，最近点可能已经
    // 落在换向点上（弧长剩余为 0）而欧氏距离仍在门限外，只看欧氏距离会永远停住。
    const double cusp_euclid = detail::fixedDistance(robot, legs_[leg_].poses.back());
    double cusp_arc = cusp_euclid;
    if (track_path_.poses.size() >= 2)
    {
      try
      {
        cusp_arc = remainingDistance(nearest_index_, robot);
      }
      catch (const nav2_core::PlannerException &)
      {
        cusp_arc = cusp_euclid;
      }
    }
    const bool next_rotation =
      leg_ + 1 < legs_.size() && leg_kinds_[leg_ + 1] == LegKind::ROTATION;
    // 换向点必须按欧氏位置捕获；弧长最近点可能已到段末，但车仍停在数厘米外。
    const bool cusp_captured = next_rotation ?
      cusp_euclid <= rotation_capture_radius_ :
      cusp_euclid <= reversal_capture_radius_;
    const bool crossing_stopped = std::abs(velocity.linear.x) <= reversal_cross_speed_;
    // 推进到下一段：旋转段转入原地转向，平移段直接装载并继续加速。
    const auto advance_leg = [this, &velocity](const double cusp_distance, const char * cause)
      {
        ++leg_;
        if (leg_kinds_[leg_] == LegKind::ROTATION)
        {
          // 旋转段从零线速度开始，保留起步保护与已锁定的起点策略，供后续平移段直接加速。
          rotation_leg_active_ = true;
          rotation_leg_since_ = -1.0;
          tracker_loaded_ = false;
          status("ROTATING");
        }
        else
        {
          trim_direction_ = leg_directions_[leg_];
          loadTrackPath(legs_[leg_], true);
          status("REVERSING");
        }
        RCLCPP_INFO(node_->get_logger(),
          "Autonomous fixed leg handover: leg=%zu rotation=%d cusp_distance=%.4f v=%.4f cause=%s",
          leg_, leg_kinds_[leg_] == LegKind::ROTATION ? 1 : 0, cusp_distance, velocity.linear.x, cause);
      };
    if (leg_ + 1 < legs_.size() && crossing_stopped && cusp_captured)
    {
      handover_wait_since_ = -1.0;
      advance_leg(cusp_euclid, "captured");
    }
    else if (leg_ + 1 < legs_.size() && crossing_stopped)
    {
      // 已停住但没进捕获半径：计时兜底，避免"不动、不失败"的静默卡死。
      if (handover_wait_since_ < 0.0)
      {
        handover_wait_since_ = time;
      }
      const double waited = time - handover_wait_since_;
      const bool near_cusp = cusp_euclid <= reversal_capture_radius_ + 0.02;
      if (waited >= 1.0 && near_cusp)
      {
        // 已在容差附近停住，说明是路径离散化把车留在门限外，直接交接。
        handover_wait_since_ = -1.0;
        advance_leg(cusp_euclid, "forced_near_cusp");
      }
      else if (waited >= 3.0)
      {
        status("FAILED");
        RCLCPP_ERROR(node_->get_logger(),
          "Autonomous fixed cusp handover stalled: leg=%zu euclid=%.4f arc=%.4f v=%.4f waited=%.1fs",
          leg_, cusp_euclid, cusp_arc, velocity.linear.x, waited);
        throw nav2_core::PlannerException(
                "Autonomous fixed cusp handover stalled: robot is stopped but the cusp is not captured");
      }
      else if (waited >= 0.5)
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
          "Autonomous fixed cusp handover waiting: leg=%zu euclid=%.4f arc=%.4f v=%.4f",
          leg_, cusp_euclid, cusp_arc, velocity.linear.x);
      }
    }
    else
    {
      handover_wait_since_ = -1.0;
    }
    if (tracker_loaded_)
    {
      command = trackCommand(robot, velocity, tolerance, stopped);
      terminal_ = leg_ + 1 == legs_.size() && track_stop_latched_;
    }
  }
  // 独立判断而不是 else-if：交接当拍就能输出旋转指令，不必多等一个控制周期。
  if (!terminal_ && !tracker_loaded_ && rotation_leg_active_)
  {
    // 旋转段：原地转到目标朝向，线速度保持零；到位后直接交接给平移段，不进入停稳计时。
    const double target_yaw = tf2::getYaw(legs_[leg_].poses.back().pose.orientation);
    const double heading_error = detail::fixedAngle(target_yaw - tf2::getYaw(robot.pose.orientation));
    const double cusp_distance = detail::fixedDistance(robot, legs_[leg_].poses.front());
    if (rotation_leg_since_ < 0.0)
    {
      rotation_leg_since_ = time;
      rotation_log_time_ = -1.0;
      rotation_start_yaw_ = tf2::getYaw(robot.pose.orientation);
      rotation_required_ = heading_error;
      // 预算按所需转角和角速度上限推导；固定 8 s 会把 180° 这类大角度旋转直接判死。
      rotation_budget_ = std::max(rotation_timeout_, 2.0 * std::abs(heading_error) / std::max(max_angular_, 0.1) + 3.0);
      RCLCPP_INFO(node_->get_logger(),
        "Autonomous fixed rotation start: leg=%zu required=%.3frad budget=%.1fs capture=%.3fm", leg_,
        heading_error, rotation_budget_, cusp_distance);
    }
    // 已经下达角速度但航向两秒内几乎不动，说明指令没有落到轮上，直接报卡死而不是等超时。
    const double rotated = std::abs(detail::fixedAngle(tf2::getYaw(robot.pose.orientation) - rotation_start_yaw_));
    if (time - rotation_leg_since_ > 2.0 && rotated < 0.05 && std::abs(rotation_required_) > 0.1)
    {
      status("FAILED");
      RCLCPP_ERROR(node_->get_logger(),
        "Autonomous fixed rotation stalled: leg=%zu rotated=%.3frad required=%.3frad w=%.3frad/s",
        leg_, rotated, rotation_required_, measured.angular.z);
      throw nav2_core::PlannerException(
              "Autonomous fixed rotation stalled: angular command issued but the heading never changed");
    }
    const bool heading_ok = std::abs(heading_error) <= rotation_gate_yaw_;
    const bool rate_ok = std::abs(measured.angular.z) <= rotation_gate_rate_;
    const bool position_ok = cusp_distance <= rotation_capture_radius_ + 0.02;
    if (heading_ok && rate_ok && !position_ok)
    {
      // 原地旋转无法修正位置误差，继续转会一直转到超时，直接给出可读原因。
      status("FAILED");
      throw nav2_core::PlannerException(
              "Autonomous fixed rotation cannot finish: position " + std::to_string(cusp_distance) +
              " m exceeds capture radius; heading is already aligned");
    }
    if (time - rotation_leg_since_ > rotation_budget_)
    {
      status("FAILED");
      RCLCPP_ERROR(node_->get_logger(),
        "Autonomous fixed rotation timeout: leg=%zu err=%.3frad w=%.3frad/s capture=%.3fm elapsed=%.1fs budget=%.1fs",
        leg_, heading_error, measured.angular.z, cusp_distance, time - rotation_leg_since_, rotation_budget_);
      throw nav2_core::PlannerException("Autonomous fixed rotation leg exceeded its timeout");
    }
    // 限频记录门限三项，便于区分"角度没到"和"角速度未归零"。
    if (rotation_log_time_ < 0.0 || time - rotation_log_time_ >= 1.0)
    {
      rotation_log_time_ = time;
      RCLCPP_INFO(node_->get_logger(),
        "Autonomous fixed rotation progress: leg=%zu err=%.3frad w=%.3frad/s capture=%.3fm elapsed=%.1fs",
        leg_, heading_error, measured.angular.z, cusp_distance, time - rotation_leg_since_);
    }
    command.twist = geometry_msgs::msg::Twist();
    command.header.frame_id = costmap_->getBaseFrameID();
    command.header.stamp = node_->now();
    // 加速前的航向门限：航向、残余角速度、位置三项同时满足，避免带着角度误差起步。
    const bool aligned = heading_ok && rate_ok && position_ok;
    if (aligned && leg_ + 1 < legs_.size())
    {
      ++leg_;
      rotation_leg_active_ = false;
      trim_direction_ = leg_directions_[leg_];
      loadTrackPath(legs_[leg_], true);
      tracker_loaded_ = true;
      RCLCPP_INFO(node_->get_logger(),
        "Autonomous fixed rotation handover: leg=%zu heading_error=%.4f cusp_distance=%.4f",
        leg_, heading_error, cusp_distance);
      command = trackCommand(robot, velocity, tolerance, stopped);
      terminal_ = leg_ + 1 == legs_.size() && track_stop_latched_;
    }
    else
    {
      command.twist.angular.z = detail::autonomousHeadingCommand(
        heading_error, measured.angular.z, max_angular_, max_accel_, period_, rotation_gate_yaw_ * 0.5);
      status("ROTATING");
    }
  }
  const bool stable_terminal_candidate = terminal_ && !cusp_segment && !rotation_only_ &&
    !trim_.active && !blocked_ && stationary && xy <= position_tolerance &&
    std::abs(yaw) <= yaw_tolerance && tf_age <= localization_timeout_;
  if (!stable_terminal_candidate)
  {
    stable_terminal_pose_.reset();
  }
  else if (!stable_terminal_pose_ || tf_stamp < stable_terminal_tf_stamp_ ||
    detail::fixedDistance(robot, *stable_terminal_pose_) > 0.010 ||
    std::abs(detail::fixedAngle(tf2::getYaw(robot.pose.orientation) -
    tf2::getYaw(stable_terminal_pose_->pose.orientation))) > 0.04)
  {
    stable_terminal_pose_ = robot;
    stable_terminal_since_ = steady_time;
    stable_terminal_tf_stamp_ = tf_stamp;
  }
  if (terminal_)
  {
    command.twist = geometry_msgs::msg::Twist();
    if (stable_terminal_pose_)
    {
      if (steady_time - stable_terminal_since_ >= 1.0 && tf_stamp > stable_terminal_tf_stamp_)
      {
        terminal_review_.phase = detail::FixedReviewPhase::READY;
      }
      else
      {
        terminal_review_.reset();
      }
    }
    else if (trim_.active)
    {
      if (xy > position_tolerance + terminal_capture_margin_ || !trimPoseAllowed(robot.pose.position.x, robot.pose.position.y) || !detail::fixedTrimWithinBudget(trim_, trim_limits_, steady_time))
      {
        status("FAILED");
        throw nav2_core::PlannerException("Autonomous fixed trim capture, corridor, distance or time budget exceeded");
      }
      if (trim_paused_ && !blocked_ && detail::autonomousSettled(stationary, steady_time, brake_stable_duration, trim_resume_since_))
      {
        trim_paused_ = false;
      }
      if (!blocked_ && !trim_paused_)
      {
        command.twist = trimCommand(robot, measured, position_tolerance);
      }
    }
    else
    {
      detail::reviewFixedTerminal(terminal_review_, xy, yaw, stationary, time, position_tolerance, yaw_tolerance, brake_stable_duration, settle_duration, terminal_review_timeout_, terminal_capture_margin_);
      if (terminal_review_.phase == detail::FixedReviewPhase::WAIT_POSITION && !rotation_only_ && !blocked_)
      {
        if (!trim_confirm_stamp_)
        {
          trim_confirm_stamp_ = tf_stamp;
        }
        // 至少两个不同源时间戳，且持续超差 0.2 s，才允许新微调；短暂回圈仍按原规则验收。
        if (terminal_review_.position_since && time - *terminal_review_.position_since >= trim_confirm_duration_ && tf_stamp > *trim_confirm_stamp_)
        {
          if (!trimPoseAllowed(robot.pose.position.x, robot.pose.position.y))
          {
            status("FAILED");
            throw nav2_core::PlannerException("Autonomous fixed trim rejected: pose outside original segment or corridor");
          }
          if (!detail::beginFixedTrim(trim_, trim_limits_, steady_time))
          {
            status("FAILED");
            throw nav2_core::PlannerException("Autonomous fixed trim rejected: attempt, distance or time budget unavailable");
          }
          terminal_review_.reset();
          trim_paused_ = false;
          trim_resume_since_.reset();
          command.twist = trimCommand(robot, measured, position_tolerance);
        }
      }
      else
      {
        trim_confirm_stamp_.reset();
      }
    }
    const auto phase = terminal_review_.phase;
    logTerminalReview(robot, measured, xy, yaw, position_tolerance, stationary, tf_stamp, tf_age, odom_age, receive_age);
    if (terminal_review_.failed())
    {
      status("FAILED");
      throw nav2_core::PlannerException(std::string("Autonomous fixed terminal review failed: ") + detail::fixedReviewPhaseName(phase));
    }
    if (phase == detail::FixedReviewPhase::ALIGN_GOAL)
    {
      command.twist.angular.z = detail::autonomousHeadingCommand(yaw, measured.angular.z, max_angular_, max_accel_, period_, yaw_tolerance * 0.5);
    }
    ready_ = phase == detail::FixedReviewPhase::READY;
    status(detail::fixedReviewPhaseName(phase));
  }
  command.twist = limitResumeCommand(command.twist, steady_time);
  // obstacle_check_enabled=false 时不基于局部 Costmap 的零速停车
  if (obstacle_check_enabled_ && !trajectoryFree(pose, measured, command.twist))
  {
    ready_ = false;
    stable_terminal_pose_.reset();
    terminal_review_.reset();
    trim_paused_ = trim_.active;
    trim_confirm_stamp_.reset();
    trim_resume_since_.reset();
    clear_.reset();
    if (!blocked_)
    {
      blocked_ = time;
    }
    if (time - *blocked_ > obstacle_timeout_)
    {
      status("FAILED");
      throw nav2_core::PlannerException("Autonomous fixed obstacle wait expired");
    }
    command.twist = geometry_msgs::msg::Twist();
    status("WAIT_OBSTACLE");
  }
  else if (blocked_)
  {
    ready_ = false;
    stable_terminal_pose_.reset();
    terminal_review_.reset();
    trim_paused_ = trim_.active;
    trim_confirm_stamp_.reset();
    trim_resume_since_.reset();
    command.twist = geometry_msgs::msg::Twist();
    if (detail::autonomousSettled(true, time, 0.5, clear_))
    {
      blocked_.reset();
      clear_.reset();
    }
    status("WAIT_OBSTACLE");
  }
  else if (!terminal_ && !rotation_leg_active_)
  {
    status("TRACKING");
  }
  if (resume_ramp_active_)
  {
    // 障碍等待产生的零输出也进入恢复历史，不能积累未实际下发的加速量。
    resume_command_ = command.twist;
  }
  return command;
}

// ===== 跟踪核心：仅服务本插件，与 fixed_path 模式的 FixedPathController 无共享实现 =====

// 装载一段跟踪路径。preserve_start 为真时是换向后的续段：保留起步保护与已锁定的起点策略，
// 直接进入路径跟踪，不再原地对准，也不重新启用起步限速。
void AutonomousFixedPathController::loadTrackPath(const nav_msgs::msg::Path & path, const bool preserve_start)
{
  if (path.poses.size() < 2 || path.header.frame_id.empty())
  {
    throw nav2_core::PlannerException("Fixed path requires a frame and at least two poses");
  }
  std::size_t tangent_index = 1;
  while (tangent_index < path.poses.size() && detail::fixedDistance(path.poses.front(), path.poses[tangent_index]) <= 1e-6)
  {
    ++tangent_index;
  }
  if (tangent_index >= path.poses.size())
  {
    throw nav2_core::PlannerException("Fixed path has no valid tangent");
  }
  std::size_t goal_tangent_index = path.poses.size() - 2;
  while (goal_tangent_index > 0 && detail::fixedDistance(path.poses[goal_tangent_index], path.poses.back()) <= 1e-6)
  {
    --goal_tangent_index;
  }
  if (detail::fixedDistance(path.poses[goal_tangent_index], path.poses.back()) <= 1e-6)
  {
    throw nav2_core::PlannerException("Fixed path has no valid goal tangent");
  }
  const double start_motion_yaw = std::atan2(
    path.poses[tangent_index].pose.position.y - path.poses.front().pose.position.y,
    path.poses[tangent_index].pose.position.x - path.poses.front().pose.position.x);
  const double goal_tangent_x = path.poses.back().pose.position.x - path.poses[goal_tangent_index].pose.position.x;
  const double goal_tangent_y = path.poses.back().pose.position.y - path.poses[goal_tangent_index].pose.position.y;
  const double goal_tangent_length = std::hypot(goal_tangent_x, goal_tangent_y);
  const double goal_path_yaw = std::atan2(goal_tangent_y, goal_tangent_x);
  const double direction_cosine = std::cos(detail::fixedAngle(tf2::getYaw(path.poses.front().pose.orientation) - start_motion_yaw));
  if (!std::isfinite(direction_cosine) || std::abs(direction_cosine) < 0.5)
  {
    throw nav2_core::PlannerException("Fixed path orientation does not encode a clear direction");
  }
  track_path_ = path;
  start_path_points_.clear();
  start_path_points_.reserve(path.poses.size());
  for (const auto & path_pose : path.poses)
  {
    start_path_points_.emplace_back(path_pose.pose.position.x, path_pose.pose.position.y);
  }
  if (!preserve_start)
  {
    start_speed_guard_.reset();
    start_speed_prebraking_ = true;
  }
  nearest_index_ = 0;
  start_release_speed_limit_ = 0.0;
  start_release_acceleration_ = 0.0;
  curvature_speed_limit_initialized_ = false;
  curvature_speed_target_initialized_ = false;
  goal_tangent_index_ = goal_tangent_index;
  direction_sign_ = direction_cosine > 0.0 ? 1 : -1;
  start_path_yaw_ = detail::fixedAngle(tf2::getYaw(path.poses.front().pose.orientation) + (direction_sign_ < 0 ? M_PI : 0.0));
  goal_path_yaw_ = goal_path_yaw;
  terminal_tangent_x_ = goal_tangent_x / goal_tangent_length;
  terminal_tangent_y_ = goal_tangent_y / goal_tangent_length;
  stable_cycles_ = 0;
  goal_braking_active_ = false;
  track_stop_latched_ = false;
  track_position_accurate_ = false;
  terminal_tracking_yaw_error_ = 0.0;
  if (preserve_start)
  {
    // 续段：换向点两侧车头朝向相同，不需要重新对准，也不重新启用起步限速。
    start_speed_prebraking_ = false;
    start_strategy_evaluated_ = true;
    direct_start_tracking_ = true;
    phase_ = Phase::TRACK_PATH;
  }
  else
  {
    start_strategy_evaluated_ = false;
    direct_start_tracking_ = false;
    phase_ = Phase::ALIGN_START;
  }
  LOG_INFO("固定路径跟踪段已装载，frame={}，路径点数={}，方向={}，起点切线={:.6f}rad，终点切线={:.6f}rad，续段={}", track_path_.header.frame_id, track_path_.poses.size(), direction_sign_ > 0 ? "forward" : "backward", start_path_yaw_, goal_path_yaw_, preserve_start ? 1 : 0);
}

// 按当前跟踪段生成速度命令。robot 已变换到路径坐标系，容差由调用方读取。
// 换向链路的前一段是穿越段：段末是换向点而非终点，不锁停，用换向减速度降到捕获半径。
geometry_msgs::msg::TwistStamped AutonomousFixedPathController::trackCommand(
  const geometry_msgs::msg::PoseStamped & robot, const geometry_msgs::msg::Twist & measured,
  const geometry_msgs::msg::Pose & pose_tolerance, const geometry_msgs::msg::Twist & velocity_tolerance)
{
  if (track_path_.poses.size() < 2)
  {
    throw nav2_core::PlannerException("Fixed path controller has no valid plan");
  }
  // 每段按最终点跟踪：直接行驶到终点容差内停车。
  const double goal_xy_tolerance = pose_tolerance.position.x;
  const double linear_stopped_velocity = velocity_tolerance.linear.x;
  const double angular_stopped_velocity = velocity_tolerance.angular.z;
  if (goal_stop_entry_tolerance_ > goal_xy_tolerance)
  {
    throw nav2_core::PlannerException("Autonomous fixed stop entry tolerance exceeds goal tolerance");
  }
  const double stop_tolerance = goal_stop_entry_tolerance_ > 0.0 ? goal_stop_entry_tolerance_ : goal_xy_tolerance;
  if (!std::isfinite(goal_xy_tolerance) || !std::isfinite(linear_stopped_velocity) ||
    !std::isfinite(angular_stopped_velocity) || goal_xy_tolerance <= 0.0 ||
    linear_stopped_velocity < 0.0 || angular_stopped_velocity < 0.0)
  {
    throw nav2_core::PlannerException("Autonomous fixed requires valid position and stopped-velocity tolerances");
  }
  if (!std::isfinite(stop_tolerance) || stop_tolerance <= 0.0 ||
    !std::isfinite(goal_linear_deceleration_) || goal_linear_deceleration_ <= 0.0)
  {
    throw nav2_core::PlannerException("Autonomous fixed stop tolerance or deceleration is invalid");
  }
  const double start_distance = detail::fixedDistance(robot, track_path_.poses.front());
  // 移动中接收新路径时先平滑减速，不把减速和原地转向计入保护距离。
  if (start_speed_prebraking_)
  {
    if (detail::requiresStartPrebraking(measured.linear.x, std::min(start_offset_speed_limit_, speed_limit_)))
    {
      return zeroCommand();
    }
    start_speed_prebraking_ = false;
  }
  if (phase_ == Phase::ALIGN_START)
  {
    if (start_distance > start_position_tolerance_)
    {
      throw nav2_core::PlannerException("Robot is outside fixed path start position tolerance");
    }
    const double vehicle_motion_yaw = detail::fixedAngle(tf2::getYaw(robot.pose.orientation) + (direction_sign_ < 0 ? M_PI : 0.0));
    const double yaw_error = detail::fixedAngle(start_path_yaw_ - vehicle_motion_yaw);
    const double start_delta_x = robot.pose.position.x - track_path_.poses.front().pose.position.x;
    const double start_delta_y = robot.pose.position.y - track_path_.poses.front().pose.position.y;
    const double lateral_error = std::abs(-std::sin(start_path_yaw_) * start_delta_x + std::cos(start_path_yaw_) * start_delta_y);
    if (!start_strategy_evaluated_)
    {
      direct_start_tracking_ = lateral_error <= direct_tracking_lateral_tolerance_;
      start_strategy_evaluated_ = true;
      if (start_speed_guard_.evaluateStart())
      {
        LOG_INFO("固定路径起步限速已进入：横向偏差={:.3f}m，航向误差={:.3f}rad，纵向上限={:.3f}m/s，保护距离={:.3f}m", lateral_error, yaw_error, start_offset_speed_limit_, start_speed_limit_distance_);
      }
      LOG_INFO("固定路径起点策略已锁定，方向={}，起点距离={:.3f}m，横向误差={:.3f}m，运动方向航向误差={:.3f}rad，策略={}", direction_sign_ > 0 ? "forward" : "backward", start_distance, lateral_error, yaw_error, direct_start_tracking_ ? "direct_tracking" : "strict_alignment");
    }
    if (direct_start_tracking_)
    {
      if (std::abs(yaw_error) <= direct_tracking_max_yaw_error_)
      {
        phase_ = Phase::TRACK_PATH;
        stable_cycles_ = 0;
      }
      else
      {
        return rotateCommand(yaw_error, direct_tracking_max_yaw_error_, rotate_to_heading_angular_vel_, tracking_max_angular_accel_, rotate_to_heading_kp_, measured);
      }
    }
    else
    {
      if (std::abs(yaw_error) <= initial_yaw_tolerance_)
      {
        ++stable_cycles_;
      }
      else
      {
        stable_cycles_ = 0;
      }
      if (stable_cycles_ >= alignment_stable_cycles_)
      {
        phase_ = Phase::TRACK_PATH;
        stable_cycles_ = 0;
      }
      else
      {
        return rotateCommand(yaw_error, 0.0, rotate_to_heading_angular_vel_, tracking_max_angular_accel_, rotate_to_heading_kp_, measured);
      }
    }
  }
  const double goal_distance = detail::fixedDistance(robot, track_path_.poses.back());
  const double vehicle_motion_yaw = detail::fixedAngle(tf2::getYaw(robot.pose.orientation) + (direction_sign_ < 0 ? M_PI : 0.0));
  const double goal_yaw_error = detail::fixedAngle(goal_path_yaw_ - vehicle_motion_yaw);
  nearest_index_ = findNearestIndex(robot);
  if (start_speed_guard_.active())
  {
    double local_lateral_error = 0.0;
    double local_heading_error = 0.0;
    double start_progress = 0.0;
    if (detail::calculateStartRecoveryErrors(start_path_points_, nearest_index_, robot.pose.position.x, robot.pose.position.y, tf2::getYaw(robot.pose.orientation), direction_sign_, local_lateral_error, local_heading_error, &start_progress))
    {
      start_speed_guard_.observe(local_lateral_error, local_heading_error, direct_tracking_lateral_tolerance_, start_speed_release_yaw_tolerance_, start_speed_release_stable_cycles_, start_progress, start_speed_limit_distance_);
    }
    else
    {
      start_speed_guard_.resetStability();
    }
  }
  const double speed_ceiling = std::min(base_linear_speed_, speed_limit_);
  const double active_ceiling = start_speed_guard_.active() ?
    std::min(start_offset_speed_limit_, speed_ceiling) : speed_ceiling;
  if (start_release_speed_limit_ > active_ceiling)
  {
    start_release_speed_limit_ = active_ceiling;
    start_release_acceleration_ = 0.0;
  }
  else if (start_release_speed_limit_ < active_ceiling)
  {
    const double jerk = std::max(start_release_jerk_, 1e-3);
    const double max_acceleration = std::max(resume_linear_acceleration_, 0.0);
    const double remaining = active_ceiling - start_release_speed_limit_;
    const double stopping_gain =
      0.5 * start_release_acceleration_ * start_release_acceleration_ / jerk;
    if (remaining <= stopping_gain)
    {
      start_release_acceleration_ = std::max(0.0, start_release_acceleration_ - jerk * period_);
    }
    else
    {
      start_release_acceleration_ = std::min(max_acceleration, start_release_acceleration_ + jerk * period_);
    }
    start_release_speed_limit_ = std::min(
      active_ceiling, start_release_speed_limit_ + start_release_acceleration_ * period_);
    if (start_release_speed_limit_ >= active_ceiling)
    {
      start_release_speed_limit_ = active_ceiling;
      start_release_acceleration_ = 0.0;
    }
  }
  else
  {
    start_release_acceleration_ = 0.0;
  }
  const double effective_linear_limit = start_release_speed_limit_;
  const auto & goal_position = track_path_.poses.back().pose.position;
  const double goal_delta_x = robot.pose.position.x - goal_position.x;
  const double goal_delta_y = robot.pose.position.y - goal_position.y;
  const double terminal_projection = goal_delta_x * terminal_tangent_x_ + goal_delta_y * terminal_tangent_y_;
  const bool goal_plane_crossed = nearest_index_ >= goal_tangent_index_ && terminal_projection >= 0.0;
  const double remaining = remainingDistance(nearest_index_, robot);
  // 最近点可能已跳到段末，remaining=0 但车还在终点外；此时用实际目标距离补足。
  // 一旦越过终点切平面，制动距离立即归零，绝不继续倒退。
  double braking_distance = remaining;
  if (goal_plane_crossed)
  {
    braking_distance = 0.0;
  }
  else if (remaining <= stop_tolerance)
  {
    braking_distance = goal_distance;
  }
  const double effective_remaining = std::max(braking_distance - stop_tolerance, 0.0);
  if (goal_plane_crossed && track_stop_latched_)
  {
    return zeroCommand();
  }
  // 制动幅值始终按任务方向计算，倒车符号在最终输出附加。
  const double current_linear_velocity = std::max(0.0, static_cast<double>(direction_sign_) * measured.linear.x);
  const double stopping_distance = current_linear_velocity * current_linear_velocity / (2.0 * goal_linear_deceleration_);
  const double expected_linear_velocity = terminal_convergence_enabled_ ? std::abs(measured.linear.x) : std::max(0.0, effective_linear_limit);
  const double dynamic_terminal_lookahead_distance = std::clamp(
    goal_terminal_lookahead_dist_ + goal_terminal_lookahead_speed_gain_ * (expected_linear_velocity - goal_terminal_lookahead_reference_speed_),
    goal_terminal_lookahead_min_dist_, goal_terminal_lookahead_max_dist_);
  const auto terminal_position = detail::terminalPosition(goal_distance, goal_xy_tolerance, goal_stop_entry_tolerance_, goal_plane_crossed, track_stop_latched_, track_position_accurate_);
  if (!track_stop_latched_ && terminal_position.stopped)
  {
    track_stop_latched_ = true;
    track_position_accurate_ = terminal_position.accurate;
    terminal_tracking_yaw_error_ = goal_yaw_error;
    phase_ = Phase::STOPPED;
    LOG_INFO("固定路径终点停车已锁存，位置误差={:.4f}m，终点纵向投影={:.4f}m，锁存跟踪航向误差={:.3f}rad（{:.2f}deg）", goal_distance, terminal_projection, terminal_tracking_yaw_error_, terminal_tracking_yaw_error_ * 180.0 / M_PI);
  }
  else if (track_stop_latched_ && (goal_stop_entry_tolerance_ > 0.0 || terminal_convergence_enabled_))
  {
    track_position_accurate_ = terminal_convergence_enabled_ ? goal_distance <= goal_xy_tolerance : terminal_position.accurate;
  }
  else if (track_stop_latched_ && !track_position_accurate_ && goal_distance <= goal_xy_tolerance)
  {
    track_position_accurate_ = true;
  }
  if (track_stop_latched_)
  {
    return zeroCommand();
  }
  const double nominal_lookahead_distance = std::clamp(std::max(lookahead_dist_, std::abs(measured.linear.x) * lookahead_time_), min_lookahead_dist_, max_lookahead_dist_);
  // 接近终点时收缩到末端动态前视。
  const double normal_lookahead_distance = std::min(nominal_lookahead_distance, std::max(dynamic_terminal_lookahead_distance, goal_distance));
  const double lookahead_distance = terminal_convergence_enabled_ ?
    detail::terminalLookahead(normal_lookahead_distance, dynamic_terminal_lookahead_distance, goal_distance) : normal_lookahead_distance;
  auto carrot = selectCarrot(nearest_index_, lookahead_distance);
  carrot.header.frame_id = track_path_.header.frame_id;
  carrot.header.stamp = robot.header.stamp;
  geometry_msgs::msg::PoseStamped local_carrot;
  if (!transformPose(costmap_->getBaseFrameID(), carrot, local_carrot))
  {
    throw nav2_core::PlannerException("Unable to transform fixed path lookahead point into robot frame");
  }
  const double carrot_distance_squared = local_carrot.pose.position.x * local_carrot.pose.position.x + local_carrot.pose.position.y * local_carrot.pose.position.y;
  const double curvature = carrot_distance_squared > 1e-6 ? 2.0 * local_carrot.pose.position.y / carrot_distance_squared : 0.0;
  // 向前按固定弧长（0.5m）对相邻路径点三点曲率做弧长加权平均，不随实测速度变化，避免速度↔前瞻窗口反馈振荡。
  double preview_curvature = 0.0;
  if (track_path_.poses.size() >= 3)
  {
    constexpr double preview_distance = 0.5;
    double preview_arc = 0.0;
    double weighted_curvature = 0.0;
    double curvature_weight = 0.0;
    for (std::size_t index = std::min(nearest_index_, track_path_.poses.size() - 3);
      index + 2 < track_path_.poses.size() && preview_arc < preview_distance; ++index)
    {
      const auto & a = track_path_.poses[index].pose.position;
      const auto & b = track_path_.poses[index + 1].pose.position;
      const auto & c = track_path_.poses[index + 2].pose.position;
      const double abx = b.x - a.x;
      const double aby = b.y - a.y;
      const double bcx = c.x - b.x;
      const double bcy = c.y - b.y;
      const double ab = std::hypot(abx, aby);
      const double bc = std::hypot(bcx, bcy);
      if (ab <= 1e-6 || bc <= 1e-6)
      {
        continue;
      }
      const double turn = std::abs(std::atan2(abx * bcy - aby * bcx, abx * bcx + aby * bcy));
      const double weight = std::min(ab, preview_distance - preview_arc);
      weighted_curvature += (turn / (0.5 * (ab + bc))) * weight;
      curvature_weight += weight;
      preview_arc += ab;
    }
    preview_curvature = curvature_weight > 1e-6 ? weighted_curvature / curvature_weight : 0.0;
  }
  const double speed_curvature = std::max(std::abs(curvature), preview_curvature);
  double curvature_speed_target = speed_ceiling;
  if (speed_curvature > 1e-6)
  {
    curvature_speed_target = std::min(curvature_speed_target, tracking_angular_vel_limit_ / speed_curvature);
    curvature_speed_target = std::min(curvature_speed_target, std::sqrt(0.1 / speed_curvature));
  }
  constexpr double target_filter_tau = 0.12;
  const double target_filter_alpha = 1.0 - std::exp(-std::max(period_, 1e-4) / target_filter_tau);
  if (!curvature_speed_target_initialized_)
  {
    curvature_speed_target_filtered_ = curvature_speed_target;
    curvature_speed_target_initialized_ = true;
  }
  else
  {
    curvature_speed_target_filtered_ += target_filter_alpha * (curvature_speed_target - curvature_speed_target_filtered_);
  }
  const double target = curvature_speed_target_filtered_;
  constexpr double curvature_speed_deadband = 0.02;
  if (!curvature_speed_limit_initialized_)
  {
    curvature_speed_limit_ = target;
    curvature_speed_limit_initialized_ = true;
  }
  else if (target < curvature_speed_limit_ - curvature_speed_deadband)
  {
    constexpr double curvature_speed_deceleration = 0.3;
    curvature_speed_limit_ = std::max(
      target, curvature_speed_limit_ - curvature_speed_deceleration * period_);
  }
  else if (target > curvature_speed_limit_ + curvature_speed_deadband)
  {
    constexpr double curvature_speed_acceleration = 0.2;
    curvature_speed_limit_ = std::min(
      target, curvature_speed_limit_ + curvature_speed_acceleration * period_);
  }
  double linear_magnitude = std::min(effective_linear_limit, curvature_speed_limit_);
  const double effective_braking_margin = detail::brakingMargin(dynamic_goal_braking_margin_enabled_, false, measured.linear.x, goal_braking_min_distance_margin_, goal_braking_distance_margin_, goal_braking_margin_transition_speed_);
  const double braking_reaction_distance = current_linear_velocity * goal_braking_reaction_time_ + effective_braking_margin;
  const double braking_activation_distance = std::max(approach_velocity_scaling_dist_, stopping_distance + braking_reaction_distance);
  if (!goal_braking_active_ && effective_remaining <= braking_activation_distance)
  {
    goal_braking_active_ = true;
    LOG_INFO("固定路径进入终点平滑制动，剩余距离={:.4f}m，当前速度={:.4f}m/s，制动距离={:.4f}m，目标减速度={:.3f}m/s^2", remaining, current_linear_velocity, stopping_distance, goal_linear_deceleration_);
  }
  if (goal_braking_active_)
  {
    const double braking_distance_remaining = std::max(effective_remaining - braking_reaction_distance, 0.0);
    double braking_target = std::min(linear_magnitude, std::sqrt(2.0 * goal_linear_deceleration_ * braking_distance_remaining));
    // 尚未进入位置容差时保留微量接近速度。
    if (goal_distance > stop_tolerance)
    {
      braking_target = std::min(linear_magnitude, std::max(braking_target, goal_final_approach_velocity_));
    }
    linear_magnitude = braking_target;
  }
  geometry_msgs::msg::TwistStamped command;
  command.header.frame_id = costmap_->getBaseFrameID();
  command.header.stamp = node_->now();
  command.twist.linear.x = static_cast<double>(direction_sign_) * linear_magnitude;
  command.twist.angular.z = std::clamp(command.twist.linear.x * curvature, -tracking_angular_vel_limit_, tracking_angular_vel_limit_);
  return command;
}

bool AutonomousFixedPathController::transformPose(const std::string & frame, const geometry_msgs::msg::PoseStamped & input, geometry_msgs::msg::PoseStamped & output) const
{
  if (input.header.frame_id == frame)
  {
    output = input;
    return true;
  }
  try
  {
    tf_->transform(input, output, frame, tf2::durationFromSec(transform_tolerance_));
    output.header.frame_id = frame;
    return true;
  }
  catch (const tf2::TransformException & error)
  {
    RCLCPP_ERROR(node_->get_logger(), "Fixed path transform failed: %s", error.what());
    return false;
  }
}

std::size_t AutonomousFixedPathController::findNearestIndex(const geometry_msgs::msg::PoseStamped & robot_pose)
{
  std::size_t best_index = nearest_index_;
  double best_distance = std::numeric_limits<double>::max();
  double searched_arc = 0.0;
  // 仅向前搜索，防止定位抖动让最近点索引回退并重复跟踪已通过路径。
  for (std::size_t index = nearest_index_; index < track_path_.poses.size(); ++index)
  {
    if (index > nearest_index_ && nearest_search_window_ > 0.0)
    {
      searched_arc += detail::fixedDistance(track_path_.poses[index - 1], track_path_.poses[index]);
      if (searched_arc > nearest_search_window_)
      {
        break;
      }
    }
    const double distance = detail::fixedDistance(robot_pose, track_path_.poses[index]);
    if (distance < best_distance)
    {
      best_distance = distance;
      best_index = index;
    }
  }
  return best_index;
}

double AutonomousFixedPathController::remainingDistance(const std::size_t start_index, const geometry_msgs::msg::PoseStamped & robot_pose) const
{
  const double distance = detail::projectedRemainingDistance(start_path_points_, start_index, robot_pose.pose.position.x, robot_pose.pose.position.y);
  if (!std::isfinite(distance))
  {
    throw nav2_core::PlannerException("Unable to project robot pose onto fixed path");
  }
  return distance;
}

geometry_msgs::msg::PoseStamped AutonomousFixedPathController::selectCarrot(const std::size_t start_index, const double lookahead_distance) const
{
  double accumulated = 0.0;
  for (std::size_t index = start_index + 1; index < track_path_.poses.size(); ++index)
  {
    accumulated += detail::fixedDistance(track_path_.poses[index - 1], track_path_.poses[index]);
    if (accumulated >= lookahead_distance)
    {
      return track_path_.poses[index];
    }
  }
  // 路径末段不足前视距离时沿终点切线延长 carrot，避免终点前视塌缩。
  auto carrot = track_path_.poses.back();
  const double extension_distance = std::max(lookahead_distance - accumulated, 0.0);
  carrot.pose.position.x += terminal_tangent_x_ * extension_distance;
  carrot.pose.position.y += terminal_tangent_y_ * extension_distance;
  return carrot;
}

geometry_msgs::msg::TwistStamped AutonomousFixedPathController::zeroCommand() const
{
  geometry_msgs::msg::TwistStamped command;
  command.header.frame_id = costmap_->getBaseFrameID();
  command.header.stamp = node_->now();
  return command;
}

geometry_msgs::msg::TwistStamped AutonomousFixedPathController::rotateCommand(
  const double yaw_error, const double yaw_tolerance, const double max_angular_velocity,
  const double max_angular_accel, const double angular_kp, const geometry_msgs::msg::Twist & velocity) const
{
  auto command = zeroCommand();
  const double remaining_error = std::abs(yaw_error) - yaw_tolerance;
  if (remaining_error <= 0.0)
  {
    return command;
  }
  const double direction = yaw_error > 0.0 ? 1.0 : -1.0;
  const double proportional_velocity = angular_kp * remaining_error;
  const double stopping_velocity = std::sqrt(2.0 * max_angular_accel * remaining_error);
  const double target_velocity = direction * std::min({max_angular_velocity, proportional_velocity, stopping_velocity});
  command.twist.angular.z = std::clamp(target_velocity, velocity.angular.z - max_angular_accel * control_duration_, velocity.angular.z + max_angular_accel * control_duration_);
  return command;
}

const char * AutonomousFixedPathController::phaseName(const Phase phase)
{
  switch (phase)
  {
    case Phase::ALIGN_START:
      return "ALIGN_START";
    case Phase::TRACK_PATH:
      return "TRACK_PATH";
    case Phase::STOPPED:
      return "STOPPED";
  }
  return "UNKNOWN";
}

}
PLUGINLIB_EXPORT_CLASS(nav2_regulated_modules::AutonomousFixedPathController, nav2_core::Controller)
PLUGINLIB_EXPORT_CLASS(nav2_regulated_modules::AutonomousCuspGoalChecker, nav2_core::GoalChecker)
