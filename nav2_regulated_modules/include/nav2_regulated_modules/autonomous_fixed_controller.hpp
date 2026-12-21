// 声明半自主冻结路径控制器。跟踪核心（起步对准、前视曲率、终点制动、最近点搜索）已内联，
// 与 fixed_path 模式的 FixedPathController 完全独立，不再通过组合复用该控制器。
#ifndef NAV2_REGULATED_MODULES__AUTONOMOUS_FIXED_CONTROLLER_HPP_
#define NAV2_REGULATED_MODULES__AUTONOMOUS_FIXED_CONTROLLER_HPP_

#include <chrono>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/terminal_aware_controller.hpp"
#include "nav2_regulated_modules/detail/autonomous_fixed_localization.hpp"
#include "nav2_regulated_modules/detail/autonomous_fixed_path.hpp"
#include "nav2_regulated_modules/detail/autonomous_fixed_terminal_review.hpp"
#include "nav2_regulated_modules/detail/autonomous_fixed_terminal_trim.hpp"
#include "nav2_regulated_modules/detail/fixed_path_start_speed_guard.hpp"
#include "nav2_controller/plugins/stopped_goal_checker.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "byd_custom_msgs/msg/motion_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"

namespace nav2_regulated_modules
{
// 中间段标记类型：行为继承 StoppedGoalChecker，仅用于控制器区分中间段与终段。
class AutonomousCuspGoalChecker : public nav2_controller::StoppedGoalChecker
{
};

// 半自主冻结路径控制器：内联跟踪核心，处理分段、换向链路、旋转、定位质量、障碍等待及终点复核。
class AutonomousFixedPathController : public nav2_core::Controller, public nav2_core::TerminalAwareController
{
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name, std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override;
  void activate() override;
  void deactivate() override;
  void cleanup() override;
  void setPlan(const nav_msgs::msg::Path & path) override;
  void setSpeedLimit(const double & speed, const bool & percentage) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity, nav2_core::GoalChecker * checker) override;
  bool isTerminalStopLatched() override;
  bool isTerminalPositionAccurate() override;
  double getTerminalStableDuration() const override
  {
    // 本包装独立连续验收，禁用服务器 2 秒后宽松成功的分支。
    return 0.0;
  }

private:
  // 跟踪阶段：起点对准、路径跟踪、已锁停。与包装器的 ready_ 是不同语义。
  enum class Phase
  {
    ALIGN_START,
    TRACK_PATH,
    STOPPED
  };

  // 发布带执行标识的控制阶段状态，供协调器区分当前段心跳与迟到消息。
  void status(const std::string & phase);
  // 将定位失效转换为受控暂停，连续有效样本满足恢复条件后继续本段，持续异常交由超时处理。
  bool pauseForLocalization(bool valid, const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & measured, double stamp, double steady_time);
  // 对定位恢复后的指令逐周期限幅，避免暂停前后速度不连续。
  geometry_msgs::msg::Twist limitResumeCommand(const geometry_msgs::msg::Twist & command, double steady_time);
  // 记录终点位置、航向、停稳及定位和反馈时间信息，便于逐项复核末端状态。
  void logTerminalReview(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & measured, double xy, double yaw, double xy_tolerance, bool stationary, double tf_stamp, double tf_age, double odom_age, double receive_age);
  // 按预测运动检查车体足迹和扫掠区域，覆盖当前命令与制动相关的运动范围。
  bool trajectoryFree(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & measured, const geometry_msgs::msg::Twist & command);
  // 检查末端微调候选位置的几何与成本地图条件。
  bool trimPoseAllowed(double x, double y) const;
  // 在末端微调阶段生成受限平移或转向命令，结合误差与反馈速度决定动作。
  geometry_msgs::msg::Twist trimCommand(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & measured, double xy_tolerance);
  // 装载一段跟踪路径；preserve_start 为真时保留起步保护与追赶状态，供换向后直接加速。
  void loadTrackPath(const nav_msgs::msg::Path & path, bool preserve_start);
  // 按当前跟踪路径生成速度命令；robot 已变换到路径坐标系，容差由调用方读取。
  geometry_msgs::msg::TwistStamped trackCommand(
    const geometry_msgs::msg::PoseStamped & robot, const geometry_msgs::msg::Twist & measured,
    const geometry_msgs::msg::Pose & pose_tolerance, const geometry_msgs::msg::Twist & velocity_tolerance);
  // 同坐标系直接复制，否则通过 TF 在 transform_tolerance 内转换；失败返回 false。
  bool transformPose(const std::string & frame, const geometry_msgs::msg::PoseStamped & input, geometry_msgs::msg::PoseStamped & output) const;
  // 只在当前最近点及其之后搜索最近离散点，避免进度倒退。
  std::size_t findNearestIndex(const geometry_msgs::msg::PoseStamped & robot_pose);
  // 从最近点相邻有效线段的投影进度计算剩余弧长，单位 m。
  double remainingDistance(std::size_t start_index, const geometry_msgs::msg::PoseStamped & robot_pose) const;
  // 沿跟踪路径累计弧长取前视点；不足时沿末段切线外推，仅服务曲率计算。
  geometry_msgs::msg::PoseStamped selectCarrot(std::size_t start_index, double lookahead_distance) const;
  // 生成带底盘坐标系和当前时钟时间戳的零 TwistStamped，不发送消息。
  geometry_msgs::msg::TwistStamped zeroCommand() const;
  // 将剩余角误差受比例项、角速度上限和角减速度包络约束，纵向速度保持零。
  geometry_msgs::msg::TwistStamped rotateCommand(double yaw_error, double yaw_tolerance, double max_angular_velocity, double max_angular_accel, double angular_kp, const geometry_msgs::msg::Twist & velocity) const;
  // 阶段枚举转稳定字符串，仅用于日志。
  static const char * phaseName(Phase phase);

  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  std::unique_ptr<nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>> collision_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::SubscriptionBase::SharedPtr odom_sub_;
  nav_msgs::msg::Odometry odom_;
  std::chrono::steady_clock::time_point odom_received_;
  bool has_odom_ = false;
  std::mutex mutex_;
  nav_msgs::msg::Path path_;
  std::size_t cursor_ = 0;
  bool rotation_only_ = false;
  bool ready_ = false;
  bool tracker_loaded_ = false;
  bool terminal_ = false;
  detail::FixedTerminalReview terminal_review_;
  detail::FixedTrimState trim_;
  detail::FixedTrimLimits trim_limits_;
  int trim_direction_ = 0;
  bool trim_paused_ = false;
  std::optional<double> trim_confirm_stamp_;
  std::optional<geometry_msgs::msg::PoseStamped> stable_terminal_pose_;
  double stable_terminal_since_ = 0.0;
  double stable_terminal_tf_stamp_ = 0.0;
  std::optional<double> trim_resume_since_;
  double trim_confirm_duration_ = 0.2;
  double trim_speed_limit_ = 0.02;
  // 段类型：平移段按跟踪核心执行；旋转段原地转到目标朝向后直接交接给下一段。
  enum class LegKind
  {
    TRANSLATION,
    ROTATION
  };
  // 一次派发内的连续段序列：单段、反方向平移对、[平移][旋转][平移]、[旋转][平移]。
  // 段边界处的交接只做"捕获半径 + 速度/航向门限"判定，不进入终点复核，也不重启起步限速。
  std::vector<nav_msgs::msg::Path> legs_;
  std::vector<LegKind> leg_kinds_;
  std::vector<int> leg_directions_;
  std::size_t leg_ = 0;
  double reversal_capture_radius_ = 0.03;
  double reversal_cross_speed_ = 0.03;
  // 静止但未进入捕获半径时的兜底计时，避免停住却既不交接也不失败。
  double handover_wait_since_ = -1.0;
  // 旋转段：原地转向的加速度门限与超时。到位判据为航向、角速度、位置三项同时满足。
  bool rotation_leg_active_ = false;
  double rotation_leg_since_ = -1.0;
  double rotation_budget_ = 0.0;
  double rotation_log_time_ = -1.0;
  double rotation_start_yaw_ = 0.0;
  double rotation_required_ = 0.0;
  double rotation_gate_yaw_ = 0.0349065850398866;
  double rotation_gate_rate_ = 0.05;
  double rotation_timeout_ = 8.0;
  // 旋转段捕获半径：路径离散化会让车停在换向点前几厘米，允许该位置在旋转后由下一段平移修正。
  double rotation_capture_radius_ = 0.10;
  // 跟踪核心状态：只描述当前跟踪路径，与包装器的段/复核状态分开维护。
  nav_msgs::msg::Path track_path_;
  std::vector<detail::StartPathPoint> start_path_points_;
  detail::FixedPathStartSpeedGuard start_speed_guard_;
  Phase phase_ = Phase::ALIGN_START;
  std::size_t nearest_index_ = 0;
  std::size_t goal_tangent_index_ = 0;
  int direction_sign_ = 1;
  int stable_cycles_ = 0;
  bool start_strategy_evaluated_ = false;
  bool direct_start_tracking_ = false;
  bool goal_braking_active_ = false;
  bool track_stop_latched_ = false;
  bool track_position_accurate_ = false;
  bool start_speed_prebraking_ = false;
  double start_path_yaw_ = 0.0;
  double goal_path_yaw_ = 0.0;
  double terminal_tangent_x_ = 0.0;
  double terminal_tangent_y_ = 0.0;
  double terminal_tracking_yaw_error_ = 0.0;
  double nearest_search_window_ = 0.5;
  // 跟踪参数，参数名统一加 tracker. 前缀，与现有 launch 的 tracker 字典保持一致。
  double base_linear_speed_ = 0.5;
  double speed_limit_ = 0.5;
  double lookahead_dist_ = 0.45;
  double min_lookahead_dist_ = 0.25;
  double max_lookahead_dist_ = 0.75;
  double lookahead_time_ = 1.5;
  double start_position_tolerance_ = 1.20;
  double direct_tracking_lateral_tolerance_ = 0.20;
  double start_offset_speed_limit_ = 0.30;
  double start_release_speed_limit_ = 0.0;
  double start_release_acceleration_ = 0.0;
  double start_release_jerk_ = 1.0;
  double start_speed_limit_distance_ = 0.50;
  double start_speed_release_yaw_tolerance_ = 0.3490658503988659;
  int start_speed_release_stable_cycles_ = 10;
  double direct_tracking_max_yaw_error_ = 0.2617993877991494;
  double initial_yaw_tolerance_ = 0.05235987755982989;
  double rotate_to_heading_angular_vel_ = 0.4;
  double tracking_angular_vel_limit_ = 0.4;
  double tracking_max_angular_accel_ = 0.8;
  double rotate_to_heading_kp_ = 1.5;
  double min_approach_linear_velocity_ = 0.005;
  double approach_velocity_scaling_dist_ = 0.8;
  double goal_linear_deceleration_ = 0.25;
  double goal_final_approach_velocity_ = 0.01;
  double goal_stop_entry_tolerance_ = 0.0;
  bool terminal_convergence_enabled_ = false;
  double goal_braking_reaction_time_ = 0.1;
  double goal_braking_distance_margin_ = 0.1;
  bool dynamic_goal_braking_margin_enabled_ = false;
  double goal_braking_min_distance_margin_ = 0.03;
  double goal_braking_margin_transition_speed_ = 0.3;
  double goal_terminal_lookahead_dist_ = 0.2;
  double goal_terminal_lookahead_reference_speed_ = 0.75;
  double goal_terminal_lookahead_speed_gain_ = 0.1;
  double goal_terminal_lookahead_min_dist_ = 0.15;
  double goal_terminal_lookahead_max_dist_ = 0.25;
  int alignment_stable_cycles_ = 1;
  double transform_tolerance_ = 0.2;
  double control_duration_ = 0.01;
  // 包装器参数：定位、终点复核、微调、旋转与换向计时。
  double period_ = 0.01;
  double settle_duration_ = 0.5;
  double brake_stable_duration_ = 0.2;
  double cusp_settle_duration_ = 0.25;
  double cusp_brake_stable_duration_ = 0.15;
  double terminal_review_timeout_ = 2.0;
  double terminal_capture_margin_ = 0.02;
  double max_angular_ = 0.4;
  double max_accel_ = 0.8;
  double obstacle_timeout_ = 60.0;
  bool obstacle_check_enabled_ = true;
  double localization_timeout_ = 0.3;
  double tracking_localization_timeout_ = 0.6;
  double terminal_localization_distance_ = 0.5;
  double short_pause_timeout_ = 0.5;
  double resume_stable_duration_ = 0.15;
  double resume_distance_ = 0.2;
  double resume_linear_acceleration_ = 0.5;
  bool localization_hard_wait_ = false;
  std::string localization_hard_reason_;
  detail::FixedLocalizationPauseTiming localization_pause_;
  std::optional<double> localization_fresh_since_;
  double localization_first_fresh_stamp_ = 0.0;
  double localization_latest_stamp_ = 0.0;
  unsigned int localization_fresh_frames_ = 0;
  std::optional<geometry_msgs::msg::PoseStamped> last_localized_pose_;
  double last_localized_time_ = 0.0;
  double last_localized_stamp_ = 0.0;
  bool resume_ramp_active_ = false;
  geometry_msgs::msg::Twist resume_command_;
  double resume_command_time_ = 0.0;
  std::string localization_reason_ = "NONE";
  std::string last_status_reason_;
  int64_t diagnostic_tf_stamp_ = 0;
  double diagnostic_tf_age_ = 1e9;
  double diagnostic_odom_age_ = 1e9;
  double diagnostic_receive_age_ = 1e9;
  double diagnostic_pause_duration_ = 0.0;
  double collision_log_time_ = -1.0;
  double health_log_time_ = -1.0;
  std::string collision_reason_;
  double last_status_time_ = -1.0;
  std::string last_phase_;
  std::string terminal_log_phase_;
  double terminal_log_time_ = -1.0;
  // 旋转段的位置验收半径；节点回退为 0，统一 Lattice 配置传入 0.05 米。
  double rotation_position_tolerance_ = 0.0;
  double rotation_distance_ = 0.008;
  double curvature_speed_limit_ = 0.0;
  bool curvature_speed_limit_initialized_ = false;
  double curvature_speed_target_filtered_ = 0.0;
  bool curvature_speed_target_initialized_ = false;
  std::optional<double> blocked_;
  std::optional<double> clear_;
};
}
#endif  // NAV2_REGULATED_MODULES__AUTONOMOUS_FIXED_CONTROLLER_HPP_
