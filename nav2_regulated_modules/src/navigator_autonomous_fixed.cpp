// 管理单次 Lattice 路径的冻结、分段跟踪、定位与障碍暂停、恢复以及终点验收。原路径指纹和游标用于约束恢复。
#include "nav2_regulated_modules/regulated_navigator.hpp"
#include "nav2_regulated_modules/navigation_utils.hpp"
#include "nav2_regulated_modules/detail/autonomous_navigation.hpp"
#include <regex>

namespace nav2_regulated_modules
{
// 要求源时间年龄在 −0.05～0.2 秒内，平面线速度≤0.01 m/s、角速度≤0.05 rad/s，且反馈速度均为有限值。
bool RegulatedNavigator::fixedVelocityStopped()
{
  std::lock_guard<std::mutex> lock(velocity_mutex_);
  if (!has_velocity_odometry_)
  {
    return false;
  }
  const double age = (now() - rclcpp::Time(latest_velocity_odometry_.header.stamp)).seconds();
  const auto & velocity = latest_velocity_odometry_.twist.twist;
  return age >= -0.05 && age <= 0.2 && std::isfinite(velocity.linear.x) && std::isfinite(velocity.linear.y) && std::isfinite(velocity.angular.z) && std::hypot(velocity.linear.x, velocity.linear.y) <= 0.01 && std::abs(velocity.angular.z) <= 0.05;
}

// 进入 WAIT_START 并初始化单次规划任务的等待状态，准备定位、旧任务终态和停稳条件。
void RegulatedNavigator::beginFixedAutonomy()
{
  frozen_phase_ = "WAIT_START";
  frozen_wait_since_ = now().seconds();
  frozen_stable_since_.reset();
  frozen_localization_wait_ = false;
  frozen_soft_pause_since_.reset();
  frozen_localization_reason_.clear();
  task_.requested_speed = get_parameter("autonomous_fixed_max_speed").as_double();
  stopRobot();
  LOG_INFO("自主固定路径任务等待定位、旧执行终态与连续停稳，generation={}", task_.generation);
}

// 验证规划坐标系及请求目标误差，保存原路径、分段和指纹，随后等待首段执行条件。
void RegulatedNavigator::freezeAutonomousPath(const nav_msgs::msg::Path & path)
{
  try
  {
    if (!frozen_path_.poses.empty() || path.header.frame_id != global_frame_)
    {
      throw std::invalid_argument("Frozen path already exists or has an unexpected frame");
    }
    // 分段判据必须与控制器一致：状态格路径基元拼接点常残留不足半格的位移，
    // 其方向由两端点相减得到，不可用于行驶方向判定，需按半格归为旋转段。
    const auto segments = detail::splitFixedPath(path, get_parameter("autonomous_fixed_rotation_distance").as_double());
    const double endpoint_budget = std::min(0.003, 0.3 * get_parameter("autonomous_fixed_xy_tolerance").as_double());
    if (detail::fixedDistance(path.poses.back(), task_.goal) > endpoint_budget || std::abs(detail::fixedAngle(tf2::getYaw(path.poses.back().pose.orientation) - tf2::getYaw(task_.goal.pose.orientation))) > get_parameter("autonomous_fixed_yaw_tolerance").as_double())
    {
      throw std::invalid_argument("Hybrid path endpoint exceeds the original goal error budget");
    }
    frozen_path_ = path;
    frozen_segments_ = segments;
    // 派发分组：只把“相邻且方向相反的一对平移段”合并成一次 FollowPath，
    // 使换向在控制器内部连续完成；旋转段与终点前独立段仍各自派发。
    frozen_groups_.clear();
    for (std::size_t index = 0; index < segments.size();)
    {
      detail::FixedSegment group;
      group.first = index;
      group.last = index;
      if (index + 1 < segments.size() && !segments[index].rotation && !segments[index + 1].rotation &&
        segments[index].direction * segments[index + 1].direction < 0)
      {
        group.last = index + 1;
      }
      // 旋转段与相邻平移段并入同一次派发：段末捕获半径处停住，原地转向后直接加速，
      // 中间不再经过停稳验收与起步限速重启。控制器一次最多接受四段、一个旋转段。
      if (group.last + 1 < segments.size() && segments[group.last].rotation && !segments[group.last + 1].rotation)
      {
        group.last += 1;
      }
      else if (group.last + 2 < segments.size() && segments[group.last + 1].rotation &&
        !segments[group.last + 2].rotation)
      {
        group.last += 2;
      }
      frozen_groups_.push_back(group);
      index = group.last + 1;
    }
    frozen_group_ = 0;
    frozen_segment_ = frozen_groups_.front().last;
    frozen_cursor_ = frozen_segments_[frozen_groups_.front().first].first;
    frozen_fingerprint_ = detail::fixedPathFingerprint(path);
    task_.total_path_length = 0.0;
    for (std::size_t i = 1; i < path.poses.size(); ++i)
    {
      task_.total_path_length += detail::fixedDistance(path.poses[i - 1], path.poses[i]);
    }
    frozen_path_pub_->publish(frozen_path_);
    publishPathBoundaries(frozen_path_);
    LOG_INFO("自主全局路径已冻结，generation={}，规划请求=1，fingerprint={}，点数={}，分段={}", task_.generation, frozen_fingerprint_, path.poses.size(), segments.size());
    frozen_phase_ = "WAIT_RESUME";
    frozen_wait_since_ = now().seconds();
    frozen_stable_since_.reset();
    task_.state = NavigationState::CONTROLLING;
  }
  catch (const std::exception & error)
  {
    failTask(error.what());
  }
}

// 按单调游标截取当前原始路径段，检查偏离距离及旧跟踪终态，再发送带新执行标识的 FollowPath。
void RegulatedNavigator::followFrozenSegment(const bool resume)
{
  if (frozen_segments_.empty() || frozen_groups_.empty() || frozen_group_ >= frozen_groups_.size() ||
    frozen_segment_ >= frozen_segments_.size() || detail::fixedPathFingerprint(frozen_path_) != frozen_fingerprint_)
  {
    failTask("冻结路径或执行段无效");
    return;
  }
  geometry_msgs::msg::PoseStamped pose;
  if (!lookupCurrentPose(pose) || !fixedVelocityStopped() || frozen_outstanding_follows_ != 0)
  {
    return;
  }
  // 派发区间跨越换向对：从分组首段起点到末段终点，由控制器内部一次完成倒车／前进切换。
  detail::FixedSegment span;
  span.first = frozen_segments_[frozen_groups_[frozen_group_].first].first;
  span.last = frozen_segments_[frozen_groups_[frozen_group_].last].last;
  span.direction = frozen_segments_[frozen_groups_[frozen_group_].first].direction;
  span.rotation = frozen_segments_[frozen_groups_[frozen_group_].first].rotation;
  const auto cursor = detail::advanceFixedCursor(frozen_path_, span, frozen_cursor_, pose);
  if (detail::fixedDistance(pose, frozen_path_.poses[cursor]) > get_parameter("autonomous_fixed_resume_distance").as_double())
  {
    failTask("车辆偏离原固定路径，禁止生成恢复连接线");
    return;
  }
  frozen_cursor_ = cursor;
  // 保留游标前一个原始采样点，使极短剩余段仍有真实切线，不添加新坐标。
  frozen_dispatch_first_ = resume && cursor > span.first ? cursor - 1 : span.first;
  if (!span.rotation && frozen_dispatch_first_ >= span.last)
  {
    frozen_dispatch_first_ = span.last - 1;
  }
  nav_msgs::msg::Path subpath;
  subpath.header = frozen_path_.header;
  frozen_execution_id_ = std::max(now().nanoseconds(), frozen_last_dispatch_id_ + 1);
  frozen_last_dispatch_id_ = frozen_execution_id_;
  subpath.header.stamp = rclcpp::Time(frozen_execution_id_, get_clock()->get_clock_type());
  subpath.poses.assign(frozen_path_.poses.begin() + frozen_dispatch_first_, frozen_path_.poses.begin() + span.last + 1);
  frozen_phase_ = "DISPATCHING";
  frozen_soft_pause_since_.reset();
  frozen_localization_reason_.clear();
  frozen_follow_inflight_ = true;
  frozen_status_since_ = now().seconds();
  task_.last_progress_time = now();
  task_.last_progress_pose = pose;
  sendFollowPath(subpath);
}

// 在当前段完成后复核段末位姿与停稳条件，决定切入下一段或完成上层单点 Action。
void RegulatedNavigator::finishFrozenSegment()
{
  geometry_msgs::msg::PoseStamped pose;
  const auto & group = frozen_groups_.at(frozen_group_);
  const auto & segment = frozen_segments_.at(group.last);
  const bool final = frozen_group_ + 1 == frozen_groups_.size();
  const auto & target = final ? task_.goal : frozen_path_.poses[segment.last];
  // 中间段复核容差可配置：状态格模式下终点旋转会引起厘米级滑移，需与 cusp goal checker 对齐。
  // 旋转段没有位移可供收敛，与控制器一样改用独立的位置验收半径。
  const double cusp_xy = get_parameter("autonomous_fixed_cusp_xy_tolerance").as_double();
  const double rotation_xy = get_parameter("autonomous_fixed_rotation_position_tolerance").as_double();
  const double xy = final ? get_parameter("autonomous_fixed_xy_tolerance").as_double()
                          : (segment.rotation && rotation_xy > 0.0 ? std::max(cusp_xy, rotation_xy) : cusp_xy);
  const double yaw = final ? get_parameter("autonomous_fixed_yaw_tolerance").as_double() : 0.08726646259971647;
  if (!lookupCurrentPose(pose) || !fixedVelocityStopped() || detail::fixedDistance(pose, target) > xy ||
    std::abs(detail::fixedAngle(tf2::getYaw(pose.pose.orientation) - tf2::getYaw(target.pose.orientation))) > yaw)
  {
    failTask("固定子路径返回成功，但目标位姿或新鲜停稳复核未通过");
    return;
  }
  frozen_follow_inflight_ = false;
  stopRobot();
  if (final)
  {
    LOG_INFO("自主冻结路径严格验收通过，generation={}，规划请求=1，fingerprint={}", task_.generation, frozen_fingerprint_);
    succeedTask();
    return;
  }
  ++frozen_group_;
  frozen_segment_ = frozen_groups_[frozen_group_].last;
  frozen_cursor_ = frozen_segments_[frozen_groups_[frozen_group_].first].first;
  frozen_phase_ = "WAIT_RESUME";
  frozen_wait_since_ = now().seconds();
  frozen_stable_since_.reset();
}

// 解析控制器的执行状态心跳，用任务执行标识过滤旧状态，更新定位暂停和障碍等待依据。
void RegulatedNavigator::onFixedExecutionStatus(const std_msgs::msg::String::SharedPtr message)
{
  if (task_.type == TaskType::NONE || !frozen_follow_inflight_)
  {
    return;
  }
  // 状态协议仅解析固定的整数／枚举字段；不将字符串内容执行为配置或命令。
  static const std::regex format(R"status(\{"execution_id":([0-9]+),"point_index":([0-9]+),"phase":"([A-Z_]+)"(?:,"reason":"([A-Z_]+)","tf_stamp_ns":[0-9]+,"tf_age":-?[0-9]+\.[0-9]+,"odom_age":-?[0-9]+\.[0-9]+,"receive_age":-?[0-9]+\.[0-9]+,"pause_duration":[0-9]+\.[0-9]+)?\})status");
  std::smatch match;
  if (!std::regex_match(message->data, match, format))
  {
    return;
  }
  try
  {
    if (std::stoll(match[1].str()) != frozen_execution_id_)
    {
      return;
    }
    const std::size_t index = frozen_dispatch_first_ + static_cast<std::size_t>(std::stoull(match[2].str()));
    if (index > frozen_segments_.at(frozen_segment_).last)
    {
      return;
    }
    frozen_cursor_ = std::max(frozen_cursor_, index);
    frozen_phase_ = match[3].str();
    frozen_status_since_ = now().seconds();
    const std::string reason = match[4].matched ? match[4].str() : "UNSPECIFIED";
    if ((frozen_phase_ == "PAUSED_LOCALIZATION" || frozen_phase_ == "WAIT_LOCALIZATION") && reason != frozen_localization_reason_)
    {
      LOG_INFO("自主冻结路径定位门控：execution={}，phase={}，reason={}", frozen_execution_id_, frozen_phase_, reason);
    }
    frozen_localization_reason_ = reason;
    if (frozen_phase_ == "FAILED")
    {
      failTask("固定路径控制包装报告不可恢复故障");
    }
  }
  catch (const std::exception &)
  {
    // 非法或迟到状态不改变任务。
  }
}

// 驱动首次规划、原路径执行和暂停恢复，监控状态心跳、定位质量、障碍等待及无进展超时。
void RegulatedNavigator::monitorFixedAutonomy()
{
  const double time = now().seconds();
  if (planning_active_ && (now() - task_.last_replan_time).seconds() > server_timeout_)
  {
    failTask("唯一一次全局规划请求超时");
    return;
  }
  geometry_msgs::msg::PoseStamped pose;
  const bool localized = lookupCurrentPose(pose);
  const bool controller_lost = frozen_phase_ == "WAIT_LOCALIZATION";
  const bool controller_paused = frozen_phase_ == "PAUSED_LOCALIZATION";
  if (frozen_follow_inflight_ && (time < frozen_status_since_ || time - frozen_status_since_ > 2.0))
  {
    failTask("固定路径执行状态超时");
    return;
  }
  // 行走中的暂停只认当前执行状态，导航器的另一份 TF 缓存不再重复门控速度。
  if (controller_paused && frozen_follow_inflight_ && !frozen_localization_wait_)
  {
    const auto steady_now = std::chrono::steady_clock::now();
    if (!frozen_soft_pause_since_)
    {
      frozen_soft_pause_since_ = steady_now;
      LOG_INFO("自主冻结路径短时暂停，保留 FollowPath，execution={}，navigator_tf_valid={}", frozen_execution_id_, localized);
    }
    const double paused = std::chrono::duration<double>(steady_now - *frozen_soft_pause_since_).count();
    if (paused > localization_recovery_timeout_)
    {
      failTask("原 Action 定位或速度反馈暂停超过恢复上限");
    }
    frozen_inhibited_since_.reset();
    task_.last_progress_time = now();
    return;
  }
  if (controller_lost)
  {
    frozen_soft_pause_since_.reset();
    if (!frozen_localization_wait_)
    {
      frozen_wait_since_ = time;
      frozen_localization_wait_ = true;
      if (frozen_follow_inflight_)
      {
        ++follow_sequence_;
        if (active_follow_goal_)
        {
          followClient()->async_cancel_goal(active_follow_goal_);
          active_follow_goal_.reset();
        }
        frozen_follow_inflight_ = false;
      }
      frozen_phase_ = "WAIT_RESUME";
    }
    frozen_stable_since_.reset();
    stopRobot();
    if (time - frozen_wait_since_ > localization_recovery_timeout_)
    {
      failTask("定位或速度反馈恢复超时；保留原路径且不重规划");
    }
    return;
  }
  if (frozen_soft_pause_since_)
  {
    LOG_INFO("自主冻结路径短时暂停恢复，沿原 Action 继续，execution={}", frozen_execution_id_);
    frozen_soft_pause_since_.reset();
    task_.last_progress_time = now();
  }
  if (frozen_phase_ == "WAIT_START" || frozen_phase_ == "WAIT_RESUME")
  {
    stopRobot();
    if (time - frozen_wait_since_ > localization_recovery_timeout_)
    {
      failTask("等待新鲜定位、停稳或旧执行结束超时");
      return;
    }
    if (!executionReady(true))
    {
      return;
    }
    const double stable_duration =
      frozen_group_ > 0 ? cusp_resume_stable_duration_ : localization_stable_duration_;
    if (!detail::autonomousSettled(localized && fixedVelocityStopped() && frozen_outstanding_follows_ == 0, time, stable_duration, frozen_stable_since_))
    {
      return;
    }
    frozen_localization_wait_ = false;
    if (!frozen_plan_requested_)
    {
      try
      {
        if (task_.goal.header.frame_id != global_frame_)
        {
          task_.goal = tf_buffer_->transform(task_.goal, global_frame_, tf2::durationFromSec(0.0));
        }
      }
      catch (const tf2::TransformException & error)
      {
        failTask(error.what());
        return;
      }
      frozen_phase_ = "PLANNING";
      startPlanning();
    }
    else if (!planning_active_ && !frozen_path_.poses.empty())
    {
      followFrozenSegment(true);
    }
    return;
  }
  if (planning_active_ || !frozen_follow_inflight_)
  {
    return;
  }
  bool output_inhibited = false;
  {
    std::lock_guard<std::mutex> lock(velocity_mutex_);
    // 当前 Humble Collision Monitor 不发布状态消息；观察最终零输出与仍有跟踪需求的差异。
    output_inhibited = has_controller_velocity_ && has_smoothed_velocity_ && (std::abs(latest_controller_velocity_.linear.x) > 0.02 || std::abs(latest_controller_velocity_.angular.z) > 0.05) && std::abs(latest_smoothed_velocity_.linear.x) < 1e-6 && std::abs(latest_smoothed_velocity_.angular.z) < 1e-6;
  }
  output_inhibited = output_inhibited && fixedVelocityStopped();
  if (!output_inhibited)
  {
    frozen_inhibited_since_.reset();
  }
  else if (!frozen_inhibited_since_)
  {
    frozen_inhibited_since_ = time;
  }
  const bool output_wait = frozen_inhibited_since_ && time - *frozen_inhibited_since_ >= 0.5;
  const bool obstacle = (collision_state_enabled_ && collision_state_.snapshot().stopped()) || frozen_phase_ == "WAIT_OBSTACLE" || output_wait;
  if (obstacle)
  {
    if (frozen_obstacle_since_ < 0.0)
    {
      frozen_obstacle_since_ = time;
      LOG_INFO("自主冻结路径停车等待：phase={}，下游输出抑制={}，路径标识={}", frozen_phase_, output_wait, frozen_fingerprint_);
    }
    task_.last_progress_time = now();
    if (time - frozen_obstacle_since_ > get_parameter("autonomous_fixed_obstacle_timeout").as_double())
    {
      failTask("原路径障碍持续阻挡超过等待上限");
      return;
    }
  }
  else
  {
    frozen_obstacle_since_ = -1.0;
    if (!localized)
    {
      // 沿途宽限期间只暂缓导航器几何进度；包装仍检查反馈、TF 上限和碰撞。
      task_.last_progress_time = now();
      return;
    }
    const double moved = detail::fixedDistance(pose, task_.last_progress_pose);
    const double rotated = std::abs(detail::fixedAngle(tf2::getYaw(pose.pose.orientation) - tf2::getYaw(task_.last_progress_pose.pose.orientation)));
    if (moved >= 0.01 || rotated >= 0.05)
    {
      task_.last_progress_pose = pose;
      task_.last_progress_time = now();
    }
    else if ((now() - task_.last_progress_time).seconds() > control_module_.progressTimeout())
    {
      failTask("原路径跟踪无进展；禁止清图重规划");
      return;
    }
  }
  task_.distance_remaining = 0.0;
  for (std::size_t i = frozen_cursor_ + 1; i < frozen_path_.poses.size(); ++i)
  {
    task_.distance_remaining += detail::fixedDistance(frozen_path_.poses[i - 1], frozen_path_.poses[i]);
  }
  if (localized)
  {
    task_.distance_remaining = std::max(task_.distance_remaining, detail::fixedDistance(pose, task_.goal));
  }
}
}
