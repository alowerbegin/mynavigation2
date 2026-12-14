// 将 NavigationService 的直线或三次贝塞尔分段采样为路径，校验几何并排队交接，随后在固定路径通道执行。

#include "nav2_regulated_modules/regulated_navigator.hpp"
#include "nav2_regulated_modules/detail/path_sample.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <limits>
#include <optional>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"
#include "visualization_msgs/msg/marker.hpp"

namespace nav2_regulated_modules
{

// 快照按需查询，不调用准入函数或修改定位历史；年龄与速度均为观测值。
void RegulatedNavigator::logFixedPathContext(const std::string & stage, const std::string & reason)
{
  const auto time = std::chrono::steady_clock::now();
  const auto feedback = motion_state_subscriber_ ? motion_state_subscriber_->latestState() : MotionStateSnapshot();
  const double feedback_age = feedback.valid ? std::chrono::duration<double>(time - feedback.receive_time).count() : -1.0;
  LOG_INFO("固定路径诊断：stage={}，reason={}，active={}，current_generation={}，task_id={}，task_type={}，state={}，pending_fixed={}，pending_pose={}，cancel_requested={}，outstanding_plan={}，outstanding_fixed_follow={}，outstanding_lattice_follow={}，feedback_valid={}，feedback_age_s={:.3f}，feedback_v={:.6f}m/s，feedback_w={:.6f}rad/s，feedback_after_handover={}", stage, reason, active_, task_.generation, task_.task_id, static_cast<int>(task_.type), static_cast<int>(task_.state), static_cast<bool>(pending_fixed_), static_cast<bool>(pending_pose_), cancel_requested_, outstanding_plans_, fixed_path_outstanding_follows_, frozen_outstanding_follows_, feedback.valid, feedback_age, feedback.linear_velocity, feedback.angular_velocity, feedback.valid && feedback.receive_time > stopping_since_);
  LOG_INFO("固定路径底盘准入：stage={}，{}", stage, chassis_control_subscriber_ ? chassis_control_subscriber_->navigationAdmissionSummary(stopping_since_) : "底盘订阅器不存在");
  LOG_INFO("固定路径执行通道：stage={}，follow_action={}，follow_ready={}，execution_nodes={}", stage, get_parameter("follow_path_action").as_string(), follow_client_ && follow_client_->action_server_is_ready(), fixed_execution_.size());
  for (const auto & node : fixed_execution_)
  {
    const double response_age = node.last_response == std::chrono::steady_clock::time_point() ? -1.0 : std::chrono::duration<double>(time - node.last_response).count();
    LOG_INFO("固定路径生命周期：stage={}，service={}，service_ready={}，active={}，last_response_age_s={:.3f}，request_pending={}，required_age_s<=1.000", stage, node.client->get_service_name(), node.client->service_is_ready(), node.last_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, response_age, node.request.has_value());
  }
  if (!tf_buffer_)
  {
    LOG_WARN("固定路径 TF：stage={}，{} -> {}，TF 缓存不存在", stage, global_frame_, robot_base_frame_);
    return;
  }
  try
  {
    const auto transform = tf_buffer_->lookupTransform(global_frame_, robot_base_frame_, tf2::TimePointZero);
    const double age = (now() - rclcpp::Time(transform.header.stamp, get_clock()->get_clock_type())).seconds();
    const double x = transform.transform.translation.x;
    const double y = transform.transform.translation.y;
    const double yaw = tf2::getYaw(transform.transform.rotation);
    const bool has_active_fixed = task_.type == TaskType::NAVIGATION_SERVICE;
    const double goal_error = has_active_fixed ? std::hypot(x - task_.goal.pose.position.x, y - task_.goal.pose.position.y) : -1.0;
    LOG_INFO("固定路径 TF：stage={}，{} -> {}，pose=({:.6f},{:.6f},yaw={:.6f})，source_age_s={:.3f}，active_goal_xy_error_m={:.6f}，此误差仅基于当前定位", stage, global_frame_, robot_base_frame_, x, y, yaw, age, goal_error);
  }
  catch (const tf2::TransformException & error)
  {
    LOG_WARN("固定路径 TF：stage={}，{} -> {} 查询失败，detail={}", stage, global_frame_, robot_base_frame_, error.what());
  }
}

void RegulatedNavigator::logFixedPathResult(const std::shared_ptr<NavigationServiceHandle> & goal, const std::string & status, const std::string & reason)
{
  if (!goal)
  {
    return;
  }
  const bool started = goal == active_navigation_service_goal_;
  const bool succeeded = status == "SUCCEEDED";
  const double elapsed = started ? (now() - task_.start_time).seconds() : -1.0;
  const auto uuid = rclcpp_action::to_string(goal->get_goal_id());
  LOG_INFO("固定路径 Action 终态：uuid={}，task_id={}，status={}，finish={}，started={}，execution_generation={}，current_generation={}，elapsed_s={:.3f}，reason={}", uuid, goal->get_goal()->task_id, status, succeeded, started, started ? task_.generation : 0, task_.generation, elapsed, reason);
  if (started)
  {
    LOG_INFO("固定路径终态详情：uuid={}，direction={}，segments={}，path_points={}，total_length_m={:.6f}，remaining_m={:.6f}，progress={:.6f}，speed_limit_mps={:.6f}，recoveries={}，follow_sequence={}", uuid, task_.motion_direction, goal->get_goal()->navi_segment.size(), task_.active_path.poses.size(), task_.total_path_length, task_.distance_remaining, task_.progress, task_.requested_speed, task_.recovery_count, follow_sequence_);
  }
  logFixedPathContext("RESULT_" + status, reason);
}

// 检查有限坐标、非重合端点、相邻连接与段类型，再为直线／贝塞尔生成统一采样。
// 路径位于 global_frame，输出 z=0；按整条方向编码车头姿态，不在这里进行全程碰撞可行性验证。
std::optional<nav_msgs::msg::Path> RegulatedNavigator::prepareFixedPath(const std::vector<byd_custom_msgs::msg::NaviSegment> & segments, std::string * reason)
{
  const auto invalid = [reason](const std::string & message) -> std::optional<nav_msgs::msg::Path>
  {
    if (reason)
    {
      *reason = message;
    }
    LOG_ERROR("固定路径生成失败：reason={}", message);
    return std::nullopt;
  };
  if (segments.empty())
  {
    return invalid("EMPTY_SEGMENTS：至少需要一个有效分段");
  }

  nav_msgs::msg::Path output;
  output.header.frame_id = global_frame_;
  output.header.stamp = now();
  // 所有连接检查使用同一个 1 mm 距离阈值；路径 z 虽要求有限，最终按二维导航置零。
  constexpr double distance_tolerance = 1e-3;
  const auto valid_point = [](const geometry_msgs::msg::Point & point)
  {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
  };
  const auto make_pose = [&output](const geometry_msgs::msg::Point & point)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = output.header;
    pose.pose.position.x = point.x;
    pose.pose.position.y = point.y;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;
    return pose;
  };
  for (std::size_t index = 0; index < segments.size(); ++index)
  {
    const auto & input = segments[index];
    if (!valid_point(input.node1) || !valid_point(input.node2) || !valid_point(input.control_pos1) || !valid_point(input.control_pos2))
    {
      return invalid("NONFINITE_COORDINATES：第 " + std::to_string(index) + " 段包含 NaN／Inf 坐标");
    }
    const double endpoint_delta_x = input.node2.x - input.node1.x;
    const double endpoint_delta_y = input.node2.y - input.node1.y;
    if (endpoint_delta_x * endpoint_delta_x + endpoint_delta_y * endpoint_delta_y <= distance_tolerance * distance_tolerance)
    {
      return invalid("COINCIDENT_ENDPOINTS：第 " + std::to_string(index) + " 段起终点距离不大于 0.001m");
    }
    if (index > 0)
    {
      const double join_delta_x = input.node1.x - segments[index - 1].node2.x;
      const double join_delta_y = input.node1.y - segments[index - 1].node2.y;
      if (join_delta_x * join_delta_x + join_delta_y * join_delta_y > distance_tolerance * distance_tolerance)
      {
        return invalid("DISCONNECTED_SEGMENTS：第 " + std::to_string(index) + " 段起点与前段终点距离超过 0.001m");
      }
    }
    nav_msgs::msg::Path four_points;
    four_points.header = output.header;
    if (input.segment_type == byd_custom_msgs::msg::NaviSegment::SEGMENT_TYPR_LINE)
    {
      nav_msgs::msg::Path line;
      line.header = output.header;
      line.poses.push_back(make_pose(input.node1));
      line.poses.push_back(make_pose(input.node2));
      liner2to4point(line, four_points);
    }
    else if (input.segment_type == byd_custom_msgs::msg::NaviSegment::SEGMENT_TYPR_BEZIER)
    {
      four_points.poses.push_back(make_pose(input.node1));
      four_points.poses.push_back(make_pose(input.control_pos1));
      four_points.poses.push_back(make_pose(input.control_pos2));
      four_points.poses.push_back(make_pose(input.node2));
    }
    else
    {
      return invalid("UNSUPPORTED_SEGMENT_TYPE：第 " + std::to_string(index) + " 段类型=" + std::to_string(input.segment_type) + "，仅支持直线 1／贝塞尔 2");
    }
    nav_msgs::msg::Path bezier_points;
    generateBezierUniformPoints(four_points, fixed_path_step_, bezier_points);
    if (bezier_points.poses.empty())
    {
      return invalid("INTERPOLATION_FAILED：第 " + std::to_string(index) + " 段未生成路径点");
    }
    if (!output.poses.empty())
    {
      output.poses.pop_back();
    }
    output.poses.insert(output.poses.end(), std::make_move_iterator(bezier_points.poses.begin()), std::make_move_iterator(bezier_points.poses.end()));
  }
  if (output.poses.size() < 2)
  {
    return invalid("INSUFFICIENT_POINTS：生成的路径点不足两个");
  }
  // 同向约束先由 Goal 校验保证；每个点写的是车体朝向，而不是直接把速度设成负值。
  const bool backward = segments.front().motion_direction == byd_custom_msgs::msg::NaviSegment::MOTION_DIRECTION_BACKWARD;
  for (std::size_t index = 0; index < output.poses.size(); ++index)
  {
    const std::size_t previous_index = index == 0 ? 0 : index - 1;
    const std::size_t next_index = index + 1 < output.poses.size() ? index + 1 : index;
    const double tangent_x = output.poses[next_index].pose.position.x - output.poses[previous_index].pose.position.x;
    const double tangent_y = output.poses[next_index].pose.position.y - output.poses[previous_index].pose.position.y;
    if (std::hypot(tangent_x, tangent_y) <= 1e-9)
    {
      return invalid("INVALID_TANGENT：第 " + std::to_string(index) + " 个路径点无法计算有效切线");
    }
    const double vehicle_yaw = std::atan2(tangent_y, tangent_x) + (backward ? M_PI : 0.0);
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, std::atan2(std::sin(vehicle_yaw), std::cos(vehicle_yaw)));
    orientation.normalize();
    output.poses[index].pose.orientation = tf2::toMsg(orientation);
  }
  for (const auto & pose : output.poses)
  {
    LOG_DEBUG("Path Point -> x: {}, y: {}", pose.pose.position.x, pose.pose.position.y);
  }
  return output;
}

// 固定路径 Goal 要求节点激活、底盘准入、分段非空、全段同向且 max_speed 有限为正。
// 几何连续性检查在接受后的 prepareFixedPath，故部分几何错误会以已接受后 ABORTED 结束。
rclcpp_action::GoalResponse RegulatedNavigator::handleNavigationServiceGoal(const rclcpp_action::GoalUUID & uuid, const std::shared_ptr<const NavigationService::Goal> goal)
{
  const auto id = rclcpp_action::to_string(uuid);
  LOG_INFO("收到固定路径 Action：uuid={}，task_id={}，action={}，segments={}，current_generation={}，current_task_id={}，current_state={}", id, goal->task_id, navigation_service_action_, goal->navi_segment.size(), task_.generation, task_.task_id, static_cast<int>(task_.state));
  for (std::size_t index = 0; index < goal->navi_segment.size(); ++index)
  {
    const auto & segment = goal->navi_segment[index];
    LOG_INFO("固定路径请求分段：uuid={}，task_id={}，index={}，segment_id={}，segment_name={}，segment_type={}，motion_direction={}，max_speed={}m/s，max_load_speed={}m/s，dwell_time={}，node1=({},{},{})，node2=({},{},{})，control1=({},{},{})，control2=({},{},{})；当前不按 max_load_speed／dwell_time 调度", id, goal->task_id, index, segment.segment_id, segment.segment_name, segment.segment_type, segment.motion_direction, segment.max_speed, segment.max_load_speed, segment.dwell_time, segment.node1.x, segment.node1.y, segment.node1.z, segment.node2.x, segment.node2.y, segment.node2.z, segment.control_pos1.x, segment.control_pos1.y, segment.control_pos1.z, segment.control_pos2.x, segment.control_pos2.y, segment.control_pos2.z);
  }
  const auto reject = [&](const std::string & reason)
  {
    LOG_WARN("固定路径 Action 拒绝：uuid={}，task_id={}，decision=REJECT，reason={}；Goal 未接受，不发送 finish 结果", id, goal->task_id, reason);
    logFixedPathContext("GOAL_REJECT", reason);
    return rclcpp_action::GoalResponse::REJECT;
  };
  if (!active_ || goal->navi_segment.empty())
  {
    return reject(!active_ ? "NODE_INACTIVE：导航器未激活" : "EMPTY_SEGMENTS：分段数组为空");
  }
  if (!chassis_control_subscriber_ || !chassis_control_subscriber_->canStartNavigation())
  {
    return reject("CHASSIS_NOT_READY：遥控占用、交接未完成、出口冲突或无新鲜停稳反馈");
  }
  std::string admission_reason;
  if (!admitUnified(false, &admission_reason))
  {
    return reject(admission_reason);
  }
  const uint8_t requested_direction = goal->navi_segment.front().motion_direction;
  for (std::size_t index = 0; index < goal->navi_segment.size(); ++index)
  {
    const auto & segment = goal->navi_segment[index];
    if (segment.motion_direction != byd_custom_msgs::msg::NaviSegment::MOTION_DIRECTION_FORWARD && segment.motion_direction != byd_custom_msgs::msg::NaviSegment::MOTION_DIRECTION_BACKWARD)
    {
      LOG_WARN("拒绝 NavigationService Goal：第 {} 段 motion_direction={} 无效，仅支持 1 前进或 2 倒车", index, segment.motion_direction);
      return reject("INVALID_DIRECTION：第 " + std::to_string(index) + " 段方向不是 1 或 2");
    }
    if (segment.motion_direction != requested_direction)
    {
      LOG_WARN("拒绝 NavigationService Goal：当前仅支持整条 Action 使用同一运动方向，第 {} 段方向={}，首段方向={}", index, segment.motion_direction, requested_direction);
      return reject("MIXED_DIRECTION：第 " + std::to_string(index) + " 段方向与首段不一致");
    }
    if (!std::isfinite(static_cast<double>(segment.max_speed)) || segment.max_speed <= 0.0F)
    {
      LOG_WARN("拒绝 NavigationService Goal：第 {} 段 max_speed={}，必须为有限正数", index, segment.max_speed);
      return reject("INVALID_SPEED：第 " + std::to_string(index) + " 段 max_speed 必须为有限正数");
    }
  }
  LOG_INFO("固定路径 Action 准入通过：uuid={}，task_id={}，decision=ACCEPT_AND_EXECUTE，仅表示接收；后续仍需路径生成、排队及启动前完整交接检查", id, goal->task_id);
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

// 当前固定路径句柄才设置 cancel_requested，监控周期随后处理。
// 返回 ACCEPT 不表示下游取消完成，finish=false 也不能替代轮速停稳证据。
rclcpp_action::CancelResponse RegulatedNavigator::handleNavigationServiceCancel(const std::shared_ptr<NavigationServiceHandle> goal)
{
  LOG_INFO("收到固定路径 Action 取消请求：uuid={}，task_id={}，current_generation={}，matches_pending={}，matches_active={}，仅表示接受取消请求，尚未确认下游终态与停稳", rclcpp_action::to_string(goal->get_goal_id()), goal->get_goal()->task_id, task_.generation, goal == pending_fixed_, goal == active_navigation_service_goal_);
  if (goal == pending_fixed_)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }
  if (goal == active_navigation_service_goal_)
  {
    cancel_requested_ = true;
    LOG_DEBUG("收到 NavigationService 取消请求，generation={}", task_.generation);
  }
  return rclcpp_action::CancelResponse::ACCEPT;
}

// 构造几何路径、等待 FollowPath，再接管旧任务并计算总长与最小段限速。
// 车头姿态由切线和方向生成，当前定位不被重置；超过全局速度上限时钳位，不因此自动拒绝 Goal。
void RegulatedNavigator::handleNavigationServiceAccepted(const std::shared_ptr<NavigationServiceHandle> goal)
{
  LOG_INFO("固定路径 Action 已接受，开始准备：uuid={}，task_id={}，segments={}", rclcpp_action::to_string(goal->get_goal_id()), goal->get_goal()->task_id, goal->get_goal()->navi_segment.size());
  // Goal 接受与执行回调之间可能先处理遥控，执行前再次确认控制权。
  if (!active_ || !chassis_control_subscriber_ || !chassis_control_subscriber_->canStartNavigation())
  {
    auto result = std::make_shared<NavigationService::Result>();
    result->finish = false;
    goal->abort(result);
    logFixedPathResult(goal, "ABORTED", "ACCEPTED_AUTHORITY_CHANGED：Goal 接受后节点激活状态或底盘控制权已变化");
    LOG_WARN("NavigationService Goal 接受后控制权已变化，终止该任务");
    return;
  }
  std::string path_reason;
  auto prepared_path = prepareFixedPath(goal->get_goal()->navi_segment, &path_reason);
  if (!prepared_path)
  {
    auto result = std::make_shared<NavigationService::Result>();
    result->finish = false;
    goal->abort(result);
    logFixedPathResult(goal, "ABORTED", "PATH_GENERATION_FAILED：" + path_reason);
    LOG_ERROR("NavigationService Goal 已接受但分段路径生成失败");
    return;
  }
  // 不在默认回调组内阻塞等待服务器，避免阻塞后台遥控及统一出口定时器。
  if (!follow_client_->action_server_is_ready())
  {
    auto result = std::make_shared<NavigationService::Result>();
    result->finish = false;
    goal->abort(result);
    logFixedPathResult(goal, "ABORTED", "FOLLOW_SERVER_UNAVAILABLE：Goal 接受后 FollowPath Action Server 不可用");
    LOG_ERROR("NavigationService Goal 已接受但 FollowPath Action Server 不可用");
    return;
  }

    std::string admission_reason;
    if (!admitUnified(false, &admission_reason))
    {
      goal->abort(std::make_shared<NavigationService::Result>());
      logFixedPathResult(goal, "ABORTED", "PREPARED_ADMISSION_FAILED：" + admission_reason);
      return;
    }
    pending_fixed_ = goal;
    pending_path_ = std::move(*prepared_path);
    pending_since_ = std::chrono::steady_clock::now();
    LOG_INFO("固定路径 Action 已排队：uuid={}，task_id={}，path_points={}，old_generation={}，old_task_id={}，server_timeout_s={:.3f}，等待旧任务终态、反馈停稳、速度静默与 TF", rclcpp_action::to_string(goal->get_goal_id()), goal->get_goal()->task_id, pending_path_.poses.size(), task_.generation, task_.task_id, server_timeout_);
    if (task_.type == TaskType::NONE && !unifiedStopped())
    {
      LOG_INFO("固定路径等待启动确认：uuid={}，task_id={}，reason=WAIT_STOP_CONFIRMATION，等待收尾后的新鲜停稳反馈与导航静默窗口，尚未下发 FollowPath", rclcpp_action::to_string(goal->get_goal_id()), goal->get_goal()->task_id);
      logFixedPathContext("PENDING_STOP_CONFIRMATION", "固定路径已接收，收尾后的新反馈／导航静默窗口尚未满足，保持排队");
    }
    cancelTask("被新的固定路径 Action 抢占");
}

void RegulatedNavigator::startFixedPath(
  const std::shared_ptr<NavigationServiceHandle> & goal, nav_msgs::msg::Path path)
{
  const auto & first_segment = goal->get_goal()->navi_segment.front();
  const double start_yaw = tf2::getYaw(path.poses.front().pose.orientation);
  const double goal_yaw = tf2::getYaw(path.poses.back().pose.orientation);
  const auto & start_position = path.poses.front().pose.position;
  const auto & goal_position = path.poses.back().pose.position;
  LOG_INFO("固定路径全部路径点车头航向已按路径切线和运动方向计算，start=({:.3f},{:.3f},yaw={:.6f})，goal=({:.3f},{:.3f},yaw={:.6f})，motion_direction={}", start_position.x, start_position.y, start_yaw, goal_position.x, goal_position.y, goal_yaw, first_segment.motion_direction);

  active_navigation_service_goal_ = goal;
  task_ = NavigationTask();
  task_.generation = ++task_generation_;
  fixed_feedback_log_since_ = std::chrono::steady_clock::time_point();
  task_.type = TaskType::NAVIGATION_SERVICE;
  task_.task_id = goal->get_goal()->task_id;
  task_.goal = path.poses.back();
  task_.active_path = path;
  for (std::size_t index = 1; index < path.poses.size(); ++index)
  {
    const auto & previous = path.poses[index - 1].pose.position;
    const auto & current = path.poses[index].pose.position;
    task_.total_path_length += std::hypot(current.x - previous.x, current.y - previous.y);
  }
  task_.distance_remaining = task_.total_path_length;
  task_.start_time = now();
  task_.last_progress_time = task_.start_time;
  task_.last_progress_pose = geometry_msgs::msg::PoseStamped();
  task_.motion_direction = first_segment.motion_direction;
  // 多段速度先取最小请求值，再由本节点统一上限钳位；不改变路径方向。
  task_.requested_speed = std::numeric_limits<double>::max();
  for (const auto & segment : goal->get_goal()->navi_segment)
  {
    task_.requested_speed = std::min(task_.requested_speed, static_cast<double>(segment.max_speed));
  }
  const double requested_speed = task_.requested_speed;
  task_.requested_speed = std::min(requested_speed, fixed_path_max_speed_);
  const bool is_backward = first_segment.motion_direction == byd_custom_msgs::msg::NaviSegment::MOTION_DIRECTION_BACKWARD;
  has_last_pose_ = false;
  LOG_INFO("接受 NavigationService Action，generation={}，task_id={}，frame={}，路径点数={}，总长度={:.3f}m，请求速度={:.3f}m/s，生效速度={:.3f}m/s，全局上限={:.3f}m/s", task_.generation, task_.task_id, path.header.frame_id, path.poses.size(), task_.total_path_length, requested_speed, task_.requested_speed, fixed_path_max_speed_);
  publishFixedPath(task_.active_path);
  publishSpeedLimit();
  LOG_INFO("固定路径{}保持车辆当前位置不变，由专用控制器根据起点横向与运动方向航向误差选择直接跟踪或原地对齐，再以{}速度跟踪并在终点对齐停车，generation={}", is_backward ? "后退" : "前进", is_backward ? "负" : "正", task_.generation);
  sendFollowPath(path);
}

// 发布固定路径中心线，并复用共享边界显示；更新时间只影响可视化副本。
void RegulatedNavigator::publishFixedPath(const nav_msgs::msg::Path & path)
{
  if (!fixed_path_pub_ || !fixed_path_pub_->is_activated() || !fixed_path_boundaries_pub_ || !fixed_path_boundaries_pub_->is_activated())
  {
    LOG_WARN("固定路径可视化发布器未激活，跳过发布");
    return;
  }
  if (path.poses.empty())
  {
    LOG_WARN("固定路径为空，跳过 RViz2 可视化发布");
    return;
  }
  auto visualization_path = path;
  visualization_path.header.stamp = now();
  for (auto & pose : visualization_path.poses)
  {
    pose.header = visualization_path.header;
  }
  fixed_path_pub_->publish(visualization_path);
  publishPathBoundaries(visualization_path);
}

// 复用固定路径的 Marker 命名空间、编号与样式，显示最近发布的整条路径边界。
// 输入路径保持只读，半自主冻结路径的坐标、时间戳与指纹不受影响。
void RegulatedNavigator::publishPathBoundaries(const nav_msgs::msg::Path & path)
{
  if (!fixed_path_boundaries_pub_ || !fixed_path_boundaries_pub_->is_activated())
  {
    LOG_WARN("路径边界发布器未激活，跳过 RViz2 边界发布");
    return;
  }
  if (path.poses.empty())
  {
    LOG_WARN("路径为空，跳过 RViz2 边界发布");
    return;
  }
  const auto & visualization_path = path;
  visualization_msgs::msg::MarkerArray boundaries;
  const auto make_line = [&visualization_path](const int id, const double lateral_offset, const double height, const double width, const float red, const float green, const float blue, const float alpha)
  {
    visualization_msgs::msg::Marker marker;
    marker.header = visualization_path.header;
    marker.ns = "fixed_path_tech_boundaries";
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = width;
    marker.color.r = red;
    marker.color.g = green;
    marker.color.b = blue;
    marker.color.a = alpha;
    marker.frame_locked = true;
    marker.points.reserve(visualization_path.poses.size());
    for (std::size_t index = 0; index < visualization_path.poses.size(); ++index)
    {
      const std::size_t previous_index = index == 0 ? 0 : index - 1;
      const std::size_t next_index = index + 1 < visualization_path.poses.size() ? index + 1 : index;
      const auto & previous = visualization_path.poses[previous_index].pose.position;
      const auto & next = visualization_path.poses[next_index].pose.position;
      const auto & current = visualization_path.poses[index].pose.position;
      const double tangent_x = next.x - previous.x;
      const double tangent_y = next.y - previous.y;
      const double tangent_length = std::hypot(tangent_x, tangent_y);
      geometry_msgs::msg::Point point;
      point.x = current.x;
      point.y = current.y;
      point.z = height;
      if (tangent_length > 1e-9)
      {
        point.x -= lateral_offset * tangent_y / tangent_length;
        point.y += lateral_offset * tangent_x / tangent_length;
      }
      else
      {
        // 重合点或原地旋转没有有效切线，按该点车头航向生成左右偏移。
        const double yaw = tf2::getYaw(visualization_path.poses[index].pose.orientation);
        point.x -= lateral_offset * std::sin(yaw);
        point.y += lateral_offset * std::cos(yaw);
      }
      marker.points.push_back(point);
    }
    return marker;
  };
  boundaries.markers.push_back(make_line(0, fixed_path_boundary_half_width_, 0.035, 0.14, 0.0F, 0.55F, 1.0F, 0.20F));
  boundaries.markers.push_back(make_line(1, -fixed_path_boundary_half_width_, 0.035, 0.14, 0.45F, 0.0F, 1.0F, 0.20F));
  boundaries.markers.push_back(make_line(2, fixed_path_boundary_half_width_, 0.055, 0.035, 0.0F, 0.95F, 1.0F, 1.0F));
  boundaries.markers.push_back(make_line(3, -fixed_path_boundary_half_width_, 0.055, 0.035, 0.75F, 0.20F, 1.0F, 1.0F));
  visualization_msgs::msg::Marker nodes;
  nodes.header = visualization_path.header;
  nodes.ns = "fixed_path_tech_nodes";
  nodes.id = 4;
  nodes.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  nodes.action = visualization_msgs::msg::Marker::ADD;
  nodes.pose.orientation.w = 1.0;
  nodes.scale.x = 0.07;
  nodes.scale.y = 0.07;
  nodes.scale.z = 0.07;
  nodes.color.r = 0.35F;
  nodes.color.g = 0.95F;
  nodes.color.b = 1.0F;
  nodes.color.a = 0.9F;
  nodes.frame_locked = true;
  for (std::size_t index = 0; index < visualization_path.poses.size(); index += 5)
  {
    const auto left_point = boundaries.markers[2].points[index];
    const auto right_point = boundaries.markers[3].points[index];
    nodes.points.push_back(left_point);
    nodes.points.push_back(right_point);
  }
  boundaries.markers.push_back(std::move(nodes));
  fixed_path_boundaries_pub_->publish(boundaries);
  LOG_INFO("路径边界已发布到 RViz2，boundaries_topic={}，frame={}，路径点数={}，左右半宽={:.2f}m", fixed_path_boundaries_topic_, visualization_path.header.frame_id, visualization_path.poses.size(), fixed_path_boundary_half_width_);
}

// 固定路径恢复复用 active_path，半自主恢复使用冻结路径当前段。
// 是否还属于当前有效任务由 task_ 与上层状态机决定；不从已结束任务恢复。
void RegulatedNavigator::resumeCurrentTask()
{
  if (task_.type == TaskType::TO_POSE)
  {
    followFrozenSegment(true);
    return;
  }
  if (task_.type == TaskType::NAVIGATION_SERVICE)
  {
    if (task_.active_path.poses.empty())
    {
      failTask("没有可恢复的固定路径");
      return;
    }
    LOG_INFO("恢复固定路径任务，generation={}，路径点数={}", task_.generation, task_.active_path.poses.size());
    publishFixedPath(task_.active_path);
    sendFollowPath(task_.active_path);
    return;
  }
}

// 将两端点扩成共线的四控制点，两个内点分别位于线段的三分之一和三分之二。
// 因此同一贝塞尔采样器也能处理直线，函数名沿用既有拼写。
void RegulatedNavigator::liner2to4point(const nav_msgs::msg::Path & input_path, nav_msgs::msg::Path & output_path)
{
  const auto & start = input_path.poses[0].pose.position;
  const auto & end = input_path.poses[1].pose.position;
  output_path.header = input_path.header;
  output_path.poses.clear();
  output_path.poses.reserve(4);
  output_path.poses.push_back(input_path.poses[0]);
  geometry_msgs::msg::PoseStamped first_control;
  first_control.header = input_path.poses[0].header;
  first_control.pose.position.x = start.x + (end.x - start.x) / 3.0;
  first_control.pose.position.y = start.y + (end.y - start.y) / 3.0;
  first_control.pose.position.z = 0.0;
  first_control.pose.orientation.w = 1.0;
  output_path.poses.push_back(first_control);
  geometry_msgs::msg::PoseStamped second_control;
  second_control.header = input_path.poses[0].header;
  second_control.pose.position.x = start.x + 2.0 * (end.x - start.x) / 3.0;
  second_control.pose.position.y = start.y + 2.0 * (end.y - start.y) / 3.0;
  second_control.pose.position.z = 0.0;
  second_control.pose.orientation.w = 1.0;
  output_path.poses.push_back(second_control);
  output_path.poses.push_back(input_path.poses[1]);
}

// 以 t∈[0,1] 对四控制点求三次贝塞尔 XY 位置，z 固定为 0。
// use_result=false 时返回单位姿态供弧长估计；true 时由一阶导数求切线航向。调用方保证四个控制点和参数有效。
geometry_msgs::msg::PoseStamped RegulatedNavigator::bezier3(const nav_msgs::msg::Path & input_path, const double t, const bool use_result)
{
  const double inverse_t = 1.0 - t;
  const double basis0 = inverse_t * inverse_t * inverse_t;
  const double basis1 = 3.0 * inverse_t * inverse_t * t;
  const double basis2 = 3.0 * inverse_t * t * t;
  const double basis3 = t * t * t;
  const auto & point0 = input_path.poses[0].pose.position;
  const auto & point1 = input_path.poses[1].pose.position;
  const auto & point2 = input_path.poses[2].pose.position;
  const auto & point3 = input_path.poses[3].pose.position;
  geometry_msgs::msg::PoseStamped result;
  result.header = input_path.header;
  result.pose.position.x = basis0 * point0.x + basis1 * point1.x + basis2 * point2.x + basis3 * point3.x;
  result.pose.position.y = basis0 * point0.y + basis1 * point1.y + basis2 * point2.y + basis3 * point3.y;
  result.pose.position.z = 0.0;
  if (!use_result)
  {
    result.pose.orientation.w = 1.0;
    return result;
  }
  const double derivative_x = 3.0 * inverse_t * inverse_t * (point1.x - point0.x) + 6.0 * inverse_t * t * (point2.x - point1.x) + 3.0 * t * t * (point3.x - point2.x);
  const double derivative_y = 3.0 * inverse_t * inverse_t * (point1.y - point0.y) + 6.0 * inverse_t * t * (point2.y - point1.y) + 3.0 * t * t * (point3.y - point2.y);
  tf2::Quaternion orientation;
  orientation.setRPY(0.0, 0.0, std::atan2(derivative_y, derivative_x));
  orientation.normalize();
  result.pose.orientation = tf2::toMsg(orientation);
  return result;
}

// 按相邻离散点二维距离累计弧长，单位 m，首点累计值为 0。
// 这是离散近似，不是三次曲线解析弧长。
void RegulatedNavigator::computeArcLengths(const std::vector<geometry_msgs::msg::PoseStamped> & poses, std::vector<double> & arc_lengths)
{
  arc_lengths.assign(poses.size(), 0.0);
  for (std::size_t index = 1; index < poses.size(); ++index)
  {
    const double delta_x = poses[index].pose.position.x - poses[index - 1].pose.position.x;
    const double delta_y = poses[index].pose.position.y - poses[index - 1].pose.position.y;
    arc_lengths[index] = arc_lengths[index - 1] + std::hypot(delta_x, delta_y);
  }
}

// 在累计弧长表中定位目标长度，再在线性邻区间反查 t。
// 首尾边界钳位到参数范围，重复长度区间不能用作有效除数。
double RegulatedNavigator::findTfromArcLength(const std::vector<double> & arc_lengths, const std::vector<double> & ts, const double target_length)
{
  if (target_length <= arc_lengths.front())
  {
    return ts.front();
  }
  if (target_length >= arc_lengths.back())
  {
    return ts.back();
  }
  const auto upper = std::upper_bound(arc_lengths.begin(), arc_lengths.end(), target_length);
  const std::size_t upper_index = static_cast<std::size_t>(std::distance(arc_lengths.begin(), upper));
  const std::size_t lower_index = upper_index - 1;
  const double lower_length = arc_lengths[lower_index];
  const double upper_length = arc_lengths[upper_index];
  if (upper_length <= lower_length)
  {
    return ts[upper_index];
  }
  return ts[lower_index] + (target_length - lower_length) / (upper_length - lower_length) * (ts[upper_index] - ts[lower_index]);
}

// 先密集采样估计累计弧长，再按 interval（m）反查 t 输出近似等距路径。
// 保留精确末点并合并近重复邻点；等距指空间弧长，不是控制器时间间隔。
void RegulatedNavigator::generateBezierUniformPoints(const nav_msgs::msg::Path & input_path, const double interval, nav_msgs::msg::Path & output_path)
{
  output_path = nav_msgs::msg::Path();
  if (input_path.poses.size() != 4 || !std::isfinite(interval) || interval <= 0.0)
  {
    LOG_ERROR("贝塞尔插值要求四个控制点和有限正采样间距，控制点数={}，间距={}", input_path.poses.size(), interval);
    return;
  }
  double control_polygon_length = 0.0;
  for (std::size_t index = 1; index < input_path.poses.size(); ++index)
  {
    const double delta_x = input_path.poses[index].pose.position.x - input_path.poses[index - 1].pose.position.x;
    const double delta_y = input_path.poses[index].pose.position.y - input_path.poses[index - 1].pose.position.y;
    control_polygon_length += std::hypot(delta_x, delta_y);
  }
  const int dense_count = std::max(10, static_cast<int>(std::ceil(control_polygon_length / (interval * 3.0))));
  std::vector<geometry_msgs::msg::PoseStamped> dense_poses;
  std::vector<double> parameters;
  dense_poses.reserve(static_cast<std::size_t>(dense_count));
  parameters.reserve(static_cast<std::size_t>(dense_count));
  for (int index = 0; index < dense_count; ++index)
  {
    const double parameter = static_cast<double>(index) / static_cast<double>(dense_count - 1);
    parameters.push_back(parameter);
    dense_poses.push_back(bezier3(input_path, parameter, false));
  }
  std::vector<double> arc_lengths;
  computeArcLengths(dense_poses, arc_lengths);
  const double total_length = arc_lengths.back();
  const int sample_count = static_cast<int>(std::floor(total_length / interval)) + 1;
  output_path.header = input_path.header;
  output_path.poses.reserve(static_cast<std::size_t>(sample_count + 1));
  for (int index = 0; index < sample_count; ++index)
  {
    const double target_length = std::min(static_cast<double>(index) * interval, total_length);
    detail::appendPathSample(output_path.poses, bezier3(input_path, findTfromArcLength(arc_lengths, parameters, target_length), true));
  }
  const auto & last_position = output_path.poses.back().pose.position;
  const auto & end_position = input_path.poses.back().pose.position;
  if (last_position.x != end_position.x || last_position.y != end_position.y)
  {
    detail::appendPathSample(output_path.poses, bezier3(input_path, 1.0, true));
  }
}

// 为固定路径发布 percentage=false 的正绝对限速，单位 m/s。
// 倒车方向在 Path 姿态和控制器符号中表达，不能发布负 SpeedLimit 代替方向。
void RegulatedNavigator::publishSpeedLimit()
{
  auto msg = nav2_msgs::msg::SpeedLimit();
  msg.header.stamp = this->now();
  msg.header.frame_id = "base_link";
  // 不使用百分比模式（与订阅端逻辑对应：percentage 为 true 会报错）
  msg.percentage = false;
  msg.speed_limit = task_.requested_speed;
  speed_limit_pub_->publish(msg);
  LOG_INFO("固定路径速度限制按绝对值发布，motion_direction={}，speed_limit={:.3f}m/s", task_.motion_direction, msg.speed_limit);
}

}
// namespace nav2_regulated_modules
