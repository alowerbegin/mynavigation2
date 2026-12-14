// 实现双 Action 交接的后台监控，包括生命周期轮询、在途请求计数、停稳确认和待执行 Goal 的启动。
#include "nav2_regulated_modules/regulated_navigator.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "spdlog/fmt/fmt.h"

namespace nav2_regulated_modules
{

namespace
{
constexpr auto kExecutionStateTimeout = std::chrono::seconds(1);
constexpr auto kLatticeExecutionTimeout = std::chrono::seconds(3);
}

// 按当前任务选择 FollowPath 客户端，单点任务进入 lattice_exec，业务固定路径进入 fixed_path_exec。
rclcpp_action::Client<RegulatedNavigator::FollowPath>::SharedPtr RegulatedNavigator::followClient() const
{
  return task_.type == TaskType::TO_POSE ? lattice_follow_client_ : follow_client_;
}

// 为当前执行通道选择 SpeedLimit 发布器，使两条通道的任务限速分别维护。
rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr RegulatedNavigator::speedPublisher() const
{
  return task_.type == TaskType::TO_POSE ? lattice_speed_pub_ : speed_limit_pub_;
}

// 只有规划请求及两通道 FollowPath 的在途计数全部归零，才认为旧子任务已收口。
bool RegulatedNavigator::unifiedDrained() const
{
  return outstanding_plans_ == 0 && fixed_path_outstanding_follows_ == 0 &&
    frozen_outstanding_follows_ == 0;
}

// 检查交接后的有效 MotionState，接收年龄≤反馈超时且线角速度幅值<0.001，同时要求导航输出满足静默窗口。
bool RegulatedNavigator::unifiedStopped() const
{
  const auto feedback = motion_state_subscriber_->latestState();
  const auto age = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - feedback.receive_time).count();
  return feedback.valid && feedback.receive_time > stopping_since_ &&
    age <= get_parameter("chassis_motion_state_timeout").as_double() &&
    std::abs(feedback.linear_velocity) < 1e-3 && std::abs(feedback.angular_velocity) < 1e-3 &&
    chassis_control_subscriber_->navigationOutputStopped(stopping_since_);
}

// 请求超时只移除在途请求，保留最后一次真实响应供状态新鲜度判断和诊断。
void RegulatedNavigator::pollExecutionStates()
{
  const auto time = std::chrono::steady_clock::now();
  for (auto * group : {&fixed_execution_, &lattice_execution_})
  {
    const auto timeout = group == &lattice_execution_ ? kLatticeExecutionTimeout : kExecutionStateTimeout;
    for (std::size_t i = 0; i < group->size(); ++i)
    {
      auto & node = group->at(i);
      if (node.request && time - node.last_request >= timeout)
      {
        node.client->remove_pending_request(*node.request);
        node.request.reset();
      }
      if (node.request || !node.client->service_is_ready())
      {
        continue;
      }
      node.last_request = time;
      node.request = node.client->async_send_request(std::make_shared<StateService::Request>(),
        [group, i](rclcpp::Client<StateService>::SharedFuture future)
        {
          auto & state = group->at(i);
          state.last_state = future.get()->current_state;
          state.last_response = std::chrono::steady_clock::now();
          state.request.reset();
        }).request_id;
    }
  }
}

// 检查所选通道的 Action 可发现性及最近一秒内的 Active 状态，Lattice 还要求规划服务可用。
bool RegulatedNavigator::executionReady(const bool lattice) const
{
  const auto & client = lattice ? lattice_follow_client_ : follow_client_;
  return client && client->action_server_is_ready() &&
    (!lattice || (compute_pose_client_ && compute_pose_client_->action_server_is_ready())) &&
    executionNodesReady(lattice, std::chrono::steady_clock::now(), kExecutionStateTimeout);
}

bool RegulatedNavigator::executionNodesReady(
  const bool lattice, const std::chrono::steady_clock::time_point time,
  const std::chrono::seconds response_timeout) const
{
  const auto & nodes = lattice ? lattice_execution_ : fixed_execution_;
  return !nodes.empty() &&
    std::all_of(nodes.begin(), nodes.end(),
      [time, response_timeout](const auto & node)
      {
        return node.last_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE &&
          time - node.last_response <= response_timeout;
      });
}

// 运行中的自主任务分别容忍两个 Action 的短时发现抖动，明确收到非 Active 状态仍立即失效。
std::optional<std::string> RegulatedNavigator::executionChannelFailure(const bool lattice)
{
  using Clock = std::chrono::steady_clock;
  const auto time = Clock::now();
  const auto & client = lattice ? lattice_follow_client_ : follow_client_;
  const bool follow_ready = client && client->action_server_is_ready();
  const bool plan_ready = !lattice || (compute_pose_client_ && compute_pose_client_->action_server_is_ready());
  const auto unavailable_time = [time](const bool ready, auto & since)
  {
    if (ready)
    {
      since.reset();
      return Clock::duration::zero();
    }
    if (!since)
    {
      since = time;
    }
    return time - *since;
  };
  const auto follow_unavailable = lattice ? unavailable_time(follow_ready, lattice_follow_unavailable_since_) : Clock::duration::zero();
  const auto plan_unavailable = lattice ? unavailable_time(plan_ready, lattice_plan_unavailable_since_) : Clock::duration::zero();
  const bool follow_ok = lattice ? follow_unavailable < kLatticeExecutionTimeout : follow_ready;
  const bool plan_ok = plan_unavailable < kLatticeExecutionTimeout;
  const bool actions_ok = follow_ok && plan_ok;
  const auto timeout = lattice ? kLatticeExecutionTimeout : kExecutionStateTimeout;
  const bool nodes_ok = executionNodesReady(lattice, time, timeout);
  if (actions_ok && nodes_ok)
  {
    return std::nullopt;
  }

  const auto & nodes = lattice ? lattice_execution_ : fixed_execution_;
  const char * channel = lattice ? "lattice_exec" : "fixed_path_exec";
  const double follow_unavailable_s = std::chrono::duration<double>(follow_unavailable).count();
  const double plan_unavailable_s = std::chrono::duration<double>(plan_unavailable).count();
  std::string failure = fmt::format("当前导航通道生命周期失效，channel={}，phase={}，follow_sequence={}，timeout_s={}", channel, frozen_phase_.empty() ? "-" : frozen_phase_, follow_sequence_, timeout.count());
  if (!follow_ok)
  {
    failure += lattice ? fmt::format("，action=FollowPath，reason=DISCOVERY_TIMEOUT，unavailable_s={:.3f}", follow_unavailable_s) : "，action=FollowPath，reason=ACTION_NOT_READY";
  }
  if (!plan_ok)
  {
    failure += fmt::format("，action=ComputePathToPose，reason=DISCOVERY_TIMEOUT，unavailable_s={:.3f}", plan_unavailable_s);
  }
  if (nodes.empty())
  {
    failure += "，reason=NO_EXECUTION_NODES";
  }
  LOG_WARN("导航通道失效现场：channel={}，generation={}，state={}，phase={}，follow_sequence={}，follow_ready={}，follow_unavailable_s={:.3f}，compute_ready={}，compute_unavailable_s={:.3f}，actions_ok={}，nodes_ok={}，execution_nodes={}，timeout_s={}", channel, task_.generation, static_cast<int>(task_.state), frozen_phase_, follow_sequence_, follow_ready, follow_unavailable_s, plan_ready, plan_unavailable_s, actions_ok, nodes_ok, nodes.size(), timeout.count());
  for (const auto & node : nodes)
  {
    const bool received = node.last_response != Clock::time_point{};
    const auto response_age = time - node.last_response;
    const bool active = node.last_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
    const bool stale = response_age > timeout;
    const char * reason = !received ? "NO_RESPONSE" : !active ? "NOT_ACTIVE" : stale ? "STALE_RESPONSE" : "OK";
    const double response_age_s = received ? std::chrono::duration<double>(response_age).count() : -1.0;
    const double request_age_s = node.request ? std::chrono::duration<double>(time - node.last_request).count() : -1.0;
    const auto * service = node.client->get_service_name();
    const bool service_ready = node.client->service_is_ready();
    LOG_WARN("导航通道生命周期快照：generation={}，service={}，reason={}，service_ready={}，last_state={}({})，response_age_s={:.3f}，request_pending={}，request_age_s={:.3f}", task_.generation, service, reason, service_ready, node.last_state.label, node.last_state.id, response_age_s, node.request.has_value(), request_age_s);
    if (!received || !active || stale)
    {
      failure += fmt::format("，[service={}，reason={}，service_ready={}，last_state={}({})，response_age_s={:.3f}，request_pending={}，request_age_s={:.3f}]", service, reason, service_ready, node.last_state.label, node.last_state.id, response_age_s, node.request.has_value(), request_age_s);
    }
  }
  return failure;
}

// 固定路径接收时保留底盘新鲜停稳及旧请求收口检查，将收尾后的新反馈／静默窗口留到排队启动阶段；Lattice 准入保持。
bool RegulatedNavigator::admitUnified(const bool lattice, std::string * reason)
{
  // 拒绝工具：逐条准入分支失败时写入 reason 并拒绝；条件不满足的分支不会调用到这里。
  const auto deny = [reason](const char * message)
  {
    if (reason)
    {
      *reason = message;
    }
    return false;
  };
  if (!active_)
  {
    return deny("NODE_INACTIVE：导航器未激活");
  }
  if (pending_fixed_ || pending_pose_ || task_.state == NavigationState::CANCELING)
  {
    return deny("HANDOVER_PENDING：已有排队 Goal 或旧任务正在取消交接");
  }
  if (chargingTaskActive())
  {
    return deny("CHARGING_ACTIVE：充电任务占用车辆（含等待二维码阶段）");
  }
  if (!executionReady(lattice))
  {
    return deny("EXECUTION_NOT_READY：当前通道的 Action 不可用，或执行节点未 Active／生命周期响应超过 1 s");
  }
  if (!chassis_control_subscriber_->canStartNavigation())
  {
    return deny("CHASSIS_NOT_READY：底盘控制权、唯一出口或新鲜停稳反馈不满足");
  }
  // 停稳与静默由 monitorUnified 在队列中等待，完成后才启动规划。
  if (task_.type == TaskType::NONE && !unifiedDrained())
  {
    return deny("NOT_DRAINED：旧子任务未收口");
  }
  geometry_msgs::msg::PoseStamped pose;
  if (!lookupCurrentPose(pose))
  {
    return deny("TF_UNAVAILABLE：当前地图到车体位姿查询或定位时效检查失败");
  }
  return true;
}

// 只处理尚未启动的 Goal，已请求取消的句柄返回 CANCELED；内部撤销返回 ABORTED，固定路径句柄收口后清空待执行路径。
void RegulatedNavigator::finishPending(const bool client_cancel, const std::string & reason)
{
  const auto finish = [client_cancel](auto & handle, const auto & result)
  {
    if (!handle)
    {
      return;
    }
    if (handle->is_canceling())
    {
      handle->canceled(result);
      handle.reset();
    }
    else if (!client_cancel)
    {
      handle->abort(result);
      handle.reset();
    }
  };
  if (pending_pose_)
  {
    finish(pending_pose_, std::make_shared<NavigateToPose::Result>());
  }
  if (pending_fixed_)
  {
    const auto fixed = pending_fixed_;
    const bool canceled = fixed->is_canceling();
    const double queued_seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - pending_since_).count();
    finish(pending_fixed_, std::make_shared<NavigationService::Result>());
    if (canceled || !client_cancel)
    {
      logFixedPathResult(fixed, canceled ? "CANCELED" : "ABORTED", (canceled ? std::string("客户端取消尚未执行的固定路径 Goal") : reason) + "，queue_wait_s=" + std::to_string(queued_seconds));
    }
    if (!pending_fixed_)
    {
      pending_path_ = nav_msgs::msg::Path();
    }
  }
}

// 先轮询状态并处理取消，再等待旧子任务收口和停稳，最后启动仍有效的待执行 Goal。返回 true 表示本周期由交接流程接管。
bool RegulatedNavigator::monitorUnified()
{
  pollExecutionStates();
  finishPending(true);
  const auto time = std::chrono::steady_clock::now();
  if (task_.state == NavigationState::CANCELING)
  {
    const bool stopped = unifiedDrained() && unifiedStopped();
    const bool timed_out = std::chrono::duration<double>(time - stopping_since_).count() >
      cancel_timeout_;
    if (!stopped && !timed_out)
    {
      return true;
    }
    if (timed_out && !stopped)
    {
      LOG_ERROR("导航交接超时，保持停车，等待终态与新鲜停稳反馈");
      if (active_navigation_service_goal_ || pending_fixed_)
      {
        logFixedPathContext("CANCEL_WAIT_TIMEOUT", "旧任务交接超时；以下快照只报告已观测状态，不代表机械停稳");
      }
      finishPending(false, "旧任务取消交接超时");
    }
    finishCancellation();
  }
  if (task_.type != TaskType::NONE)
  {
    if (const auto failure = executionChannelFailure(task_.type == TaskType::TO_POSE))
    {
      cancelTask(*failure);
      return true;
    }
    return false;
  }
  lattice_follow_unavailable_since_.reset();
  lattice_plan_unavailable_since_.reset();
  // 充电跟随同样受固定通道生命周期守护：执行节点掉活即内部取消充电，不等 FollowPath 超时。
  if (chargingFollowActive() && !executionReady(false))
  {
    cancelChargingTask("充电固定执行通道生命周期失效");
    return true;
  }
  if (!pending_pose_ && !pending_fixed_)
  {
    return true;
  }
  // 固定路径等待静默时也及时检查执行通道，不能因静默条件未满足而延迟报告通道失效。
  if (pending_fixed_ && !executionReady(false))
  {
    logFixedPathContext("PENDING_EXECUTION_NOT_READY", "固定路径排队期间目标执行通道已失效");
    finishPending(false, "固定路径排队期间目标执行通道未就绪");
    return true;
  }
  if (std::chrono::duration<double>(time - pending_since_).count() > server_timeout_)
  {
    LOG_ERROR("等待启动待执行任务超时");
    if (pending_fixed_)
    {
      logFixedPathContext("PENDING_TIMEOUT", "等待排队任务启动超过 server_timeout=" + std::to_string(server_timeout_) + "s");
    }
    finishPending(false, "等待排队任务启动超时，旧任务终态／停稳／底盘准入／TF 条件未完成");
    return true;
  }
  geometry_msgs::msg::PoseStamped pose;
  if (!unifiedDrained() || !unifiedStopped() || !chassis_control_subscriber_->canStartNavigation() ||
    !lookupCurrentPose(pose))
  {
    return true;
  }
  if (pending_pose_ && !executionReady(true))
  {
    finishPending(false, "交接完成后目标执行通道未就绪");
    return true;
  }
  if (pending_pose_)
  {
    auto goal = std::exchange(pending_pose_, nullptr);
    startPose(goal);
  }
  else
  {
    LOG_INFO("固定路径排队条件满足，开始执行：uuid={}，task_id={}，queue_wait_s={:.3f}；旧子任务收口、新鲜停稳反馈、导航静默、控制权、执行通道与 TF 检查通过", rclcpp_action::to_string(pending_fixed_->get_goal_id()), pending_fixed_->get_goal()->task_id, std::chrono::duration<double>(time - pending_since_).count());
    auto goal = std::exchange(pending_fixed_, nullptr);
    startFixedPath(goal, std::exchange(pending_path_, nav_msgs::msg::Path()));
  }
  return true;
}

}  // namespace nav2_regulated_modules
