// 当前半自主通道的 Lattice 包装规划器。完成状态格搜索后校正端点与起点残差，
// 归一化换向点车头朝向，重新检查足迹及扫掠采样，再返回一次规划结果。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <mutex>
#include <string>
#include <vector>

#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_regulated_modules/detail/autonomous_cusp_normalizer.hpp"
#include <ompl/base/spaces/ReedsSheppStateSpace.h>
#include "nav2_regulated_modules/detail/autonomous_fixed_path.hpp"
#include "nav2_smac_planner/smac_planner_lattice.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace nav2_regulated_modules
{
class AutonomousLatticePlanner : public nav2_smac_planner::SmacPlannerLattice
{
public:
  nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal) override
  {
    const auto began = std::chrono::steady_clock::now();
    auto plan = nav2_smac_planner::SmacPlannerLattice::createPlan(start, goal);
    if (plan.poses.empty())
    {
      return plan;
    }
    // 同一状态格内的纯旋转结果无法消除起点到目标的厘米级位置差；
    // 若位置差超过最终验收容差，改造成“按需先对准行驶方向，再短距平移”的路径，终点朝向由终端对准完成。
    bool pure_rotation = true;
    for (const auto & pose : plan.poses) {
      if (std::hypot(
          pose.pose.position.x - plan.poses.front().pose.position.x,
          pose.pose.position.y - plan.poses.front().pose.position.y) > 1e-4)
      {
        pure_rotation = false;
        break;
      }
    }
    const double start_goal_distance = std::hypot(
      goal.pose.position.x - start.pose.position.x,
      goal.pose.position.y - start.pose.position.y);
    if (pure_rotation && start_goal_distance > 0.01)
    {
      nav_msgs::msg::Path translated;
      translated.header = plan.header;
      geometry_msgs::msg::PoseStamped start_pose = start;
      geometry_msgs::msg::PoseStamped goal_pose = goal;
      start_pose.header = plan.header;
      goal_pose.header = plan.header;
      const double bearing = std::atan2(
        goal.pose.position.y - start.pose.position.y,
        goal.pose.position.x - start.pose.position.x);
      const double start_yaw = tf2::getYaw(start.pose.orientation);
      if (std::abs(detail::fixedAngle(bearing - start_yaw)) > 1.0)
      {
        geometry_msgs::msg::PoseStamped align_pose = start_pose;
        tf2::Quaternion rotation;
        rotation.setRPY(0.0, 0.0, bearing);
        align_pose.pose.orientation = tf2::toMsg(rotation);
        translated.poses = {start_pose, align_pose, goal_pose};
      }
      else
      {
        translated.poses = {start_pose, goal_pose};
      }
      plan = std::move(translated);
    }
    // 平滑器会按首段切线重写首点朝向；起点对齐必须使用真实起点朝向。
    if (start.header.frame_id.empty() || plan.header.frame_id.empty() ||
      start.header.frame_id == plan.header.frame_id)
    {
      plan.poses.front().pose.orientation = start.pose.orientation;
    }
    std::lock_guard<std::mutex> planner_lock(_mutex);
    auto * costmap = _costmap_ros->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*costmap->getMutex());
    if (!_costmap_ros->isCurrent())
    {
      throw nav2_core::PlannerException("Lattice correction requires a current costmap");
    }
    const double dx = goal.pose.position.x - plan.poses.back().pose.position.x;
    const double dy = goal.pose.position.y - plan.poses.back().pose.position.y;
    const double offset = std::hypot(dx, dy);
    const double resolution = costmap->getResolution();
    // 5 cm 状态格的尾点量化偏差上限是半格对角（sqrt(2)/2 * resolution ≈ 3.5 cm）
    const double limit = std::sqrt(0.5) * resolution + _tolerance + 1e-6;
    if (!std::isfinite(offset) || !std::isfinite(resolution) || resolution <= 0.0 || offset > limit)
    {
      throw nav2_core::PlannerException("Lattice grid-center correction exceeds its bounded offset");
    }
    if (plan.poses.size() == 1 && offset > 1e-6)
    {
      throw nav2_core::PlannerException("Same-cell lattice result has no translation segment for precise arrival");
    }
    // 此处先对整条路径作等量平移，保留这一阶段的相对几何，后续再处理起点残差和末端航向。
    for (auto & pose : plan.poses)
    {
      pose.pose.position.x += dx;
      pose.pose.position.y += dy;
    }
    plan.poses.back().pose.orientation = goal.pose.orientation;
    if (plan.poses.size() >= 2)
    {
      const double need_x = start.pose.position.x - plan.poses.front().pose.position.x;
      const double need_y = start.pose.position.y - plan.poses.front().pose.position.y;
      if (std::hypot(need_x, need_y) > 1e-9)
      {
        const std::size_t count = plan.poses.size();
        std::vector<double> arc(count, 0.0);
        for (std::size_t i = count - 1; i > 0; --i)
        {
          arc[i - 1] = arc[i] + std::hypot(
            plan.poses[i - 1].pose.position.x - plan.poses[i].pose.position.x,
            plan.poses[i - 1].pose.position.y - plan.poses[i].pose.position.y);
        }
        const double total = arc.front();
        if (total > 1e-6)
        {
          for (std::size_t i = 0; i < count; ++i)
          {
            const double weight = arc[i] / total;
            plan.poses[i].pose.position.x += need_x * weight;
            plan.poses[i].pose.position.y += need_y * weight;
          }
        }
        else
        {
          plan.poses.front().pose.position = start.pose.position;
        }
      }
    }
    // 先归一换向点车头朝向，再合并终点前的近重合旋转点。
    normalizeCusps(plan);
    mergeTerminalRotation(plan);
    const auto footprint = _costmap_ros->getRobotFootprint();
    if (footprint.size() < 3)
    {
      throw nav2_core::PlannerException("Lattice correction requires a polygon footprint");
    }
    double radius = 0.0;
    for (const auto & vertex : footprint)
    {
      radius = std::max(radius, std::hypot(vertex.x, vertex.y));
    }
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(costmap);
    const auto validate = [&](const double x, const double y, const double yaw)
    {
      const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
      if (elapsed >= _max_planning_time)
      {
        throw nav2_core::PlannerException("Lattice search and correction exceeded the planning deadline");
      }
      unsigned int mx = 0;
      unsigned int my = 0;
      // 只检查是否落在地图内；中心点落在内切膨胀区并不代表实际矩形足迹碰撞，
      // Smac 自身也只按足迹判定，这里多一道中心代价检查会把可通行走廊误判为阻塞。
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) || !costmap->worldToMap(x, y, mx, my))
      {
        throw nav2_core::PlannerException("Lattice corrected pose is outside the costmap");
      }
      const double cost = checker.footprintCostAtPose(x, y, yaw, footprint);
      // NO_INFORMATION(255) 数值上大于 LETHAL_OBSTACLE(254)，必须先单独判别未知区域，
      // 否则 allow_unknown=1 时仍会被当作致命障碍拒绝。只有致命障碍（254）、足迹出图（-1）
      // 以及禁用未知通行时的未知栅格才拒绝。
      const bool unknown = cost == nav2_costmap_2d::NO_INFORMATION;
      const bool lethal = !unknown && cost >= nav2_costmap_2d::LETHAL_OBSTACLE;
      if (cost < 0.0 || !std::isfinite(cost) || lethal || (unknown && !_allow_unknown))
      {
        RCLCPP_WARN(_logger, "Lattice correction rejected at x=%.3f y=%.3f yaw=%.3f cost=%.1f allow_unknown=%d",
          x, y, yaw, cost, static_cast<int>(_allow_unknown));
        throw nav2_core::PlannerException("Lattice corrected footprint is blocked or outside the costmap");
      }
    };
    // Validate the actual start and the swept alignment to the corrected first sample.
    auto previous = start;
    validate(previous.pose.position.x, previous.pose.position.y, tf2::getYaw(previous.pose.orientation));
    const double sample_step = std::min(0.005, resolution * 0.5);
    for (const auto & pose : plan.poses)
    {
      const double x0 = previous.pose.position.x;
      const double y0 = previous.pose.position.y;
      const double yaw0 = tf2::getYaw(previous.pose.orientation);
      const double yaw_delta = std::remainder(tf2::getYaw(pose.pose.orientation) - yaw0, 2.0 * M_PI);
      const double distance = std::hypot(pose.pose.position.x - x0, pose.pose.position.y - y0);
      const double swept_distance = distance + radius * std::abs(yaw_delta);
      if (!std::isfinite(swept_distance))
      {
        throw nav2_core::PlannerException("Lattice path contains a non-finite pose");
      }
      const auto steps = static_cast<std::size_t>(std::max(1.0, std::ceil(swept_distance / sample_step)));
      for (std::size_t i = 1; i <= steps; ++i)
      {
        const double t = static_cast<double>(i) / static_cast<double>(steps);
        validate(x0 + t * (pose.pose.position.x - x0), y0 + t * (pose.pose.position.y - y0), yaw0 + t * yaw_delta);
      }
      previous = pose;
    }
    RCLCPP_INFO(_logger, "Lattice goal correction before freeze: dx=%.6f dy=%.6f m, poses=%zu, searches=1", dx, dy, plan.poses.size());
    return plan;
  }

private:
  // 换向点归一化：折返型统一两侧车头朝向并去掉残余旋转采样，转角型保留旋转段。
  // 折返型自证失败即拒绝整条路径，避免把未经复核的朝向交给冻结端。
  void normalizeCusps(nav_msgs::msg::Path & plan)
  {
    // 分段阈值必须与协调器 autonomous_fixed_rotation_distance、控制器 rotation_distance 同值。
    detail::CuspNormalizeOptions options;
    options.rotation_distance = 0.008;
    const auto result = detail::normalizeCuspHeadings(plan, options);
    if (!result.ok)
    {
      throw nav2_core::PlannerException("Lattice cusp normalization failed: " + result.error);
    }
    for (const auto & report : result.reports)
    {
      if (report.applied)
      {
        RCLCPP_INFO(_logger, "Lattice cusp normalize: kind=retrace index=%zu/%zu prev_dir=%d next_dir=%d mismatch=%.2fdeg drift=%.3fm rotation_removed=%d",
          report.previous_last, report.next_first, report.previous_direction, report.next_direction,
          report.mismatch * 180.0 / M_PI, report.drift, report.has_rotation ? 1 : 0);
      }
      else if (report.kind == detail::CuspKind::CORNER)
      {
        RCLCPP_INFO(_logger, "Lattice cusp normalize: kind=corner index=%zu/%zu reverse_error=%.2fdeg drift=%.3fm rotation_kept=%d",
          report.previous_last, report.next_first, report.reverse_error * 180.0 / M_PI,
          report.drift, report.has_rotation ? 1 : 0);
      }
    }
    if (result.cusps > 0)
    {
      RCLCPP_INFO(_logger, "Lattice cusp normalize summary: cusps=%zu retrace=%zu corner=%zu poses=%zu",
        result.cusps, result.retrace, result.corner, plan.poses.size());
    }
    connectCornerCusps(plan, result.reports, options.rotation_distance);
  }

  // 转角型换向点不能用"统一朝向"解决：两侧运动切线不反平行，必须补一段
  // 前进/倒车 Reeds-Shepp 连接，让车头朝向沿弧连续变化。
  void connectCornerCusps(
    nav_msgs::msg::Path & plan,
    const std::vector<detail::CuspReport> & reports,
    const double rotation_distance)
  {
    std::vector<detail::CuspReport> corners;
    for (const auto & report : reports)
    {
      if (report.kind == detail::CuspKind::CORNER &&
        report.previous_direction * report.next_direction < 0 &&
        std::abs(report.reverse_error) <= 1.0471975511965976)
      {
        // 超过 45° 的转角已经不是离散化误差，强行连接容易产生长弧和碰撞；
        // 这类个别点允许保留旋转，优先保证到点精度。
        corners.push_back(report);
      }
    }
    std::sort(corners.begin(), corners.end(),
      [](const detail::CuspReport & left, const detail::CuspReport & right)
      { return left.previous_last > right.previous_last; });

    const auto footprint = _costmap_ros->getRobotFootprint();
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(
      _costmap_ros->getCostmap());
    const auto free = [&](const geometry_msgs::msg::PoseStamped & pose)
      {
        unsigned int mx = 0;
        unsigned int my = 0;
        if (!_costmap_ros->getCostmap()->worldToMap(
            pose.pose.position.x, pose.pose.position.y, mx, my))
        {
          return false;
        }
        const double cost = checker.footprintCostAtPose(
          pose.pose.position.x, pose.pose.position.y,
          tf2::getYaw(pose.pose.orientation), footprint);
        const bool unknown = cost == nav2_costmap_2d::NO_INFORMATION;
        return cost >= 0.0 && std::isfinite(cost) &&
          (unknown ? _allow_unknown : cost < nav2_costmap_2d::LETHAL_OBSTACLE);
      };

    std::size_t connected = 0;
    for (const auto & report : corners)
    {
      if (report.previous_last < 2 || report.next_first >= plan.poses.size() - 1)
      {
        continue;
      }
      const std::size_t pre = report.previous_last > 8 ? report.previous_last - 8 : 0;
      const std::size_t post = report.next_first + 8 < plan.poses.size() ?
        report.next_first + 8 : plan.poses.size() - 1;
      if (pre + 2 >= post)
      {
        continue;
      }
      const auto & start = plan.poses[pre];
      const auto & goal = plan.poses[post];

      ompl::base::ReedsSheppStateSpace space(0.5);
      auto * start_state = space.allocState()->as<ompl::base::SE2StateSpace::StateType>();
      auto * goal_state = space.allocState()->as<ompl::base::SE2StateSpace::StateType>();
      start_state->setX(start.pose.position.x);
      start_state->setY(start.pose.position.y);
      start_state->setYaw(tf2::getYaw(start.pose.orientation));
      goal_state->setX(goal.pose.position.x);
      goal_state->setY(goal.pose.position.y);
      goal_state->setYaw(tf2::getYaw(goal.pose.orientation));
      const auto reeds_shepp = space.reedsShepp(start_state, goal_state);
      RCLCPP_INFO(_logger,
        "Lattice corner connect attempt: index=%zu/%zu pre=%zu post=%zu length=%.3fm",
        report.previous_last, report.next_first, pre, post, reeds_shepp.length());
      if (!std::isfinite(reeds_shepp.length()) || reeds_shepp.length() <= 1e-4 ||
        reeds_shepp.length() > 1.8)
      {
        RCLCPP_INFO(_logger, "Lattice corner connect rejected: index=%zu reason=length",
          report.previous_last);
        space.freeState(start_state);
        space.freeState(goal_state);
        continue;
      }
      // 采样间距必须明显大于 splitFixedPath 的 rotation_distance(0.8cm)，
      // 否则圆弧上相邻点的位移会被误判成纯旋转段。
      const std::size_t steps = static_cast<std::size_t>(
        std::max(2.0, std::ceil(reeds_shepp.length() / 0.05)));
      std::vector<geometry_msgs::msg::PoseStamped> samples;
      samples.reserve(steps + 1);
      for (std::size_t step = 0; step <= steps; ++step)
      {
        auto * sample = space.allocState()->as<ompl::base::SE2StateSpace::StateType>();
        const double t = static_cast<double>(step) / static_cast<double>(steps);
        space.interpolate(start_state, goal_state, t, sample);
        geometry_msgs::msg::PoseStamped pose;
        pose.header = plan.header;
        pose.pose.position.x = sample->getX();
        pose.pose.position.y = sample->getY();
        tf2::Quaternion quaternion;
        quaternion.setRPY(0.0, 0.0, sample->getYaw());
        tf2::convert(quaternion, pose.pose.orientation);
        samples.push_back(pose);
        space.freeState(sample);
      }
      // 按欧氏距离去密，保证生成的弧段不会被 splitFixedPath 判成纯旋转。
      std::vector<geometry_msgs::msg::PoseStamped> filtered;
      filtered.reserve(samples.size());
      filtered.push_back(samples.front());
      for (std::size_t i = 1; i < samples.size(); ++i)
      {
        if (detail::fixedDistance(filtered.back(), samples[i]) >= 0.03)
        {
          filtered.push_back(samples[i]);
        }
      }
      if (filtered.size() >= 2)
      {
        samples = std::move(filtered);
      }

      nav_msgs::msg::Path candidate;
      candidate.header = plan.header;
      candidate.poses.insert(candidate.poses.end(), plan.poses.begin(), plan.poses.begin() + pre + 1);
      candidate.poses.insert(candidate.poses.end(), samples.begin() + 1, samples.end() - 1);
      candidate.poses.insert(candidate.poses.end(), plan.poses.begin() + post, plan.poses.end());
      bool valid = true;
      const char * reject_reason = nullptr;
      for (const auto & pose : candidate.poses)
      {
        if (!free(pose))
        {
          valid = false;
          reject_reason = "footprint";
          break;
        }
      }
      if (valid)
      {
        std::vector<detail::FixedSegment> segments;
        try
        {
          segments = detail::splitFixedPath(candidate, rotation_distance);
        }
        catch (const std::exception &)
        {
          valid = false;
          reject_reason = "split";
        }
        // candidate = [0..pre] + samples[1..size-2] + [post..end]
        // 只拒绝真正落在 Reeds-Shepp 生成区间的旋转段，post 之后原路径的旋转不属于本次连接。
        const std::size_t generated_first = pre + 1;
        const std::size_t generated_last = pre + samples.size() - 2;
        for (const auto & segment : segments)
        {
          if (segment.rotation && segment.last >= generated_first &&
            segment.first <= generated_last)
          {
            valid = false;
            reject_reason = "rotation";
            RCLCPP_INFO(_logger,
              "Lattice corner connect rotation detail: index=%zu rot=%zu..%zu generated=%zu..%zu",
              report.previous_last, segment.first, segment.last,
              generated_first, generated_last);
            break;
          }
        }
      }
      space.freeState(start_state);
      space.freeState(goal_state);
      if (!valid)
      {
        RCLCPP_INFO(_logger, "Lattice corner connect rejected: index=%zu reason=%s",
          report.previous_last, reject_reason ? reject_reason : "unknown");
        continue;
      }
      plan = candidate;
      ++connected;
      RCLCPP_INFO(_logger,
        "Lattice corner connect: index=%zu/%zu pre=%zu post=%zu poses=%zu length=%.3fm",
        report.previous_last, report.next_first, pre, post, plan.poses.size(),
        reeds_shepp.length());
    }
    if (connected > 0)
    {
      RCLCPP_INFO(_logger, "Lattice corner connect summary: connected=%zu poses=%zu",
        connected, plan.poses.size());
    }
  }

  void mergeTerminalRotation(nav_msgs::msg::Path & plan)
  {
    if (plan.poses.size() < 4)
    {
      return;
    }
    std::vector<detail::FixedSegment> segments;
    try
    {
      segments = detail::splitFixedPath(plan, kCuspRotationDistance);
    }
    catch (const std::exception &)
    {
      return;
    }
    if (segments.empty())
    {
      return;
    }
    const auto & tail = segments.back();
    if (!tail.rotation || tail.last + 1 != plan.poses.size() || tail.first <= 1 || tail.first >= tail.last)
    {
      return;
    }
    const auto original_directions = detail::cuspTranslationDirections(segments);
    const double shortcut = detail::fixedDistance(plan.poses[tail.first - 1], plan.poses.back());
    if (shortcut > 0.15)
    {
      RCLCPP_WARN(_logger, "Lattice terminal rotation merge skipped: shortcut=%.3fm exceeds 0.15m", shortcut);
      return;
    }
    auto candidate = plan;
    candidate.poses.erase(candidate.poses.begin() + tail.first, candidate.poses.begin() + tail.last);
    if (candidate.poses.size() < 2)
    {
      return;
    }
    std::vector<detail::FixedSegment> merged;
    try
    {
      merged = detail::splitFixedPath(candidate, kCuspRotationDistance);
    }
    catch (const std::exception &)
    {
      return;
    }
    if (detail::cuspTranslationDirections(merged) != original_directions ||
      merged.empty() || merged.back().rotation || merged.back().last + 1 != candidate.poses.size())
    {
      RCLCPP_WARN(_logger, "Lattice terminal rotation merge rejected: shortcut=%.3fm poses=%zu", shortcut, plan.poses.size());
      return;
    }
    plan = candidate;
    RCLCPP_INFO(_logger, "Lattice terminal rotation merge: removed=%zu shortcut=%.3fm poses=%zu",
      tail.last - tail.first, shortcut, plan.poses.size());
  }

  static constexpr double kCuspRotationDistance = 0.025;
};
}  // namespace nav2_regulated_modules

PLUGINLIB_EXPORT_CLASS(nav2_regulated_modules::AutonomousLatticePlanner, nav2_core::GlobalPlanner)
