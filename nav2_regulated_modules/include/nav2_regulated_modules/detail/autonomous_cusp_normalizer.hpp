// 换向点归一化：在冻结之前按"检测→分类→重写→自证"处理换向点。
// 折返型换向点两侧车头朝向被改写为同一四元数并去掉残余旋转采样；转角型换向点保留旋转段。
#ifndef NAV2_REGULATED_MODULES__DETAIL__AUTONOMOUS_CUSP_NORMALIZER_HPP_
#define NAV2_REGULATED_MODULES__DETAIL__AUTONOMOUS_CUSP_NORMALIZER_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav2_regulated_modules/detail/autonomous_fixed_path.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace nav2_regulated_modules::detail
{

// 归一化判据。rotation_distance 必须与冻结端、控制器使用同一来源。
struct CuspNormalizeOptions
{
  // 与 splitFixedPath 相同的毫米级拼接阈值。
  double rotation_distance = 0.025;
  // 折返判据：两侧运动切线相对反平行的允许误差，默认 15°，覆盖状态格 22.5° 分箱误差。
  double retrace_max_error = 0.2617993877991494;
  // 允许被消除的旋转段累计位移；超过则视为转角换向，保留旋转，避免段间出现明显断点。
  double collapse_max_drift = 0.03;
};

enum class CuspKind
{
  RETRACE,
  CORNER
};

struct CuspReport
{
  CuspKind kind = CuspKind::CORNER;
  std::size_t previous_last = 0;
  std::size_t next_first = 0;
  std::size_t rotation_first = 0;
  std::size_t rotation_last = 0;
  int previous_direction = 0;
  int next_direction = 0;
  bool has_rotation = false;
  bool applied = false;
  double previous_heading = 0.0;
  double next_heading = 0.0;
  double mismatch = 0.0;
  double reverse_error = 0.0;
  double drift = 0.0;
};

struct CuspNormalizeResult
{
  bool ok = true;
  std::string error;
  std::size_t cusps = 0;
  std::size_t retrace = 0;
  std::size_t corner = 0;
  std::vector<CuspReport> reports;
};

inline double cuspPoseYaw(const geometry_msgs::msg::PoseStamped & pose)
{
  return tf2::getYaw(pose.pose.orientation);
}

inline geometry_msgs::msg::Quaternion cuspQuaternion(const double yaw)
{
  tf2::Quaternion quaternion;
  quaternion.setRPY(0.0, 0.0, yaw);
  geometry_msgs::msg::Quaternion result;
  tf2::convert(quaternion, result);
  return result;
}

// 取段内按执行顺序首／末条真实位移边的运动切线，跳过毫米级拼接残差。
// 参数 from_end 为真表示从段末向段首回溯，用于换向点前一段。
inline bool cuspMovementTangent(
  const nav_msgs::msg::Path & path, const FixedSegment & segment,
  const double rotation_distance, const bool from_end, double & tangent)
{
  if (segment.last <= segment.first || segment.last >= path.poses.size())
  {
    return false;
  }
  if (from_end)
  {
    for (std::size_t index = segment.last; index > segment.first; --index)
    {
      if (fixedDistance(path.poses[index - 1], path.poses[index]) > rotation_distance)
      {
        tangent = std::atan2(
          path.poses[index].pose.position.y - path.poses[index - 1].pose.position.y,
          path.poses[index].pose.position.x - path.poses[index - 1].pose.position.x);
        return true;
      }
    }
    return false;
  }
  for (std::size_t index = segment.first; index + 1 <= segment.last; ++index)
  {
    if (fixedDistance(path.poses[index], path.poses[index + 1]) > rotation_distance)
    {
      tangent = std::atan2(
        path.poses[index + 1].pose.position.y - path.poses[index].pose.position.y,
        path.poses[index + 1].pose.position.x - path.poses[index].pose.position.x);
      return true;
    }
  }
  return false;
}

// 车头朝向由运动切线与行驶方向合成：倒车段的运动切线反向即车头方向。
inline double cuspCarHeading(const double tangent, const int direction)
{
  return fixedAngle(tangent + (direction < 0 ? M_PI : 0.0));
}

inline std::vector<int> cuspTranslationDirections(const std::vector<FixedSegment> & segments)
{
  std::vector<int> directions;
  directions.reserve(segments.size());
  for (const auto & segment : segments)
  {
    if (!segment.rotation)
    {
      directions.push_back(segment.direction);
    }
  }
  return directions;
}

// 重写后自证：段方向序列不变、窗口内无残留旋转段、两侧换向位姿是同一个四元数。
inline bool cuspRewriteValid(
  const nav_msgs::msg::Path & path, const CuspNormalizeOptions & options,
  const std::vector<int> & original_directions, const CuspReport & report,
  std::string & error)
{
  std::vector<FixedSegment> segments;
  try
  {
    segments = splitFixedPath(path, options.rotation_distance);
  }
  catch (const std::exception & exception)
  {
    error = exception.what();
    return false;
  }
  if (cuspTranslationDirections(segments) != original_directions)
  {
    error = "cusp rewrite changed the fixed direction sequence";
    return false;
  }
  const std::size_t window_first =
    report.has_rotation ? report.rotation_first : report.previous_last;
  const std::size_t window_last =
    report.has_rotation ? report.rotation_last : report.next_first;
  bool previous_ok = false;
  bool next_ok = false;
  for (const auto & segment : segments)
  {
    if (segment.rotation)
    {
      if (segment.first <= window_last && segment.last >= window_first)
      {
        error = "cusp rewrite left a rotation segment behind";
        return false;
      }
      continue;
    }
    if (segment.last == report.previous_last && segment.direction == report.previous_direction)
    {
      previous_ok = true;
    }
    if (segment.first == report.next_first && segment.direction == report.next_direction)
    {
      next_ok = true;
    }
  }
  if (!previous_ok || !next_ok)
  {
    error = "cusp rewrite changed the segments adjacent to the cusp";
    return false;
  }
  // 两侧位姿由同一 setRPY 写入，四元数分量必须逐位相同，不接受近似相等。
  const auto & before = path.poses[report.previous_last].pose.orientation;
  const auto & after = path.poses[report.next_first].pose.orientation;
  if (before.x != after.x || before.y != after.y || before.z != after.z || before.w != after.w)
  {
    error = "cusp headings are not bit-identical";
    return false;
  }
  if (std::abs(fixedAngle(cuspPoseYaw(path.poses[report.previous_last]) - report.previous_heading)) > 1e-9)
  {
    error = "cusp heading does not match the previous movement heading";
    return false;
  }
  return true;
}

// 归一化换向点车头朝向。折返型按前一段运动方向重写两侧 yaw；转角型或不合规情形保持原样。
// 折返型重写后自证失败时返回 ok=false，由调用方决定是否拒绝整条路径。
inline CuspNormalizeResult normalizeCuspHeadings(
  nav_msgs::msg::Path & path,
  const CuspNormalizeOptions & options = CuspNormalizeOptions())
{
  CuspNormalizeResult result;
  if (!(options.rotation_distance > 0.0) || !(options.retrace_max_error > 0.0) ||
    options.retrace_max_error >= M_PI || !(options.collapse_max_drift >= 0.0))
  {
    result.ok = false;
    result.error = "cusp normalize options are invalid";
    return result;
  }
  if (path.poses.size() < 4)
  {
    return result;
  }
  std::vector<FixedSegment> segments;
  try
  {
    segments = splitFixedPath(path, options.rotation_distance);
  }
  catch (const std::exception & exception)
  {
    result.ok = false;
    result.error = exception.what();
    return result;
  }
  const auto original_directions = cuspTranslationDirections(segments);
  if (original_directions.size() < 2)
  {
    return result;
  }
  // 逐段向后扫描。重写只改换向点附近的 yaw 或把毫米级旋转采样归零，
  // 不改变更早段的首末索引，因此无需重建 segments。
  for (std::size_t index = 0; index + 1 < segments.size(); ++index)
  {
    const auto & previous = segments[index];
    if (previous.rotation)
    {
      continue;
    }
    std::size_t next_index = index + 1;
    const bool has_rotation = segments[next_index].rotation;
    if (has_rotation)
    {
      if (next_index + 1 >= segments.size())
      {
        break;
      }
      ++next_index;
    }
    const auto & next = segments[next_index];
    if (next.rotation || previous.direction * next.direction >= 0)
    {
      continue;
    }
    CuspReport report;
    report.previous_last = previous.last;
    report.next_first = next.first;
    report.previous_direction = previous.direction;
    report.next_direction = next.direction;
    report.has_rotation = has_rotation;
    if (has_rotation)
    {
      report.rotation_first = segments[index + 1].first;
      report.rotation_last = segments[index + 1].last;
    }
    ++result.cusps;
    double previous_tangent = 0.0;
    double next_tangent = 0.0;
    if (!cuspMovementTangent(path, previous, options.rotation_distance, true, previous_tangent) ||
      !cuspMovementTangent(path, next, options.rotation_distance, false, next_tangent))
    {
      report.kind = CuspKind::CORNER;
      ++result.corner;
      result.reports.push_back(report);
      continue;
    }
    report.previous_heading = cuspCarHeading(previous_tangent, previous.direction);
    report.next_heading = cuspCarHeading(next_tangent, next.direction);
    report.mismatch = fixedAngle(report.next_heading - report.previous_heading);
    // 两侧运动切线是否共线反向：只有这种换向点在物理上可以做到同车头朝向。
    report.reverse_error = fixedAngle(next_tangent - previous_tangent - M_PI);
    if (has_rotation)
    {
      for (std::size_t pose_index = report.rotation_first;
        pose_index < report.rotation_last; ++pose_index)
      {
        report.drift += fixedDistance(path.poses[pose_index], path.poses[pose_index + 1]);
      }
    }
    if (std::abs(report.reverse_error) > options.retrace_max_error ||
      report.drift > options.collapse_max_drift)
    {
      report.kind = CuspKind::CORNER;
      ++result.corner;
      result.reports.push_back(report);
      continue;
    }
    report.kind = CuspKind::RETRACE;
    // 统一车头朝向取前一运动段的真实切线，两侧写入同一个四元数。
    const auto common = cuspQuaternion(report.previous_heading);
    auto candidate = path;
    const std::size_t rewrite_first =
      has_rotation ? report.rotation_first : report.previous_last;
    const std::size_t rewrite_last =
      has_rotation ? report.rotation_last : report.next_first;
    bool changed = false;
    const auto rewrite = [&](const std::size_t pose_index)
      {
        const auto & current = candidate.poses[pose_index].pose.orientation;
        if (current.x != common.x || current.y != common.y ||
          current.z != common.z || current.w != common.w)
        {
          changed = true;
        }
        candidate.poses[pose_index].pose.orientation = common;
      };
    for (std::size_t pose_index = rewrite_first; pose_index <= rewrite_last; ++pose_index)
    {
      rewrite(pose_index);
    }
    rewrite(report.previous_last);
    rewrite(report.next_first);
    std::string error;
    if (!cuspRewriteValid(candidate, options, original_directions, report, error))
    {
      result.ok = false;
      result.error = error;
      result.reports.push_back(report);
      return result;
    }
    if (changed)
    {
      path = candidate;
    }
    // 已经是合规折返点时不再计数为改写，保证二次归一化幂等。
    report.applied = changed;
    ++result.retrace;
    result.reports.push_back(report);
  }
  return result;
}
}  // namespace nav2_regulated_modules::detail
#endif  // NAV2_REGULATED_MODULES__DETAIL__AUTONOMOUS_CUSP_NORMALIZER_HPP_
