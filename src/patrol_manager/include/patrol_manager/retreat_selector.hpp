#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

namespace patrol {

struct Point2D {
  double x{0.0};
  double y{0.0};
};

struct Pose2D {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct RetreatConfig {
  std::vector<Point2D> safe_points;
  Point2D fallback{1.0, 1.0};
  // 策略 1（多安全点选后方）：最小安全距离与后向余弦门槛（cos(104°) ≈ -0.25）
  double min_safe_point_dist_m{0.50};
  double min_rear_cos{0.25};
  // 策略 2（车尾反方向动态退避）：需后向激光净空校验
  bool enable_dynamic_retreat{true};
  double dynamic_retreat_dist_m{0.90};
  double min_dynamic_retreat_m{0.35};
  double rear_clearance_margin_m{0.35};
  // 策略 3（放宽距离的后方安全点兜底）：避免在后向空间受限时误选障碍物前方的点
  double relaxed_safe_min_dist_m{0.15};
};

enum class RetreatStrategy {
  RearSafePoint,
  DynamicBackward,
  RelaxedRearSafePoint,
  FallbackFixed,
};

struct RetreatChoice {
  Point2D target;
  RetreatStrategy strategy{RetreatStrategy::FallbackFixed};
  double distance_m{0.0};
};

inline const char *retreat_strategy_name(RetreatStrategy strategy) {
  switch (strategy) {
    case RetreatStrategy::RearSafePoint:
      return "rear_safe_point";
    case RetreatStrategy::DynamicBackward:
      return "dynamic_backward";
    case RetreatStrategy::RelaxedRearSafePoint:
      return "relaxed_rear_safe_point";
    case RetreatStrategy::FallbackFixed:
      return "fallback_fixed";
  }
  return "unknown";
}

// 综合「1. 多候选安全点选车后方 + 2. 车尾反方向动态退避(带后向激光净空校验) + 3. 兜底」选择撤离点。
// 与 ROS2 通信层解耦，便于直接单元测试。
inline RetreatChoice select_retreat_target(
  const RetreatConfig &cfg,
  const std::optional<Pose2D> &pose,
  std::optional<double> rear_min_dist_m) {
  auto finite_point = [](const Point2D &p) {
    return std::isfinite(p.x) && std::isfinite(p.y);
  };
  auto finite_pose = [](const Pose2D &p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw);
  };

  if (!pose || !finite_pose(*pose)) {
    return {cfg.fallback, RetreatStrategy::FallbackFixed, 0.0};
  }

  const double fx = std::cos(pose->yaw);
  const double fy = std::sin(pose->yaw);

  // 策略 1：优先从候选安全点中选位于车后方且距离 >= min_safe_point_dist_m 的最近安全点
  bool found_rear_safe = false;
  Point2D best_rear_safe{};
  double best_rear_dist = std::numeric_limits<double>::infinity();
  for (const auto &p : cfg.safe_points) {
    if (!finite_point(p)) {
      continue;
    }
    const double dx = p.x - pose->x;
    const double dy = p.y - pose->y;
    const double dist = std::hypot(dx, dy);
    if (dist < cfg.min_safe_point_dist_m) {
      continue;
    }
    const double forward_proj = dx * fx + dy * fy;
    if (forward_proj >= -cfg.min_rear_cos * dist) {
      continue;
    }
    if (dist < best_rear_dist) {
      best_rear_dist = dist;
      best_rear_safe = p;
      found_rear_safe = true;
    }
  }
  if (found_rear_safe) {
    return {best_rear_safe, RetreatStrategy::RearSafePoint, best_rear_dist};
  }

  // 策略 2：无合适后方安全点时，结合后向激光最小净空动态计算车尾反方向退避点
  if (cfg.enable_dynamic_retreat && rear_min_dist_m &&
      std::isfinite(*rear_min_dist_m) && *rear_min_dist_m > 0.0) {
    const double available = *rear_min_dist_m - cfg.rear_clearance_margin_m;
    if (available >= cfg.min_dynamic_retreat_m && cfg.dynamic_retreat_dist_m > 0.0) {
      const double step = std::min(cfg.dynamic_retreat_dist_m, available);
      const Point2D dynamic_target{
        pose->x - step * fx,
        pose->y - step * fy,
      };
      if (finite_point(dynamic_target)) {
        return {dynamic_target, RetreatStrategy::DynamicBackward, step};
      }
    }
  }

  // 兜底 1：若后向激光空间不足以动态退避，但存在较近的后半平面安全点，仍选后方而非障碍前方
  bool found_relaxed = false;
  Point2D best_relaxed{};
  double best_relaxed_dist = std::numeric_limits<double>::infinity();
  for (const auto &p : cfg.safe_points) {
    if (!finite_point(p)) {
      continue;
    }
    const double dx = p.x - pose->x;
    const double dy = p.y - pose->y;
    const double dist = std::hypot(dx, dy);
    if (dist < cfg.relaxed_safe_min_dist_m) {
      continue;
    }
    const double forward_proj = dx * fx + dy * fy;
    if (forward_proj >= 0.0) {
      continue;
    }
    if (dist < best_relaxed_dist) {
      best_relaxed_dist = dist;
      best_relaxed = p;
      found_relaxed = true;
    }
  }
  if (found_relaxed) {
    return {best_relaxed, RetreatStrategy::RelaxedRearSafePoint, best_relaxed_dist};
  }

  // 兜底 2：静态默认撤离点
  const double fallback_dist = finite_point(cfg.fallback)
    ? std::hypot(cfg.fallback.x - pose->x, cfg.fallback.y - pose->y)
    : 0.0;
  return {cfg.fallback, RetreatStrategy::FallbackFixed, fallback_dist};
}

} // namespace patrol
