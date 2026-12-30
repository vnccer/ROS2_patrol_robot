#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace patrol_safety {

struct VelocityCommand {
  double linear{0.0};
  double angular{0.0};
};

// 校验里程计位置有限且四元数模长平方在合理范围内（防 NaN/零四元数）。
inline bool is_valid_odometry(
  double px, double py, double qx, double qy, double qz, double qw) {
  const double norm = qx * qx + qy * qy + qz * qz + qw * qw;
  return std::isfinite(px) && std::isfinite(py) && std::isfinite(norm) &&
         norm > 0.5 && norm < 1.5;
}

// 校验激光帧至少包含一根有效测距或正向无穷远（空旷）光束。
inline bool has_valid_scan(
  const std::vector<float> &ranges, float range_min, float range_max) {
  if (ranges.empty()) {
    return false;
  }
  const bool has_max = std::isfinite(range_max) && range_max > range_min;
  for (float x : ranges) {
    if ((std::isfinite(x) && x >= range_min && (!has_max || x <= range_max)) ||
        (std::isinf(x) && x > 0.0f)) {
      return true;
    }
  }
  return false;
}

// 纯 C++17 运动安全看门狗策略：无 ROS2 依赖，便于独立单元测试。
class GuardPolicy {
public:
  static constexpr double kUnset = -std::numeric_limits<double>::infinity();

  explicit GuardPolicy(
    double max_linear = 0.26, double max_angular = 1.0, double timeout = 0.5)
    : max_linear_(max_linear), max_angular_(max_angular), timeout_(timeout) {
    if (!std::isfinite(max_linear_) || max_linear_ <= 0.0 ||
        !std::isfinite(max_angular_) || max_angular_ <= 0.0 ||
        !std::isfinite(timeout_) || timeout_ <= 0.0) {
      throw std::invalid_argument("guard limits must be finite and positive");
    }
  }

  void permit(bool value, double now) {
    // 撤销许可或由禁止重新切回放行时，清空旧速度缓存，防止恢复瞬间重放历史速度。
    if (!value || !permitted_) {
      command_at_ = kUnset;
    }
    if (!std::isfinite(now)) {
      permitted_ = false;
      permit_at_ = kUnset;
      command_at_ = kUnset;
      return;
    }
    permitted_ = value;
    permit_at_ = now;
  }

  void velocity(double linear, double angular, double now) {
    if (!permitted_ || !std::isfinite(linear) || !std::isfinite(angular) ||
        !std::isfinite(now)) {
      command_at_ = kUnset;
      return;
    }
    command_ = {linear, angular};
    command_at_ = now;
  }

  void mark_odom(double now) {
    if (std::isfinite(now)) {
      odom_at_ = now;
    }
  }

  void mark_scan(double now) {
    if (std::isfinite(now)) {
      scan_at_ = now;
    }
  }

  VelocityCommand output(double now) const {
    if (!permitted_ || !std::isfinite(now) ||
        is_stale(command_at_, now) || is_stale(permit_at_, now) ||
        is_stale(odom_at_, now) || is_stale(scan_at_, now)) {
      return {0.0, 0.0};
    }
    return {
      std::clamp(command_.linear, -max_linear_, max_linear_),
      std::clamp(command_.angular, -max_angular_, max_angular_),
    };
  }

  double max_linear() const { return max_linear_; }
  double max_angular() const { return max_angular_; }
  double timeout() const { return timeout_; }
  bool permitted() const { return permitted_; }
  double command_at() const { return command_at_; }
  double permit_at() const { return permit_at_; }
  double odom_at() const { return odom_at_; }
  double scan_at() const { return scan_at_; }

private:
  bool is_stale(double timestamp, double now) const {
    return !std::isfinite(timestamp) || (now - timestamp > timeout_);
  }

  double max_linear_{0.26};
  double max_angular_{1.0};
  double timeout_{0.5};
  VelocityCommand command_{0.0, 0.0};
  double command_at_{kUnset};
  double permit_at_{kUnset};
  double odom_at_{kUnset};
  double scan_at_{kUnset};
  bool permitted_{false};
};

} // namespace patrol_safety
