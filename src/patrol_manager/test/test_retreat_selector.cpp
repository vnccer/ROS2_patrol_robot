#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "patrol_manager/retreat_selector.hpp"

static unsigned checks = 0;

static void check(bool ok, const char *message) {
  ++checks;
  if (!ok) {
    throw std::runtime_error(message);
  }
}

static void near(double value, double expected, const char *message) {
  check(std::abs(value - expected) < 1e-6, message);
}

int main() {
  try {
    patrol::RetreatConfig cfg;
    cfg.safe_points = {{-1.09, 0.02}, {2.80, -0.44}};
    cfg.fallback = {-1.09, 0.02};
    cfg.min_safe_point_dist_m = 0.50;
    cfg.min_rear_cos = 0.25;
    cfg.enable_dynamic_retreat = true;
    cfg.dynamic_retreat_dist_m = 0.90;
    cfg.min_dynamic_retreat_m = 0.35;
    cfg.rear_clearance_margin_m = 0.35;

    // 1. 去程（朝 +x）在过道中部遇障：应选择背后的左端点 1
    {
      const auto c = patrol::select_retreat_target(cfg, patrol::Pose2D{0.80, -0.05, 0.0}, 1.80);
      check(c.strategy == patrol::RetreatStrategy::RearSafePoint,
            "outgoing corridor should pick rear safe point");
      near(c.target.x, -1.09, "outgoing retreat x should be point 1");
      near(c.target.y, 0.02, "outgoing retreat y should be point 1");
    }

    // 2. 返程（朝 -x，模拟原日志 patrol/5 场景）遇障：应选择背后的右端点 4，而非障碍前方的点 1
    {
      const auto c = patrol::select_retreat_target(cfg, patrol::Pose2D{0.65, -0.05, 3.05}, 2.10);
      check(c.strategy == patrol::RetreatStrategy::RearSafePoint,
            "return corridor should pick rear safe point");
      near(c.target.x, 2.80, "return retreat x should be point 4");
      near(c.target.y, -0.44, "return retreat y should be point 4");
    }

    // 3. 多个后方安全点时应选最近的后方安全点
    {
      auto multi_cfg = cfg;
      multi_cfg.safe_points = {{-2.50, 0.0}, {-0.50, 0.0}, {3.00, 0.0}};
      const auto c = patrol::select_retreat_target(multi_cfg, patrol::Pose2D{1.0, 0.0, 0.0}, 2.0);
      check(c.strategy == patrol::RetreatStrategy::RearSafePoint,
            "multiple rear points should pick RearSafePoint");
      near(c.target.x, -0.50, "should pick nearest rear safe point");
    }

    // 4. 刚离开左端（距点 1 仅 0.25 m < 0.50 m）且后向激光净空充足：启用策略 2 动态后退
    {
      const auto c = patrol::select_retreat_target(cfg, patrol::Pose2D{-0.84, 0.02, 0.0}, 1.50);
      check(c.strategy == patrol::RetreatStrategy::DynamicBackward,
            "near end with rear clearance should use dynamic backward");
      near(c.target.x, -1.74, "dynamic backward should step 0.90 m behind");
      near(c.target.y, 0.02, "dynamic backward y stays aligned");
      near(c.distance_m, 0.90, "dynamic backward distance equals configured target");
    }

    // 5. 后向激光净空有限（0.95 m）：退避距离应被夹紧为 0.95 - 0.35 = 0.60 m，防撞后墙
    {
      patrol::RetreatConfig dyn_only = cfg;
      dyn_only.safe_points.clear();
      const auto c = patrol::select_retreat_target(dyn_only, patrol::Pose2D{1.0, 0.0, 0.0}, 0.95);
      check(c.strategy == patrol::RetreatStrategy::DynamicBackward,
            "clamped dynamic backward should still succeed");
      near(c.target.x, 0.40, "dynamic backward clamped to rear_min - margin");
      near(c.distance_m, 0.60, "clamped retreat distance is 0.60 m");
    }

    // 6. 刚离开左端且后墙很近（rear_min=0.50 -> 可退 0.15 < 0.35）：拒绝撞墙动态退避，兜底选较近的后方安全点 1
    {
      const auto c = patrol::select_retreat_target(cfg, patrol::Pose2D{-0.80, 0.02, 0.0}, 0.50);
      check(c.strategy == patrol::RetreatStrategy::RelaxedRearSafePoint,
            "tight rear wall should fall back to relaxed rear safe point");
      near(c.target.x, -1.09, "relaxed rear safe point picks point 1");
    }

    // 7. 正侧方安全点（90°）不应被策略 1 误判为后方安全点
    {
      patrol::RetreatConfig side_cfg = cfg;
      side_cfg.safe_points = {{1.0, 2.0}};
      const auto c = patrol::select_retreat_target(side_cfg, patrol::Pose2D{1.0, 0.0, 0.0}, 1.20);
      check(c.strategy == patrol::RetreatStrategy::DynamicBackward,
            "perpendicular safe point should not satisfy rear cone");
      near(c.target.x, 0.15, "falls through to dynamic backward (1.20 - 0.35 = 0.85 m)");
    }

    // 8. TF 位姿不可用或为 NaN 时回退静态默认撤离点
    {
      const auto c1 = patrol::select_retreat_target(cfg, std::nullopt, 2.0);
      check(c1.strategy == patrol::RetreatStrategy::FallbackFixed,
            "missing pose should use fallback");
      near(c1.target.x, -1.09, "fallback x matches config");

      const double nan = std::numeric_limits<double>::quiet_NaN();
      const auto c2 = patrol::select_retreat_target(cfg, patrol::Pose2D{nan, 0.0, 0.0}, 2.0);
      check(c2.strategy == patrol::RetreatStrategy::FallbackFixed,
            "nonfinite pose should use fallback");
    }

    // 9. 无后向有效激光读数且无后方安全点时，不盲目动态退避，回退静态撤离点
    {
      patrol::RetreatConfig empty_cfg = cfg;
      empty_cfg.safe_points.clear();
      const auto c = patrol::select_retreat_target(empty_cfg, patrol::Pose2D{0.0, 0.0, 0.0}, std::nullopt);
      check(c.strategy == patrol::RetreatStrategy::FallbackFixed,
            "missing rear scan must not trigger blind dynamic retreat");
    }

    // 10. 负值 min_rear_cos 会被钳位到 0，不会误选车前方的安全点
    {
      patrol::RetreatConfig neg_cfg = cfg;
      neg_cfg.safe_points = {{2.0, 0.0}};
      neg_cfg.min_rear_cos = -0.50;
      const auto c = patrol::select_retreat_target(neg_cfg, patrol::Pose2D{0.0, 0.0, 0.0}, 1.50);
      check(c.strategy == patrol::RetreatStrategy::DynamicBackward,
            "negative min_rear_cos must not select front safe point");
    }

    std::cout << "PASS: " << checks << " retreat selector checks\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
