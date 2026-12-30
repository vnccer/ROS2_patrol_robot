#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "patrol_safety/guard_policy.hpp"

static unsigned checks = 0;

static void check(bool ok, const char *message) {
  ++checks;
  if (!ok) {
    throw std::runtime_error(message);
  }
}

static void near(double value, double expected, const char *message) {
  check(std::abs(value - expected) < 1e-9, message);
}

static void expect_cmd(
  const patrol_safety::VelocityCommand &cmd, double linear, double angular, const char *message) {
  near(cmd.linear, linear, message);
  near(cmd.angular, angular, message);
}

static void prime_healthy(
  patrol_safety::GuardPolicy &policy, double now = 10.0, double v = 0.2, double w = 0.5) {
  policy.permit(true, now);
  policy.mark_odom(now);
  policy.mark_scan(now);
  policy.velocity(v, w, now);
}

int main() {
  try {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    // 1. 非法限幅或超时参数必须被构造函数拒绝
    {
      const double cases[][3] = {
        {0.0, 1.0, 0.5},
        {-0.1, 1.0, 0.5},
        {0.26, 0.0, 0.5},
        {0.26, -1.0, 0.5},
        {0.26, 1.0, 0.0},
        {0.26, 1.0, -0.5},
        {nan, 1.0, 0.5},
        {0.26, inf, 0.5},
        {0.26, 1.0, -inf},
      };
      for (const auto &c : cases) {
        bool threw = false;
        try {
          patrol_safety::GuardPolicy bad(c[0], c[1], c[2]);
          (void)bad;
        } catch (const std::invalid_argument &) {
          threw = true;
        }
        check(threw, "invalid guard limits must throw std::invalid_argument");
      }
    }

    // 2. 默认停机，直到 4 路输入（许可、速度、里程计、激光）全部新鲜才放行
    {
      patrol_safety::GuardPolicy p(0.26, 1.0, 0.5);
      expect_cmd(p.output(10.0), 0.0, 0.0, "default stopped with no inputs");

      p.permit(true, 10.0);
      expect_cmd(p.output(10.0), 0.0, 0.0, "stopped with only permit");

      p.velocity(0.2, 0.4, 10.0);
      expect_cmd(p.output(10.0), 0.0, 0.0, "stopped without odom and scan");

      p.mark_odom(10.0);
      expect_cmd(p.output(10.0), 0.0, 0.0, "stopped without scan");

      p.mark_scan(10.0);
      expect_cmd(p.output(10.0), 0.2, 0.4, "allowed once all 4 channels are fresh");
    }

    // 3. 正反向线速度与角速度限幅
    {
      patrol_safety::GuardPolicy p(0.38, 1.45, 0.8);
      prime_healthy(p, 10.0, 0.9, -2.5);
      expect_cmd(p.output(10.2), 0.38, -1.45, "clamp positive linear and negative angular");

      p.velocity(-0.9, 2.5, 10.3);
      expect_cmd(p.output(10.4), -0.38, 1.45, "clamp negative linear and positive angular");

      p.velocity(-0.12, 0.33, 10.4);
      expect_cmd(p.output(10.45), -0.12, 0.33, "preserve in-range command");
    }

    // 4. 精确超时边界仍放行；任意单一通道超时立即刹停
    {
      patrol_safety::GuardPolicy p(0.26, 1.0, 0.5);
      prime_healthy(p, 10.0, 0.2, 0.5);
      expect_cmd(p.output(10.5), 0.2, 0.5, "exact timeout boundary still passes");

      // 4a. 仅 command 超时
      {
        patrol_safety::GuardPolicy q(0.26, 1.0, 0.5);
        prime_healthy(q, 10.0, 0.2, 0.5);
        q.permit(true, 10.6);
        q.mark_odom(10.6);
        q.mark_scan(10.6);
        expect_cmd(q.output(10.6), 0.0, 0.0, "stale command stops robot");
      }

      // 4b. 仅 permit 超时
      {
        patrol_safety::GuardPolicy q(0.26, 1.0, 0.5);
        prime_healthy(q, 10.0, 0.2, 0.5);
        q.velocity(0.2, 0.5, 10.6);
        q.mark_odom(10.6);
        q.mark_scan(10.6);
        expect_cmd(q.output(10.6), 0.0, 0.0, "stale permit stops robot");
      }

      // 4c. 仅 odom 超时
      {
        patrol_safety::GuardPolicy q(0.26, 1.0, 0.5);
        prime_healthy(q, 10.0, 0.2, 0.5);
        q.permit(true, 10.6);
        q.velocity(0.2, 0.5, 10.6);
        q.mark_scan(10.6);
        expect_cmd(q.output(10.6), 0.0, 0.0, "stale odom stops robot");
      }

      // 4d. 仅 scan 超时
      {
        patrol_safety::GuardPolicy q(0.26, 1.0, 0.5);
        prime_healthy(q, 10.0, 0.2, 0.5);
        q.permit(true, 10.6);
        q.velocity(0.2, 0.5, 10.6);
        q.mark_odom(10.6);
        expect_cmd(q.output(10.6), 0.0, 0.0, "stale scan stops robot");
      }
    }

    // 5. 撤销许可立即停机并清旧速度；重授权不重放历史速度；持续心跳保留当前速度
    {
      patrol_safety::GuardPolicy p(0.26, 1.0, 0.5);
      prime_healthy(p, 10.0, 0.2, 0.4);
      expect_cmd(p.output(10.1), 0.2, 0.4, "healthy before heartbeat");

      // 持续 permit(true) 心跳不应清掉当前有效速度
      p.permit(true, 10.15);
      expect_cmd(p.output(10.15), 0.2, 0.4, "permit heartbeat preserves valid command");

      // 撤销许可立即刹停并失效缓存速度
      p.permit(false, 10.2);
      expect_cmd(p.output(10.2), 0.0, 0.0, "permit revocation stops immediately");

      // 禁止期间收到的速度必须丢弃
      p.velocity(0.2, 0.4, 10.25);
      p.permit(true, 10.3);
      expect_cmd(p.output(10.3), 0.0, 0.0, "re-grant must not replay stale command");

      // 重新授权后收到新速度才恢复放行
      p.velocity(0.15, -0.3, 10.35);
      expect_cmd(p.output(10.35), 0.15, -0.3, "fresh command after re-grant works");
    }

    // 6. 非有限速度（NaN / +inf / -inf）立即失效指令并刹停
    {
      const std::pair<double, double> bad_cmds[] = {
        {nan, 0.0},
        {0.1, nan},
        {inf, 0.0},
        {0.0, -inf},
      };
      for (const auto &[bad_v, bad_w] : bad_cmds) {
        patrol_safety::GuardPolicy p(0.26, 1.0, 0.5);
        prime_healthy(p, 10.0, 0.2, 0.3);
        expect_cmd(p.output(10.1), 0.2, 0.3, "healthy before non-finite velocity");

        p.velocity(bad_v, bad_w, 10.2);
        expect_cmd(p.output(10.2), 0.0, 0.0, "non-finite velocity invalidates command");
      }
    }

    // 7. 非有限时间戳必须 fail-safe（不得误放行或破坏有效时间戳）
    {
      patrol_safety::GuardPolicy p(0.26, 1.0, 0.5);
      prime_healthy(p, 10.0, 0.2, 0.3);
      expect_cmd(p.output(nan), 0.0, 0.0, "NaN output time must stop");
      expect_cmd(p.output(inf), 0.0, 0.0, "+inf output time must stop");
      expect_cmd(p.output(-inf), 0.0, 0.0, "-inf output time must stop");

      // mark_odom / mark_scan 忽略非有限时间戳，不破坏健康状态
      p.mark_odom(nan);
      p.mark_scan(inf);
      expect_cmd(p.output(10.1), 0.2, 0.3, "non-finite sensor stamp ignored");

      // velocity 传入非有限时间应使指令失效
      p.velocity(0.1, 0.1, nan);
      expect_cmd(p.output(10.1), 0.0, 0.0, "non-finite velocity stamp invalidates command");

      // permit 传入非有限时间应立即撤回放行
      prime_healthy(p, 11.0, 0.2, 0.3);
      p.permit(true, nan);
      check(!p.permitted(), "non-finite permit stamp revokes permission");
      expect_cmd(p.output(11.0), 0.0, 0.0, "non-finite permit stamp stops robot");
    }

    // 8. 里程计合法性校验
    {
      check(patrol_safety::is_valid_odometry(1.0, -2.0, 0.0, 0.0, 0.0, 1.0),
            "unit quaternion odom valid");
      check(patrol_safety::is_valid_odometry(0.0, 0.0, 0.0, 0.0, 0.707, 0.707),
            "rotated unit quaternion odom valid");
      check(!patrol_safety::is_valid_odometry(nan, 0.0, 0.0, 0.0, 0.0, 1.0),
            "NaN position x rejected");
      check(!patrol_safety::is_valid_odometry(0.0, inf, 0.0, 0.0, 0.0, 1.0),
            "inf position y rejected");
      check(!patrol_safety::is_valid_odometry(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            "zero quaternion rejected");
      check(!patrol_safety::is_valid_odometry(0.0, 0.0, 0.5, 0.5, 0.0, 0.0),
            "norm == 0.5 exact boundary rejected");
      check(!patrol_safety::is_valid_odometry(0.0, 0.0, 1.0, 0.5, 0.5, 0.0),
            "norm == 1.5 exact boundary rejected");
      check(!patrol_safety::is_valid_odometry(0.0, 0.0, 0.0, 0.0, nan, 1.0),
            "NaN quaternion rejected");
    }

    // 9. 激光帧合法性校验
    {
      const float fnan = std::numeric_limits<float>::quiet_NaN();
      const float finf = std::numeric_limits<float>::infinity();

      check(!patrol_safety::has_valid_scan({}, 0.1f, 10.0f), "empty scan rejected");
      check(patrol_safety::has_valid_scan({0.1f}, 0.1f, 10.0f), "range_min boundary accepted");
      check(patrol_safety::has_valid_scan({10.0f}, 0.1f, 10.0f), "range_max boundary accepted");
      check(patrol_safety::has_valid_scan({fnan, -finf, 0.05f, 12.0f, 1.5f}, 0.1f, 10.0f),
            "single valid finite ray accepted");
      check(patrol_safety::has_valid_scan({fnan, finf}, 0.1f, 10.0f),
            "positive inf clear ray accepted");
      check(!patrol_safety::has_valid_scan({fnan, -finf, 0.05f, 12.0f}, 0.1f, 10.0f),
            "all invalid/out-of-range rays rejected");
      check(patrol_safety::has_valid_scan({25.0f}, 0.1f, 0.0f),
            "unset range_max <= range_min falls back to >= range_min");
      check(!patrol_safety::has_valid_scan({0.05f}, 0.1f, 0.0f),
            "below range_min still rejected when range_max unset");
      check(patrol_safety::has_valid_scan({finf}, fnan, fnan),
            "positive inf still accepted even if range bounds are NaN");
    }

    std::cout << "PASS: " << checks << " guard policy checks\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
