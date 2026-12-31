#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

#include "patrol_manager/system_diagnostics.hpp"

static unsigned checks = 0;

static void check(bool ok, const char *message) {
  ++checks;
  if (!ok) {
    throw std::runtime_error(message);
  }
}

static void near(double value, double expected, const char *message) {
  check(std::abs(value - expected) < 1e-3, message);
}

int main() {
  try {
    // 1. 解析 /proc/self/status VmRSS 与 /proc/meminfo 内存占用率
    {
      const std::string status_sample =
        "Name:\tmission_manager\n"
        "State:\tS (sleeping)\n"
        "VmPeak:\t  500000 kB\n"
        "VmRSS:\t   30720 kB\n"
        "Threads:\t11\n";
      const auto rss = patrol::parse_proc_rss_mb(status_sample);
      check(rss.has_value(), "VmRSS parsed from status text");
      near(*rss, 30.0, "30720 kB equals 30.0 MB");

      check(!patrol::parse_proc_rss_mb("Name:\tfoo\n").has_value(), "missing VmRSS returns nullopt");

      const std::string mem_sample =
        "MemTotal:       10000000 kB\n"
        "MemFree:         1000000 kB\n"
        "MemAvailable:    2500000 kB\n";
      const auto pct = patrol::parse_meminfo_used_pct(mem_sample);
      check(pct.has_value(), "meminfo usage parsed");
      near(*pct, 75.0, "75% memory usage computed accurately");

      check(!patrol::parse_meminfo_used_pct("MemTotal: 0 kB\nMemAvailable: 0 kB\n").has_value(),
            "zero MemTotal returns nullopt");
    }

    // 2. mission_state 诊断级别评估
    {
      patrol::MissionDiagInput in;
      in.state = "PATROLLING";
      in.active_id = "patrol/0";
      in.max_queue = 64;
      in.max_ids = 10000;
      auto r = patrol::evaluate_mission_diagnostics(in);
      check(r.level == patrol::DiagLevel::Ok, "normal patrolling is OK");

      in.paused = true;
      in.state = "PAUSED";
      r = patrol::evaluate_mission_diagnostics(in);
      check(r.level == patrol::DiagLevel::Warn, "paused mission reports WARN");

      in.paused = false;
      in.state = "PATROLLING";
      in.queue_size = 52; // >= 80% of 64
      r = patrol::evaluate_mission_diagnostics(in);
      check(r.level == patrol::DiagLevel::Warn, "queue >= 80% reports WARN");

      in.queue_size = 0;
      in.audit_dropped = 3;
      r = patrol::evaluate_mission_diagnostics(in);
      check(r.level == patrol::DiagLevel::Warn, "audit dropped records reports WARN");

      in.audit_healthy = false;
      r = patrol::evaluate_mission_diagnostics(in);
      check(r.level == patrol::DiagLevel::Error, "unhealthy audit log reports ERROR");

      in.audit_healthy = true;
      in.fault = "odometry timeout";
      in.state = "FAULT";
      r = patrol::evaluate_mission_diagnostics(in);
      check(r.level == patrol::DiagLevel::Error && r.message.find("odometry timeout") != std::string::npos,
            "latched fault reports ERROR with fault reason");
    }

    // 3. nav_and_sensors 诊断级别评估
    {
      patrol::SensorNavDiagInput in;
      auto r = patrol::evaluate_sensor_nav_diagnostics(in);
      check(r.level == patrol::DiagLevel::Stale, "startup before odom/nav is STALE");

      in.nav_ready = true;
      in.lifecycle_active = true;
      in.action_server_ready = true;
      r = patrol::evaluate_sensor_nav_diagnostics(in);
      check(r.level == patrol::DiagLevel::Error, "nav ready without odom is ERROR");

      in.seen_odom = true;
      in.odom_age_sec = 0.05;
      in.odom_timeout_sec = 1.0;
      in.odom_hz = 20.0;
      r = patrol::evaluate_sensor_nav_diagnostics(in);
      check(r.level == patrol::DiagLevel::Ok, "fresh odom and active nav is OK");

      in.odom_age_sec = 0.7;
      r = patrol::evaluate_sensor_nav_diagnostics(in);
      check(r.level == patrol::DiagLevel::Warn, "odom age >= 60% timeout reports WARN");

      in.odom_age_sec = 1.1;
      r = patrol::evaluate_sensor_nav_diagnostics(in);
      check(r.level == patrol::DiagLevel::Error, "odom timeout reports ERROR");

      in.odom_age_sec = 0.05;
      in.nav_ready = false;
      r = patrol::evaluate_sensor_nav_diagnostics(in);
      check(r.level == patrol::DiagLevel::Error, "lost nav reports ERROR");
    }

    // 4. host_resources 阈值分级评估与本机实时采样
    {
      patrol::HostDiagInput in;
      in.process_rss_mb = 29.5;
      in.mem_used_pct = 45.0;
      in.disk_used_pct = 50.0;
      in.disk_free_mb = 20480.0;
      in.cpu_temp_c = 55.0;
      in.load_avg_1m = 0.8;
      auto r = patrol::evaluate_host_diagnostics(in);
      check(r.level == patrol::DiagLevel::Ok, "nominal host resources are OK");

      in.disk_used_pct = 88.0;
      r = patrol::evaluate_host_diagnostics(in);
      check(r.level == patrol::DiagLevel::Warn && r.message.find("disk=88.0%") != std::string::npos,
            "disk 88% triggers WARN");

      in.cpu_temp_c = 86.5;
      r = patrol::evaluate_host_diagnostics(in);
      check(r.level == patrol::DiagLevel::Error && r.message.find("cpu_temp=86.5C") != std::string::npos,
            "high CPU temp escalates WARN to ERROR");

      // 真实读取当前 Linux 进程与根分区信息，验证无异常且返回合理范围
      const auto live = patrol::sample_host_diagnostics("/");
      check(live.process_rss_mb.has_value() && *live.process_rss_mb > 0.0,
            "live /proc/self/status RSS readable");
      check(live.mem_used_pct.has_value() && *live.mem_used_pct >= 0.0 && *live.mem_used_pct <= 100.0,
            "live /proc/meminfo readable");
      check(live.disk_used_pct.has_value() && live.disk_free_mb.has_value(),
            "live disk space readable");
    }

    std::cout << "PASS: " << checks << " system diagnostics checks\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
