#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace patrol {

// 与 ROS2 diagnostic_msgs::msg::DiagnosticStatus 级别字节值严格一致。
enum class DiagLevel : uint8_t {
  Ok = 0,
  Warn = 1,
  Error = 2,
  Stale = 3,
};

struct DiagReport {
  std::string name;
  DiagLevel level{DiagLevel::Ok};
  std::string message{"OK"};
  std::vector<std::pair<std::string, std::string>> values;
};

struct MissionDiagInput {
  std::string state;
  std::string fault;
  bool paused{false};
  std::string active_id;
  size_t queue_size{0};
  size_t max_queue{64};
  uint64_t patrol_completed{0};
  uint64_t events_completed{0};
  uint64_t tasks_failed{0};
  size_t known_ids{0};
  size_t max_ids{10000};
  bool audit_healthy{true};
  uint64_t audit_written{0};
  uint64_t audit_dropped{0};
  uint64_t audit_rotations{0};
};

struct SensorNavDiagInput {
  bool seen_odom{false};
  double odom_age_sec{0.0};
  double odom_timeout_sec{1.0};
  double odom_hz{0.0};
  bool nav_ready{false};
  bool lifecycle_active{false};
  bool action_server_ready{false};
};

struct HostDiagInput {
  std::optional<double> process_rss_mb;
  std::optional<double> mem_used_pct;
  std::optional<double> disk_used_pct;
  std::optional<double> disk_free_mb;
  std::optional<double> cpu_temp_c;
  std::optional<double> load_avg_1m;
};

struct HostDiagThresholds {
  double mem_warn_pct{85.0};
  double mem_error_pct{95.0};
  double disk_warn_pct{85.0};
  double disk_error_pct{95.0};
  double temp_warn_c{75.0};
  double temp_error_c{85.0};
};

inline std::string fmt_fixed(double value, int precision = 2) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision) << value;
  return oss.str();
}

inline DiagLevel max_diag_level(DiagLevel a, DiagLevel b) {
  return static_cast<uint8_t>(a) >= static_cast<uint8_t>(b) ? a : b;
}

// 从 /proc/self/status 文本中解析 VmRSS（单位 kB），纯函数便于单测。
inline std::optional<double> parse_proc_rss_mb(const std::string &status_text) {
  std::istringstream iss(status_text);
  std::string line;
  while (std::getline(iss, line)) {
    if (line.rfind("VmRSS:", 0) == 0) {
      std::istringstream ls(line.substr(6));
      double kb = 0.0;
      if (ls >> kb && std::isfinite(kb) && kb >= 0.0) {
        return kb / 1024.0;
      }
      return std::nullopt;
    }
  }
  return std::nullopt;
}

// 从 /proc/meminfo 文本中解析系统内存占用率（%），纯函数便于单测。
inline std::optional<double> parse_meminfo_used_pct(const std::string &meminfo_text) {
  std::optional<double> total_kb;
  std::optional<double> avail_kb;
  std::istringstream iss(meminfo_text);
  std::string line;
  while (std::getline(iss, line)) {
    if (line.rfind("MemTotal:", 0) == 0) {
      std::istringstream ls(line.substr(9));
      double v = 0.0;
      if (ls >> v && std::isfinite(v) && v > 0.0) {
        total_kb = v;
      }
    } else if (line.rfind("MemAvailable:", 0) == 0) {
      std::istringstream ls(line.substr(13));
      double v = 0.0;
      if (ls >> v && std::isfinite(v) && v >= 0.0) {
        avail_kb = v;
      }
    }
  }
  if (!total_kb || !avail_kb || *total_kb <= 0.0) {
    return std::nullopt;
  }
  const double used = std::clamp(*total_kb - *avail_kb, 0.0, *total_kb);
  return used / *total_kb * 100.0;
}

inline std::optional<double> read_process_rss_mb() {
  std::ifstream ifs("/proc/self/status");
  if (!ifs) {
    return std::nullopt;
  }
  std::ostringstream oss;
  oss << ifs.rdbuf();
  return parse_proc_rss_mb(oss.str());
}

inline std::optional<double> read_system_mem_used_pct() {
  std::ifstream ifs("/proc/meminfo");
  if (!ifs) {
    return std::nullopt;
  }
  std::ostringstream oss;
  oss << ifs.rdbuf();
  return parse_meminfo_used_pct(oss.str());
}

inline std::optional<double> read_load_avg_1m() {
  std::ifstream ifs("/proc/loadavg");
  double load1 = 0.0;
  if (ifs >> load1 && std::isfinite(load1) && load1 >= 0.0) {
    return load1;
  }
  return std::nullopt;
}

// 读取 Linux thermal_zone 最高温度（°C）；无温度传感器（如虚拟机/容器）时返回 nullopt。
inline std::optional<double> read_cpu_temp_c() {
  std::error_code ec;
  const std::filesystem::path thermal_root("/sys/class/thermal");
  if (!std::filesystem::exists(thermal_root, ec) || ec) {
    return std::nullopt;
  }
  std::optional<double> max_temp_c;
  for (const auto &entry : std::filesystem::directory_iterator(thermal_root, ec)) {
    if (ec) {
      break;
    }
    const std::string name = entry.path().filename().string();
    if (name.rfind("thermal_zone", 0) != 0) {
      continue;
    }
    std::ifstream ifs(entry.path() / "temp");
    double milli_c = 0.0;
    if (ifs >> milli_c && std::isfinite(milli_c) && milli_c > -40000.0 && milli_c < 150000.0) {
      const double c = milli_c / 1000.0;
      if (!max_temp_c || c > *max_temp_c) {
        max_temp_c = c;
      }
    }
  }
  return max_temp_c;
}

inline HostDiagInput sample_host_diagnostics(const std::filesystem::path &disk_path) {
  HostDiagInput out;
  out.process_rss_mb = read_process_rss_mb();
  out.mem_used_pct = read_system_mem_used_pct();
  out.cpu_temp_c = read_cpu_temp_c();
  out.load_avg_1m = read_load_avg_1m();

  std::error_code ec;
  const auto sp = std::filesystem::space(disk_path.empty() ? std::filesystem::path("/") : disk_path, ec);
  if (!ec && sp.capacity > 0) {
    const double cap = static_cast<double>(sp.capacity);
    const double avail = static_cast<double>(sp.available);
    const double used = std::clamp(cap - avail, 0.0, cap);
    out.disk_used_pct = used / cap * 100.0;
    out.disk_free_mb = avail / (1024.0 * 1024.0);
  }
  return out;
}

inline DiagReport evaluate_mission_diagnostics(const MissionDiagInput &in) {
  DiagReport r;
  r.name = "patrol_manager: mission_state";
  r.level = DiagLevel::Ok;
  r.message = "OK (" + in.state + ")";

  if (!in.fault.empty()) {
    r.level = DiagLevel::Error;
    r.message = "FAULT: " + in.fault;
  } else if (!in.audit_healthy) {
    r.level = DiagLevel::Error;
    r.message = "Audit log I/O error";
  } else if (in.paused) {
    r.level = DiagLevel::Warn;
    r.message = "Mission paused by operator";
  } else if (in.audit_dropped > 0) {
    r.level = DiagLevel::Warn;
    r.message = "Audit log queue dropped records";
  } else if (in.max_queue > 0 && in.queue_size * 100 >= in.max_queue * 80) {
    r.level = DiagLevel::Warn;
    r.message = "Incident queue near capacity";
  }

  r.values = {
    {"state", in.state},
    {"fault", in.fault.empty() ? "none" : in.fault},
    {"paused", in.paused ? "true" : "false"},
    {"active_id", in.active_id.empty() ? "none" : in.active_id},
    {"queue_size", std::to_string(in.queue_size) + "/" + std::to_string(in.max_queue)},
    {"patrol_completed", std::to_string(in.patrol_completed)},
    {"events_completed", std::to_string(in.events_completed)},
    {"tasks_failed", std::to_string(in.tasks_failed)},
    {"known_ids", std::to_string(in.known_ids) + "/" + std::to_string(in.max_ids)},
    {"audit_healthy", in.audit_healthy ? "true" : "false"},
    {"audit_written", std::to_string(in.audit_written)},
    {"audit_dropped", std::to_string(in.audit_dropped)},
    {"audit_rotations", std::to_string(in.audit_rotations)},
  };
  return r;
}

inline DiagReport evaluate_sensor_nav_diagnostics(const SensorNavDiagInput &in) {
  DiagReport r;
  r.name = "patrol_manager: nav_and_sensors";

  if (!in.seen_odom && !in.nav_ready) {
    r.level = DiagLevel::Stale;
    r.message = "Waiting for odometry and Nav2 readiness";
  } else if (!in.seen_odom) {
    r.level = DiagLevel::Error;
    r.message = "Odometry not received";
  } else if (in.odom_age_sec >= in.odom_timeout_sec) {
    r.level = DiagLevel::Error;
    r.message = "Odometry timeout (" + fmt_fixed(in.odom_age_sec, 2) + " s)";
  } else if (!in.nav_ready) {
    r.level = DiagLevel::Error;
    r.message = "Nav2 lifecycle or action server unavailable";
  } else if (in.odom_age_sec >= in.odom_timeout_sec * 0.6) {
    r.level = DiagLevel::Warn;
    r.message = "Odometry freshness degrading (" + fmt_fixed(in.odom_age_sec, 2) + " s)";
  } else {
    r.level = DiagLevel::Ok;
    r.message = "Odometry and Nav2 healthy";
  }

  r.values = {
    {"seen_odom", in.seen_odom ? "true" : "false"},
    {"odom_age_sec", in.seen_odom ? fmt_fixed(in.odom_age_sec, 3) : "N/A"},
    {"odom_timeout_sec", fmt_fixed(in.odom_timeout_sec, 2)},
    {"odom_hz", fmt_fixed(in.odom_hz, 1)},
    {"nav_ready", in.nav_ready ? "true" : "false"},
    {"bt_navigator_active", in.lifecycle_active ? "true" : "false"},
    {"action_server_ready", in.action_server_ready ? "true" : "false"},
  };
  return r;
}

inline DiagReport evaluate_host_diagnostics(
  const HostDiagInput &in, const HostDiagThresholds &th = {}) {
  DiagReport r;
  r.name = "patrol_manager: host_resources";
  r.level = DiagLevel::Ok;
  std::vector<std::string> alerts;

  auto check_metric = [&](const std::optional<double> &val, double warn, double err,
                          const char *label, const char *unit) {
    if (!val || !std::isfinite(*val)) {
      return;
    }
    if (*val >= err) {
      r.level = max_diag_level(r.level, DiagLevel::Error);
      alerts.push_back(std::string(label) + "=" + fmt_fixed(*val, 1) + unit);
    } else if (*val >= warn) {
      r.level = max_diag_level(r.level, DiagLevel::Warn);
      alerts.push_back(std::string(label) + "=" + fmt_fixed(*val, 1) + unit);
    }
  };

  check_metric(in.mem_used_pct, th.mem_warn_pct, th.mem_error_pct, "mem", "%");
  check_metric(in.disk_used_pct, th.disk_warn_pct, th.disk_error_pct, "disk", "%");
  check_metric(in.cpu_temp_c, th.temp_warn_c, th.temp_error_c, "cpu_temp", "C");

  if (alerts.empty()) {
    r.message = "Host resources healthy";
  } else {
    r.message = (r.level == DiagLevel::Error ? "High resource usage: " : "Elevated usage: ");
    for (size_t i = 0; i < alerts.size(); ++i) {
      if (i > 0) {
        r.message += ", ";
      }
      r.message += alerts[i];
    }
  }

  r.values = {
    {"process_rss_mb", in.process_rss_mb ? fmt_fixed(*in.process_rss_mb, 2) : "N/A"},
    {"mem_used_pct", in.mem_used_pct ? fmt_fixed(*in.mem_used_pct, 1) : "N/A"},
    {"disk_used_pct", in.disk_used_pct ? fmt_fixed(*in.disk_used_pct, 1) : "N/A"},
    {"disk_free_mb", in.disk_free_mb ? fmt_fixed(*in.disk_free_mb, 1) : "N/A"},
    {"cpu_temp_c", in.cpu_temp_c ? fmt_fixed(*in.cpu_temp_c, 1) : "N/A"},
    {"load_avg_1m", in.load_avg_1m ? fmt_fixed(*in.load_avg_1m, 2) : "N/A"},
  };
  return r;
}

} // namespace patrol
