#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <sstream>
#include <unistd.h>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "patrol_interfaces/msg/incident.hpp"
#include "patrol_interfaces/msg/mission_status.hpp"
#include "patrol_interfaces/msg/task_record.hpp"
#include "patrol_interfaces/srv/cancel_pending.hpp"
#include "patrol_manager/async_audit_logger.hpp"
#include "patrol_manager/feedback_path.hpp"
#include "patrol_manager/mission.hpp"
#include "patrol_manager/system_diagnostics.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

// 三个using让后面的写法更简短
using namespace std::chrono_literals; // 允许写50ms
using Nav = nav2_msgs::action::NavigateToPose; // 起别名Nav
using Handle = rclcpp_action::ClientGoalHandle<Nav>; // 起别名 Handle

// A signal only requests exit. Keep ROS valid until the current callback ends.
static volatile std::sig_atomic_t stop_requested = 0;

static void request_stop(int) {
  stop_requested = 1;
}

// 两个static定义仅供当前.cpp文件使用的辅助函数
static double wall_now() { // wall_now()返回单调时钟的秒数
  return std::chrono::duration<double>(
           std::chrono::steady_clock::now().time_since_epoch())
    .count();
}

static std::string csv(const std::string &s) { // csv()给字符串加引号，并处理内部引号，方便正确写入CSV文件
  std::string o = "\"";
  for (char c : s) {
    if (c == '"') {
      o += '"';
    }
    o += c;
  }
  return o + '"';
}

// ROS 适配层：接警、调用 Nav2、记录结果；任务切换规则位于 mission.hpp。
class MissionNode : public rclcpp::Node {
public:
  MissionNode() : Node("mission_manager") {
    patrol::Config c;
    auto points = declare_parameter<std::vector<double>>(
      "waypoints", {1., 1., 0., 7., 1., 0., 7., 7., 0., 1., 7., 0.});
    if (points.empty() || points.size() % 3) {
      throw std::runtime_error("waypoints must be x,y,yaw triples");
    }
    for (size_t i = 0; i < points.size(); i += 3) {
      for (size_t j = i; j < i + 3; ++j) {
        if (!std::isfinite(points[j])) {
          throw std::runtime_error("nonfinite waypoint");
        }
      }
      c.waypoints.push_back({points[i], points[i + 1], points[i + 2]});
    }

    c.patrol_dwell = declare_parameter("patrol_dwell_sec", 1.0);
    c.goal_timeout = declare_parameter("goal_timeout_sec", 90.0);
    c.cancel_timeout = declare_parameter("cancel_timeout_sec", 3.0);
    auto retries = declare_parameter("max_retries", 1);
    auto queue_size = declare_parameter("max_queue", 64);
    auto max_ids = declare_parameter("max_ids", 10000);
    auto audit_max_file_bytes = declare_parameter("audit_max_file_bytes", 5 * 1024 * 1024);
    auto audit_max_rotated = declare_parameter("audit_max_rotated_files", 5);
    auto audit_queue_size = declare_parameter("audit_queue_size", 4096);
    auto audit_max_runs = declare_parameter("audit_max_runs", 20);
    if (retries < 0 || retries > 10 || queue_size < 1 || queue_size > 1000 ||
        max_ids < 1 || max_ids > 1000000 || c.patrol_dwell < 0 ||
        audit_max_file_bytes < 1024 || audit_max_file_bytes > 100 * 1024 * 1024 ||
        audit_max_rotated < 0 || audit_max_rotated > 100 ||
        audit_queue_size < 16 || audit_queue_size > 100000 ||
        audit_max_runs < 1 || audit_max_runs > 1000) {
      throw std::runtime_error("invalid mission limits");
    }
    c.max_retries = static_cast<unsigned>(retries);
    c.max_queue = static_cast<unsigned>(queue_size);
    c.max_ids = static_cast<unsigned>(max_ids);

    odom_timeout_ = declare_parameter("odom_timeout_sec", 1.0);
    frame_ = declare_parameter<std::string>("global_frame", "map");
    if (odom_timeout_ <= 0) {
      throw std::runtime_error("invalid odometry timeout");
    }

    mission_ = std::make_unique<patrol::Mission>(c);

    std::string root = declare_parameter<std::string>("log_directory", "");
    if (root.empty()) {
      const char *home = std::getenv("HOME");
      root = std::string(home ? home : "/tmp") + "/.ros/patrol_runs";
    }
    auto epoch = std::chrono::system_clock::now().time_since_epoch();
    auto run =
      std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(epoch).count()) +
      "-" + std::to_string(getpid());
    const std::filesystem::path run_dir = std::filesystem::path(root) / run;

    patrol::AuditLoggerConfig log_cfg;
    log_cfg.run_dir = run_dir;
    log_cfg.max_file_bytes = static_cast<size_t>(audit_max_file_bytes);
    log_cfg.max_rotated_files = static_cast<size_t>(audit_max_rotated);
    log_cfg.max_queue_size = static_cast<size_t>(audit_queue_size);
    audit_logger_ = std::make_unique<patrol::AsyncAuditLogger>(log_cfg);
    patrol::prune_old_runs(root, static_cast<size_t>(audit_max_runs), run_dir);
    RCLCPP_INFO(
      get_logger(),
      "Audit: %s (async, max_bytes=%zu, rotated=%zu, max_runs=%zu)",
      audit_logger_->active_path().c_str(),
      log_cfg.max_file_bytes,
      log_cfg.max_rotated_files,
      static_cast<size_t>(audit_max_runs));

    audit_root_ = root;
    char host_buf[128] = {};
    if (gethostname(host_buf, sizeof(host_buf) - 1) == 0 && host_buf[0] != '\0') {
      hardware_id_ = host_buf;
    } else {
      hardware_id_ = "patrol_robot";
    }

    nav_ = rclcpp_action::create_client<Nav>(this, "navigate_to_pose");
    lifecycle_ = create_client<lifecycle_msgs::srv::GetState>("bt_navigator/get_state");
    status_ = create_publisher<patrol_interfaces::msg::MissionStatus>("patrol/status", 10);
    record_ = create_publisher<patrol_interfaces::msg::TaskRecord>("patrol/records", 100);
    permit_ = create_publisher<std_msgs::msg::Bool>("patrol/motion_permit", 10);
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        const auto &p = m->pose.pose.position;
        const auto &q = m->pose.pose.orientation;
        double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(norm) &&
            norm > 0.5 && norm < 1.5) {
          last_odom_ = wall_now();
          seen_odom_ = true;
          ++odom_window_count_;
        }
      });

    // /plan 是规划器发布的全局路径；只用于进度显示。
    global_plan_ = create_subscription<nav_msgs::msg::Path>(
      "plan", rclcpp::QoS(1),
      [this](nav_msgs::msg::Path::ConstSharedPtr m) {
        if (!mission_->flying || mission_->cancelling || !mission_->active) {
          return;
        }
        std::vector<patrol::FeedbackPoint> points;
        points.reserve(m->poses.size());
        for (const auto &pose : m->poses) {
          if (!pose.header.frame_id.empty() && pose.header.frame_id != m->header.frame_id) {
            return;
          }
          points.push_back({pose.pose.position.x, pose.pose.position.y});
        }
        feedback_path_.update(
          mission_->token,
          rclcpp::Time(m->header.stamp).nanoseconds(),
          m->header.frame_id,
          std::move(points));
      });

    incidents_ = create_subscription<patrol_interfaces::msg::Incident>(
      "patrol/incidents", 50,
      [this](patrol_interfaces::msg::Incident::ConstSharedPtr m) {
        on_incident(m);
      });

    pause_ = create_service<std_srvs::srv::SetBool>(
      "patrol/set_paused",
      [this](std_srvs::srv::SetBool::Request::SharedPtr req,
             std_srvs::srv::SetBool::Response::SharedPtr res) {
        mission_->pause(req->data, wall_now());
        publish_permit();
        res->success = true;
        res->message = "Pause updated; status confirms navigation cancellation.";
      });

    // 增加用于撤销队列中报警的服务
    cancel_pending_service_ = create_service<patrol_interfaces::srv::CancelPending>(
      "patrol/cancel_pending",
      [this](patrol_interfaces::srv::CancelPending::Request::SharedPtr req,
             patrol_interfaces::srv::CancelPending::Response::SharedPtr res) {
        res->success = mission_->cancel_pending(req->id);
        res->message =
          res->success ? "Pending incident cancelled." : "ID not found in pending queue.";
      });

    estop_ = create_service<std_srvs::srv::Trigger>(
      "patrol/emergency_stop",
      [this](std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr res) {
        mission_->trip("operator emergency stop", wall_now());
        publish_permit();
        res->success = true;
        res->message = "Fault latched; use recover after checking health.";
      });

    shutdown_ = create_service<std_srvs::srv::Trigger>(
      "patrol/prepare_shutdown",
      [this](std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr res) {
        mission_->pause(true, wall_now());
        publish_permit();
        // A pause acknowledgement alone does not mean the action has finished.
        res->success = !mission_->flying;
        res->message =
          res->success ? "Ready to shut down." : "Waiting for navigation cancellation.";
      });

    recover_ = create_service<std_srvs::srv::Trigger>(
      "patrol/recover",
      [this](std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr res) {
        if (mission_->fault.empty()) {
          res->success = false;
          res->message = "Not in fault state.";
          return;
        }
        if (!audit_logger_->healthy()) {
          audit_logger_->recover_sync();
        }
        res->success = mission_->recover(healthy() && nav_ready() && audit_logger_->healthy());
        res->message =
          res->success
            ? "Fault cleared; manual pause preserved."
            : "Need fresh odometry, active Nav2, healthy audit log and a terminal old goal.";
      });

    parameters_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> &ps) {
        rcl_interfaces::msg::SetParametersResult r;
        r.successful = true;
        for (const auto &p : ps) {
          if (p.get_name() != "patrol_dwell_sec" && p.get_name() != "goal_timeout_sec") {
            r.successful = false;
            r.reason =
              "Only dwell and goal timeout are live editable; restart for other settings.";
            return r;
          }
          if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
              !std::isfinite(p.as_double()) ||
              p.as_double() < (p.get_name() == "goal_timeout_sec" ? 1. : 0.) ||
              p.as_double() > 3600) {
            r.successful = false;
            r.reason = "Invalid numeric range";
            return r;
          }
        }
        for (const auto &p : ps) {
          if (p.get_name() == "patrol_dwell_sec") {
            mission_->cfg.patrol_dwell = p.as_double();
          } else {
            mission_->cfg.goal_timeout = p.as_double();
          }
        }
        return r;
      });

    // 单线程执行器串行处理回调，核心状态无需跨线程锁。
    timer_ = create_wall_timer(50ms, [this]() {
      tick();
    });
    last_diag_at_ = wall_now();
    diag_timer_ = create_wall_timer(1s, [this]() {
      publish_diagnostics();
    });
  }

  // 收到 SIGINT/SIGTERM 退出前，主动暂停并取消在途 Nav2 目标，避免底盘底座继续执行孤儿导航。
  void cancel_on_shutdown(rclcpp::executors::SingleThreadedExecutor &executor) {
    if (!mission_->flying) {
      publish_permit(false);
      return;
    }
    mission_->pause(true, wall_now());
    tick();
    const double deadline = wall_now() + 2.0;
    while (rclcpp::ok() && mission_->flying && nav_->action_server_is_ready() &&
           wall_now() < deadline) {
      executor.spin_once(50ms);
    }
    tick();
  }

  // 节点退出前显式排空后台审计日志队列并刷盘，确保最后一条停机记录落盘。
  void shutdown_audit_log() {
    if (audit_logger_) {
      audit_logger_->stop();
    }
  }

private:
  bool healthy() const {
    return seen_odom_ && wall_now() - last_odom_ < odom_timeout_;
  }

  bool nav_ready() const {
    return life_active_ && wall_now() - life_reply_ < 3 && nav_->action_server_is_ready();
  }

  // 报警处理提取成成员函数
  void on_incident(patrol_interfaces::msg::Incident::ConstSharedPtr m) {
    ++incident_received_count_;
    RCLCPP_DEBUG(
      get_logger(),
      "received=%u id=%s priority=%d",
      incident_received_count_,
      m->id.c_str(),
      m->priority);
    auto &q = m->target.pose.orientation;
    double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (m->target.header.frame_id != frame_ || !std::isfinite(norm) ||
        std::abs(norm - 1) > 0.05) {
      mission_->record(
        "rejected", "target frame must be " + frame_ + " with normalized quaternion", 0, m->id);
      return;
    }
    patrol::Task t;
    t.id = m->id;
    t.priority = m->priority;
    t.pose = {
      m->target.pose.position.x,
      m->target.pose.position.y,
      std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    };
    t.expires = m->ttl_sec;
    t.handling = m->handling_sec;
    mission_->submit(t, wall_now());
  }

  void publish_permit(bool ready) {
    std_msgs::msg::Bool m;
    m.data = mission_->permit() && ready;
    permit_->publish(m);
  }

  void publish_permit() {
    publish_permit(healthy() && nav_ready());
  }

  void cancel() {
    if (!handle_) {
      return; // 等待 goal_response 后立即取消。
    }
    try {
      nav_->async_cancel_goal(handle_);
    } catch (const std::exception &e) {
      mission_->trip(e.what(), wall_now());
    }
  }

  void start(const patrol::Effect &e) {
    handle_.reset();
    Nav::Goal goal;
    goal.pose.header.frame_id = frame_;
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = e.task.pose.x;
    goal.pose.pose.position.y = e.task.pose.y;
    goal.pose.pose.orientation.z = std::sin(e.task.pose.yaw / 2);
    goal.pose.pose.orientation.w = std::cos(e.task.pose.yaw / 2);

    const auto token = e.token;
    const auto task_id = e.task.id;
    last_feedback_log_ = -1.0;
    feedback_waiting_logged_ = false;
    feedback_path_.reset(
      token,
      rclcpp::Time(goal.pose.header.stamp).nanoseconds(),
      frame_,
      {e.task.pose.x, e.task.pose.y});

    auto options = rclcpp_action::Client<Nav>::SendGoalOptions();
    options.goal_response_callback = [this, token](Handle::SharedPtr h) {
      if (token != mission_->token) {
        return;
      }
      handle_ = h;
      if (!h) {
        mission_->result(token, false, wall_now());
      } else if (mission_->cancelling) {
        cancel();
      }
    };

    options.result_callback = [this, token](const Handle::WrappedResult &r) {
      if (token != mission_->token) {
        return;
      }
      handle_.reset();
      mission_->result(token, r.code == rclcpp_action::ResultCode::SUCCEEDED, wall_now());
    };

    options.feedback_callback =
      [this, token, task_id](Handle::SharedPtr, std::shared_ptr<const Nav::Feedback> feedback) {
        // 只观察当前仍在执行、且没有进入取消流程的导航
        if (token != mission_->token || !mission_->flying || mission_->cancelling ||
            !mission_->active) {
          return;
        }
        // 报警每秒反馈一次，普通巡逻每五秒反馈一次。
        const double interval = mission_->active->event ? 1.0 : 5.0;
        const double t = wall_now();
        if (last_feedback_log_ >= 0.0 && t - last_feedback_log_ < interval) {
          return;
        }
        // Nav2 首帧的 distance_remaining 可能仍由上一条路径计算。
        // 改用本次派发后生成、且终点匹配的 /plan 与当前反馈位置估算路径剩余长度。
        const auto &pose = feedback->current_pose;
        const auto remaining = feedback_path_.remaining(
          token,
          rclcpp::Time(pose.header.stamp).nanoseconds(),
          pose.header.frame_id,
          {pose.pose.position.x, pose.pose.position.y});
        if (!remaining) {
          if (!feedback_waiting_logged_) {
            RCLCPP_INFO(
              get_logger(),
              "feedback id=%s token=%llu remaining=WAITING_FOR_CURRENT_PLAN",
              task_id.c_str(),
              static_cast<unsigned long long>(token));
            feedback_waiting_logged_ = true;
          }
          return; // 等待不会占用数字反馈的限频窗口，新数据到达后立即输出。
        }
        last_feedback_log_ = t;
        RCLCPP_INFO(
          get_logger(),
          "feedback id=%s token=%llu remaining=%.2f m source=current_plan",
          task_id.c_str(),
          static_cast<unsigned long long>(token),
          *remaining);
        RCLCPP_DEBUG(
          get_logger(),
          "feedback_raw id=%s token=%llu nav_remaining=%.2f m",
          task_id.c_str(),
          static_cast<unsigned long long>(token),
          static_cast<double>(feedback->distance_remaining));
      };

    try {
      nav_->async_send_goal(goal, options);
    } catch (const std::exception &err) {
      mission_->result(token, false, wall_now());
      mission_->trip(err.what(), wall_now());
    }
  }

  void tick() {
    const double t = wall_now();
    if (life_pending_ && t - life_poll_ > 2) {
      lifecycle_->remove_pending_request(life_request_id_);
      life_pending_ = false;
      life_active_ = false;
    }
    if (t - life_poll_ > 1 && !life_pending_ && lifecycle_->service_is_ready()) {
      life_pending_ = true;
      life_poll_ = t;
      auto request = lifecycle_->async_send_request(
        std::make_shared<lifecycle_msgs::srv::GetState::Request>(),
        [this](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture f) {
          life_pending_ = false;
          life_reply_ = wall_now();
          life_active_ =
            f.get()->current_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
        });
      life_request_id_ = request.request_id;
    }
    const bool is_healthy = healthy();
    const bool is_nav_ready = nav_ready();
    const bool ready = is_healthy && is_nav_ready;
    if (seen_odom_ && !is_healthy) {
      mission_->trip("odometry timeout", t);
    }
    if (mission_->flying && !is_nav_ready) {
      mission_->trip("Nav2 lifecycle or server lost", t);
    }
    mission_->tick(t, ready);

    for (const auto &e : mission_->drain()) {
      if (e.kind == patrol::Effect::Start) {
        start(e);
      } else if (e.kind == patrol::Effect::Cancel) {
        cancel();
      } else {
        const auto ros_now = now();
        patrol_interfaces::msg::TaskRecord m;
        m.stamp = ros_now;
        m.monotonic_sec = t;
        m.kind = e.name;
        m.task_id = e.task.id;
        m.detail = e.detail;
        m.value = e.value;
        record_->publish(m);
        std::ostringstream line;
        line << std::setprecision(15) << ros_now.seconds() << ',' << t << ',' << csv(e.name)
             << ',' << csv(e.task.id) << ',' << csv(e.detail) << ',' << e.value << '\n';
        if (!audit_logger_->enqueue(line.str())) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Audit log queue full; dropped record (total_dropped=%llu)",
            static_cast<unsigned long long>(audit_logger_->dropped_lines()));
        }
        // 巡逻派发保留在主终端，到达和完成的详细记录可通过 DEBUG、话题或 CSV 查看。
        if (e.task.id.rfind("patrol/", 0) == 0 &&
            (e.name == "arrived" || e.name == "completed")) {
          RCLCPP_DEBUG(
            get_logger(), "%s %s %s", e.name.c_str(), e.task.id.c_str(), e.detail.c_str());
        } else {
          RCLCPP_INFO(
            get_logger(), "%s %s %s", e.name.c_str(), e.task.id.c_str(), e.detail.c_str());
        }
      }
    }
    if (!audit_logger_->healthy()) {
      mission_->trip("audit log write failed", t);
    }

    const bool permitted = mission_->permit() && ready;
    publish_permit(ready);

    patrol_interfaces::msg::MissionStatus s;
    s.stamp = now();
    s.state = mission_->state();
    if (mission_->active) {
      s.active_id = mission_->active->id;
      s.active_priority = static_cast<uint8_t>(mission_->active->priority);
    }
    s.patrol_index = static_cast<uint32_t>(mission_->patrol_index);
    s.queue_size = static_cast<uint32_t>(mission_->queue.size());
    s.patrol_completed = mission_->patrol_completed;
    s.events_completed = mission_->events_completed;
    s.tasks_failed = mission_->tasks_failed;
    s.paused = mission_->paused;
    s.fault = mission_->fault;
    s.motion_permitted = permitted;
    status_->publish(s);
  }

  void publish_diagnostics() {
    const double t = wall_now();
    const double dt = std::max(1e-3, t - last_diag_at_);
    const double odom_hz = static_cast<double>(odom_window_count_) / dt;
    odom_window_count_ = 0;
    last_diag_at_ = t;

    patrol::MissionDiagInput m_in;
    m_in.state = mission_->state();
    m_in.fault = mission_->fault;
    m_in.paused = mission_->paused;
    m_in.active_id = mission_->active ? mission_->active->id : "";
    m_in.queue_size = mission_->queue.size();
    m_in.max_queue = mission_->cfg.max_queue;
    m_in.patrol_completed = mission_->patrol_completed;
    m_in.events_completed = mission_->events_completed;
    m_in.tasks_failed = mission_->tasks_failed;
    m_in.known_ids = mission_->known_count();
    m_in.max_ids = mission_->cfg.max_ids;
    m_in.audit_healthy = audit_logger_ && audit_logger_->healthy();
    m_in.audit_written = audit_logger_ ? audit_logger_->written_lines() : 0;
    m_in.audit_dropped = audit_logger_ ? audit_logger_->dropped_lines() : 0;
    m_in.audit_rotations = audit_logger_ ? audit_logger_->rotations() : 0;

    patrol::SensorNavDiagInput s_in;
    s_in.seen_odom = seen_odom_;
    s_in.odom_age_sec = seen_odom_ ? std::max(0.0, t - last_odom_) : 0.0;
    s_in.odom_timeout_sec = odom_timeout_;
    s_in.odom_hz = odom_hz;
    s_in.nav_ready = nav_ready();
    s_in.lifecycle_active = life_active_;
    s_in.action_server_ready = nav_->action_server_is_ready();

    const auto h_in = patrol::sample_host_diagnostics(audit_root_);

    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    auto append = [&](const patrol::DiagReport &rep) {
      diagnostic_msgs::msg::DiagnosticStatus st;
      st.level = static_cast<uint8_t>(rep.level);
      st.name = rep.name;
      st.message = rep.message;
      st.hardware_id = hardware_id_;
      st.values.reserve(rep.values.size());
      for (const auto &[k, v] : rep.values) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = k;
        kv.value = v;
        st.values.push_back(std::move(kv));
      }
      array.status.push_back(std::move(st));
    };

    append(patrol::evaluate_mission_diagnostics(m_in));
    append(patrol::evaluate_sensor_nav_diagnostics(s_in));
    append(patrol::evaluate_host_diagnostics(h_in));
    diagnostics_->publish(array);
  }

  std::unique_ptr<patrol::Mission> mission_;
  rclcpp_action::Client<Nav>::SharedPtr nav_;
  Handle::SharedPtr handle_;
  rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr lifecycle_;
  rclcpp::Publisher<patrol_interfaces::msg::MissionStatus>::SharedPtr status_;
  rclcpp::Publisher<patrol_interfaces::msg::TaskRecord>::SharedPtr record_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr permit_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_plan_;
  rclcpp::Subscription<patrol_interfaces::msg::Incident>::SharedPtr incidents_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr pause_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr estop_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr recover_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr shutdown_;
  // 增加用于撤销队列中报警的服务
  rclcpp::Service<patrol_interfaces::srv::CancelPending>::SharedPtr cancel_pending_service_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
  std::unique_ptr<patrol::AsyncAuditLogger> audit_logger_;
  std::filesystem::path audit_root_;
  std::string hardware_id_;
  uint64_t odom_window_count_{0};
  double last_diag_at_{0.0};
  bool seen_odom_{false};
  bool life_active_{false};
  bool life_pending_{false};
  double last_odom_{-1e9};
  double odom_timeout_{1};
  double life_poll_{-1e9};
  double life_reply_{-1e9};
  // 保存“上次打印反馈的时间”
  double last_feedback_log_{-1.0};
  patrol::FeedbackPath feedback_path_;
  bool feedback_waiting_logged_{false};
  int64_t life_request_id_{0};
  std::string frame_;
  // 计数器成员变量
  unsigned int incident_received_count_{0};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);
  try {
    auto node = std::make_shared<MissionNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !stop_requested) {
      executor.spin_once(100ms);
    }
    if (rclcpp::ok()) {
      node->cancel_on_shutdown(executor);
    }
    executor.remove_node(node);
    node->shutdown_audit_log();
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("mission_manager"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
