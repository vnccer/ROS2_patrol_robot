#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace patrol {

struct AuditLoggerConfig {
  std::filesystem::path run_dir;
  std::string filename{"records.csv"};
  std::string header{"ros_sec,monotonic_sec,kind,task_id,detail,value\n"};
  size_t max_file_bytes{5u * 1024u * 1024u};
  size_t max_rotated_files{5};
  size_t max_queue_size{4096};
  std::chrono::milliseconds flush_interval{200};
};

// 解析形如 "<epoch_ms>-<pid>" 的运行目录名，用于安全清理历史目录（不误删其他目录）。
inline bool parse_run_dir_stamp(const std::string &name, uint64_t &stamp_out) {
  const auto dash = name.find('-');
  if (dash == std::string::npos || dash == 0 || dash + 1 >= name.size()) {
    return false;
  }
  auto all_digits = [](const std::string &s, size_t begin, size_t end) {
    for (size_t i = begin; i < end; ++i) {
      if (s[i] < '0' || s[i] > '9') {
        return false;
      }
    }
    return begin < end;
  };
  if (!all_digits(name, 0, dash) || !all_digits(name, dash + 1, name.size())) {
    return false;
  }
  try {
    stamp_out = std::stoull(name.substr(0, dash));
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

// 保留 root 下最新的 max_runs 个巡检运行目录，清理更早的历史目录，防 SD 卡长期写满。
inline size_t prune_old_runs(
  const std::filesystem::path &root,
  size_t max_runs,
  const std::filesystem::path &keep_dir = {}) {
  if (max_runs == 0) {
    return 0;
  }
  std::error_code ec;
  if (!std::filesystem::exists(root, ec) || !std::filesystem::is_directory(root, ec)) {
    return 0;
  }

  struct RunEntry {
    uint64_t stamp{0};
    std::string name;
    std::filesystem::path path;
  };
  std::vector<RunEntry> runs;
  for (const auto &entry : std::filesystem::directory_iterator(root, ec)) {
    if (ec) {
      break;
    }
    std::error_code type_ec;
    if (!entry.is_directory(type_ec) || type_ec) {
      continue;
    }
    const std::string name = entry.path().filename().string();
    uint64_t stamp = 0;
    if (!parse_run_dir_stamp(name, stamp)) {
      continue;
    }
    runs.push_back({stamp, name, entry.path()});
  }

  if (runs.size() <= max_runs) {
    return 0;
  }
  // 按时间戳从旧到新排序；同毫秒按目录名排，优先保留最新目录。
  std::sort(runs.begin(), runs.end(), [](const RunEntry &a, const RunEntry &b) {
    return a.stamp != b.stamp ? a.stamp < b.stamp : a.name < b.name;
  });

  size_t removed = 0;
  const size_t target_remove = runs.size() - max_runs;
  for (const auto &run : runs) {
    if (removed >= target_remove) {
      break;
    }
    if (!keep_dir.empty()) {
      std::error_code eq_ec;
      if (std::filesystem::equivalent(run.path, keep_dir, eq_ec) && !eq_ec) {
        continue;
      }
      if (run.path.lexically_normal() == keep_dir.lexically_normal()) {
        continue;
      }
    }
    std::error_code rm_ec;
    std::filesystem::remove_all(run.path, rm_ec);
    if (!rm_ec) {
      ++removed;
    }
  }
  return removed;
}

// 异步轮转审计日志器：
// - 主线程 O(1) 入队，不因 SD 卡/磁盘 I/O 抖动阻塞 20 Hz 导航与安全心跳；
// - 独立后台线程批量写盘、定时 flush、按体积自动轮转并限制归档数量；
// - 析构或 stop() 时排空剩余队列并落盘，不丢最后一条退出记录。
class AsyncAuditLogger {
public:
  explicit AsyncAuditLogger(AuditLoggerConfig config) : cfg_(std::move(config)) {
    if (cfg_.run_dir.empty() || cfg_.filename.empty() || cfg_.max_file_bytes == 0 ||
        cfg_.max_queue_size == 0 || cfg_.flush_interval.count() <= 0) {
      throw std::invalid_argument("invalid audit logger configuration");
    }

    active_path_ = cfg_.run_dir / cfg_.filename;
    const std::filesystem::path fname(cfg_.filename);
    stem_ = fname.stem().string();
    ext_ = fname.extension().string();

    std::filesystem::create_directories(cfg_.run_dir);
    if (!open_fresh_file()) {
      throw std::runtime_error("cannot open audit log");
    }

    worker_ = std::thread([this]() {
      run_worker();
    });
  }

  ~AsyncAuditLogger() {
    try {
      stop();
    } catch (...) {
    }
  }

  AsyncAuditLogger(const AsyncAuditLogger &) = delete;
  AsyncAuditLogger &operator=(const AsyncAuditLogger &) = delete;
  AsyncAuditLogger(AsyncAuditLogger &&) = delete;
  AsyncAuditLogger &operator=(AsyncAuditLogger &&) = delete;

  // 非阻塞入队；队列已满或已停止时返回 false 并计数，绝不阻塞调用线程。
  bool enqueue(std::string line) {
    bool notify = false;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (stopping_) {
        return false;
      }
      if (queue_.size() >= cfg_.max_queue_size) {
        dropped_lines_.fetch_add(1, std::memory_order_relaxed);
        return false;
      }
      notify = queue_.empty();
      queue_.push_back(std::move(line));
    }
    if (notify) {
      cv_.notify_one();
    }
    return true;
  }

  // 优雅停止后台线程并等待全部已入队记录落盘。幂等可重复调用。
  void stop() {
    {
      std::lock_guard<std::mutex> lock(mu_);
      stopping_ = true;
    }
    cv_.notify_all();
    reopen_cv_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
    }
  }

  // 同步请求后台线程重新打开文件并清除 I/O 错误状态（文件句柄严格保持单线程归属，仅在人工恢复时调用）。
  bool recover_sync() {
    uint64_t target_gen = 0;
    {
      std::unique_lock<std::mutex> lock(mu_);
      if (stopping_) {
        return false;
      }
      target_gen = ++reopen_requested_gen_;
      cv_.notify_one();
      reopen_cv_.wait(lock, [this, target_gen]() {
        return stopping_ || reopen_completed_gen_ >= target_gen;
      });
    }
    return healthy();
  }

  bool healthy() const {
    return !io_error_.load(std::memory_order_acquire);
  }

  uint64_t written_lines() const {
    return written_lines_.load(std::memory_order_acquire);
  }

  uint64_t dropped_lines() const {
    return dropped_lines_.load(std::memory_order_acquire);
  }

  uint64_t rotations() const {
    return rotations_.load(std::memory_order_acquire);
  }

  const std::filesystem::path &active_path() const {
    return active_path_;
  }

private:
  std::filesystem::path rotated_path(size_t index) const {
    return cfg_.run_dir / (stem_ + "." + std::to_string(index) + ext_);
  }

  bool open_fresh_file() {
    file_.close();
    file_.clear();
    file_.open(active_path_, std::ios::out | std::ios::trunc);
    if (!file_) {
      return false;
    }
    current_bytes_ = 0;
    if (!cfg_.header.empty()) {
      file_.write(cfg_.header.data(), static_cast<std::streamsize>(cfg_.header.size()));
      file_.flush();
      if (!file_) {
        return false;
      }
      current_bytes_ = cfg_.header.size();
    }
    return true;
  }

  bool rotate() {
    file_.flush();
    file_.close();

    if (cfg_.max_rotated_files > 0) {
      std::error_code ec;
      std::filesystem::remove(rotated_path(cfg_.max_rotated_files), ec);
      for (size_t i = cfg_.max_rotated_files; i > 1; --i) {
        const auto src = rotated_path(i - 1);
        const auto dst = rotated_path(i);
        ec.clear();
        if (std::filesystem::exists(src, ec) && !ec) {
          std::filesystem::rename(src, dst, ec);
          if (ec) {
            return false;
          }
        }
      }
      ec.clear();
      if (std::filesystem::exists(active_path_, ec) && !ec) {
        std::filesystem::rename(active_path_, rotated_path(1), ec);
        if (ec) {
          return false;
        }
      }
    }

    if (!open_fresh_file()) {
      return false;
    }
    rotations_.fetch_add(1, std::memory_order_release);
    return true;
  }

  void write_batch(const std::deque<std::string> &batch) {
    for (const auto &line : batch) {
      if (current_bytes_ > cfg_.header.size() &&
          current_bytes_ + line.size() > cfg_.max_file_bytes) {
        if (!rotate()) {
          io_error_.store(true, std::memory_order_release);
          return;
        }
      }
      file_.write(line.data(), static_cast<std::streamsize>(line.size()));
      if (!file_) {
        io_error_.store(true, std::memory_order_release);
        return;
      }
      current_bytes_ += line.size();
      written_lines_.fetch_add(1, std::memory_order_release);
    }
  }

  void run_worker() {
    using Clock = std::chrono::steady_clock;
    bool dirty = false;
    auto last_flush = Clock::now();
    std::deque<std::string> batch;

    while (true) {
      uint64_t reopen_target = 0;
      bool is_stopping = false;
      {
        std::unique_lock<std::mutex> lock(mu_);
        auto ready = [this]() {
          return stopping_ || reopen_requested_gen_ > reopen_completed_gen_ || !queue_.empty();
        };
        if (!ready()) {
          if (dirty) {
            const auto elapsed = Clock::now() - last_flush;
            if (elapsed < cfg_.flush_interval) {
              cv_.wait_for(lock, cfg_.flush_interval - elapsed, ready);
            }
          } else {
            // 空闲且已刷盘时阻塞等待，零 CPU 轮询开销。
            cv_.wait(lock, ready);
          }
        }
        if (reopen_requested_gen_ > reopen_completed_gen_) {
          reopen_target = reopen_requested_gen_;
        }
        batch.swap(queue_);
        is_stopping = stopping_;
      }

      try {
        if (reopen_target > 0) {
          file_.close();
          file_.clear();
          file_.open(active_path_, std::ios::out | std::ios::app);
          if (file_) {
            std::error_code ec;
            const auto sz = std::filesystem::file_size(active_path_, ec);
            current_bytes_ = ec ? 0 : static_cast<size_t>(sz);
            if (current_bytes_ == 0 && !cfg_.header.empty()) {
              file_.write(cfg_.header.data(), static_cast<std::streamsize>(cfg_.header.size()));
              file_.flush();
              if (file_) {
                current_bytes_ = cfg_.header.size();
              }
            }
            io_error_.store(!file_, std::memory_order_release);
          } else {
            io_error_.store(true, std::memory_order_release);
          }
        }

        if (!batch.empty()) {
          write_batch(batch);
          batch.clear();
          dirty = true;
        }

        const auto now = Clock::now();
        if (dirty && (is_stopping || (now - last_flush) >= cfg_.flush_interval)) {
          file_.flush();
          if (!file_) {
            io_error_.store(true, std::memory_order_release);
          }
          dirty = false;
          last_flush = now;
        }
      } catch (...) {
        io_error_.store(true, std::memory_order_release);
      }

      if (reopen_target > 0) {
        {
          std::lock_guard<std::mutex> lock(mu_);
          reopen_completed_gen_ = std::max(reopen_completed_gen_, reopen_target);
        }
        reopen_cv_.notify_all();
      }

      if (is_stopping) {
        // 再次确认退出前无残余队列项，避免并发 stop/enqueue 边界漏写。
        std::lock_guard<std::mutex> lock(mu_);
        if (queue_.empty()) {
          break;
        }
      }
    }

    if (file_.is_open()) {
      file_.flush();
      file_.close();
    }
    reopen_cv_.notify_all();
  }

  AuditLoggerConfig cfg_;
  std::filesystem::path active_path_;
  std::string stem_;
  std::string ext_;
  std::ofstream file_;
  size_t current_bytes_{0};

  std::mutex mu_;
  std::condition_variable cv_;
  std::condition_variable reopen_cv_;
  std::deque<std::string> queue_;
  bool stopping_{false};
  uint64_t reopen_requested_gen_{0};
  uint64_t reopen_completed_gen_{0};

  std::atomic<bool> io_error_{false};
  std::atomic<uint64_t> written_lines_{0};
  std::atomic<uint64_t> dropped_lines_{0};
  std::atomic<uint64_t> rotations_{0};
  std::thread worker_;
};

} // namespace patrol
