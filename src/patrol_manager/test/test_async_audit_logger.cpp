#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include "patrol_manager/async_audit_logger.hpp"

static unsigned checks = 0;

static void check(bool ok, const char *message) {
  ++checks;
  if (!ok) {
    throw std::runtime_error(message);
  }
}

static std::string read_file_text(const std::filesystem::path &path) {
  std::ifstream ifs(path);
  std::ostringstream oss;
  oss << ifs.rdbuf();
  return oss.str();
}

static size_t count_lines(const std::string &text) {
  size_t n = 0;
  for (char c : text) {
    if (c == '\n') {
      ++n;
    }
  }
  return n;
}

class TempDirGuard {
public:
  explicit TempDirGuard(const std::string &tag) {
    const auto ts = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    path_ = std::filesystem::temp_directory_path() /
            ("patrol_audit_test_" + tag + "_" + std::to_string(getpid()) + "_" +
             std::to_string(ts));
    std::filesystem::create_directories(path_);
  }

  ~TempDirGuard() {
    std::error_code ec;
    std::filesystem::remove_all(path_, ec);
  }

  const std::filesystem::path &path() const {
    return path_;
  }

private:
  std::filesystem::path path_;
};

int main() {
  try {
    // 1. 非法配置在构造时抛出 std::invalid_argument
    {
      const auto expect_bad = [](patrol::AuditLoggerConfig cfg, const char *msg) {
        bool threw = false;
        try {
          patrol::AsyncAuditLogger logger(cfg);
          (void)logger;
        } catch (const std::invalid_argument &) {
          threw = true;
        }
        check(threw, msg);
      };

      TempDirGuard tmp("badcfg");
      patrol::AuditLoggerConfig c;
      expect_bad(c, "empty run_dir rejected");

      c.run_dir = tmp.path();
      c.filename = "";
      expect_bad(c, "empty filename rejected");

      c.filename = "records.csv";
      c.max_file_bytes = 0;
      expect_bad(c, "zero max_file_bytes rejected");

      c.max_file_bytes = 1024;
      c.max_queue_size = 0;
      expect_bad(c, "zero max_queue_size rejected");

      c.max_queue_size = 16;
      c.flush_interval = std::chrono::milliseconds(0);
      expect_bad(c, "non-positive flush_interval rejected");
    }

    // 2. 基础异步写入、定时刷盘、优雅停机排空零丢失及 stop() 幂等性
    {
      TempDirGuard tmp("basic");
      patrol::AuditLoggerConfig cfg;
      cfg.run_dir = tmp.path();
      cfg.flush_interval = std::chrono::milliseconds(30);

      patrol::AsyncAuditLogger logger(cfg);
      check(logger.healthy(), "logger starts healthy");
      check(logger.enqueue("1,1,\"accepted\",\"a\",\"\",0\n"), "enqueue line 1");
      check(logger.enqueue("2,2,\"completed\",\"a\",\"\",0\n"), "enqueue line 2");

      // 等待后台定时刷盘生效（尚未调用 stop()）
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      while (std::chrono::steady_clock::now() < deadline) {
        if (count_lines(read_file_text(logger.active_path())) >= 3) {
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      check(count_lines(read_file_text(logger.active_path())) == 3,
            "periodic flush persists header + 2 lines before stop");

      check(logger.enqueue("3,3,\"paused\",\"\",\"\",0\n"), "enqueue final line before stop");
      logger.stop();
      logger.stop(); // 幂等
      check(!logger.enqueue("4,4,\"late\",\"\",\"\",0\n"), "enqueue after stop returns false");
      check(logger.written_lines() == 3 && logger.dropped_lines() == 0,
            "all 3 lines drained with zero drops");
      check(count_lines(read_file_text(logger.active_path())) == 4,
            "header + 3 records persisted after stop");
    }

    // 3. 多生产者并发压测：4 线程 x 400 条 = 1600 条，验证无竞态、无损落盘
    {
      TempDirGuard tmp("mt");
      patrol::AuditLoggerConfig cfg;
      cfg.run_dir = tmp.path();
      cfg.max_file_bytes = 2 * 1024 * 1024;
      cfg.max_queue_size = 4096;
      cfg.flush_interval = std::chrono::milliseconds(20);

      patrol::AsyncAuditLogger logger(cfg);
      constexpr int kThreads = 4;
      constexpr int kPerThread = 400;
      std::vector<std::thread> producers;
      std::atomic<int> accepted{0};
      for (int t = 0; t < kThreads; ++t) {
        producers.emplace_back([&logger, &accepted, t]() {
          for (int i = 0; i < kPerThread; ++i) {
            std::string line = std::to_string(t) + "," + std::to_string(i) +
                               ",\"event\",\"id\",\"ok\",1\n";
            if (logger.enqueue(std::move(line))) {
              accepted.fetch_add(1, std::memory_order_relaxed);
            }
          }
        });
      }
      for (auto &th : producers) {
        th.join();
      }
      logger.stop();

      check(accepted.load() == kThreads * kPerThread, "all 1600 concurrent lines accepted");
      check(logger.written_lines() == static_cast<uint64_t>(kThreads * kPerThread),
            "all 1600 concurrent lines written");
      check(logger.dropped_lines() == 0 && logger.healthy(),
            "zero drops and healthy under concurrency");
      check(count_lines(read_file_text(logger.active_path())) ==
              static_cast<size_t>(kThreads * kPerThread + 1),
            "CSV contains header + all 1600 intact lines");
    }

    // 4. 按体积自动轮转与归档数量上限（records.csv + records.1.csv ~ records.2.csv）
    {
      TempDirGuard tmp("rotate");
      patrol::AuditLoggerConfig cfg;
      cfg.run_dir = tmp.path();
      cfg.header = "h\n";
      cfg.max_file_bytes = 64;
      cfg.max_rotated_files = 2;
      cfg.flush_interval = std::chrono::milliseconds(20);

      patrol::AsyncAuditLogger logger(cfg);
      bool all_enqueued = true;
      for (int i = 0; i < 40; ++i) {
        std::string line = "row-" + std::to_string(i) + "-0123456789abcdef\n";
        all_enqueued = all_enqueued && logger.enqueue(std::move(line));
      }
      logger.stop();

      check(all_enqueued, "all 40 rotating lines enqueued");
      check(logger.healthy(), "rotation finishes healthy");
      check(logger.written_lines() == 40, "all 40 rotating lines written");
      check(logger.rotations() >= 3, "multiple rotations occurred");
      check(std::filesystem::exists(tmp.path() / "records.csv"), "active records.csv exists");
      check(std::filesystem::exists(tmp.path() / "records.1.csv"), "rotated .1 exists");
      check(std::filesystem::exists(tmp.path() / "records.2.csv"), "rotated .2 exists");
      check(!std::filesystem::exists(tmp.path() / "records.3.csv"),
            "rotated files capped at max_rotated_files");

      // 每个轮转后的文件都应以表头开头且不超过大小上限
      for (const char *name : {"records.csv", "records.1.csv", "records.2.csv"}) {
        const std::string text = read_file_text(tmp.path() / name);
        check(text.rfind("h\n", 0) == 0, "rotated file starts with CSV header");
        check(text.size() <= 64, "rotated file stays within max_file_bytes");
      }
    }

    // 5. 单行超过 max_file_bytes 不会死循环轮转；max_rotated_files=0 就地截断轮转
    {
      TempDirGuard tmp("oversize");
      patrol::AuditLoggerConfig cfg;
      cfg.run_dir = tmp.path();
      cfg.header = "h\n";
      cfg.max_file_bytes = 32;
      cfg.max_rotated_files = 0;
      cfg.flush_interval = std::chrono::milliseconds(20);

      patrol::AsyncAuditLogger logger(cfg);
      const std::string huge(80, 'x');
      check(logger.enqueue(huge + "\n"), "enqueue oversized line 1");
      check(logger.enqueue(huge + "\n"), "enqueue oversized line 2");
      logger.stop();

      check(logger.healthy() && logger.written_lines() == 2,
            "oversized lines written without infinite rotation");
      check(logger.rotations() == 1, "exactly one rotation between two oversized lines");
      check(!std::filesystem::exists(tmp.path() / "records.1.csv"),
            "no archive created when max_rotated_files == 0");
    }

    // 6. 同步恢复接口 recover_sync() 正常执行且无死锁
    {
      TempDirGuard tmp("recover");
      patrol::AuditLoggerConfig cfg;
      cfg.run_dir = tmp.path();
      cfg.flush_interval = std::chrono::milliseconds(20);

      patrol::AsyncAuditLogger logger(cfg);
      check(logger.enqueue("1,1,\"before\",\"\",\"\",0\n"), "enqueue before recover");
      check(logger.recover_sync(), "recover_sync succeeds on writable directory");
      check(logger.enqueue("2,2,\"after\",\"\",\"\",0\n"), "enqueue after recover");
      logger.stop();
      check(logger.written_lines() == 2 && logger.healthy(),
            "records before and after recover_sync are preserved");
    }

    // 7. 历史运行目录清理 prune_old_runs：仅删旧 <epoch>-<pid> 目录，不误删无关目录和当前目录
    {
      TempDirGuard tmp("prune");
      std::filesystem::create_directories(tmp.path() / "1000-10");
      std::filesystem::create_directories(tmp.path() / "2000-11");
      std::filesystem::create_directories(tmp.path() / "3000-12");
      std::filesystem::create_directories(tmp.path() / "4000-13");
      std::filesystem::create_directories(tmp.path() / "custom_notes");

      // 测试解析边界
      uint64_t stamp = 0;
      check(patrol::parse_run_dir_stamp("1798629501234-67785", stamp) && stamp == 1798629501234ULL,
            "valid run dir name parsed");
      check(!patrol::parse_run_dir_stamp("custom_notes", stamp), "non-run dir rejected");
      check(!patrol::parse_run_dir_stamp("-123", stamp), "missing stamp rejected");
      check(!patrol::parse_run_dir_stamp("123-", stamp), "missing pid rejected");
      check(!patrol::parse_run_dir_stamp("12a-34", stamp), "non-digit stamp rejected");

      const size_t removed = patrol::prune_old_runs(tmp.path(), 2, tmp.path() / "1000-10");
      check(removed == 2, "removed 2 oldest unprotected runs");
      check(std::filesystem::exists(tmp.path() / "1000-10"), "protected keep_dir preserved");
      check(!std::filesystem::exists(tmp.path() / "2000-11"), "old run 2000-11 pruned");
      check(!std::filesystem::exists(tmp.path() / "3000-12"), "old run 3000-12 pruned");
      check(std::filesystem::exists(tmp.path() / "4000-13"), "newest run 4000-13 preserved");
      check(std::filesystem::exists(tmp.path() / "custom_notes"), "unrelated dir never deleted");
    }

    // 8. 有界队列背压计数守恒：极小队列高突发写入不阻塞、不崩，written + dropped == total
    {
      TempDirGuard tmp("backpressure");
      patrol::AuditLoggerConfig cfg;
      cfg.run_dir = tmp.path();
      cfg.max_queue_size = 2;
      cfg.max_file_bytes = 512;
      cfg.max_rotated_files = 2;
      cfg.flush_interval = std::chrono::milliseconds(10);

      patrol::AsyncAuditLogger logger(cfg);
      constexpr uint64_t kTotal = 500;
      uint64_t accepted = 0;
      for (uint64_t i = 0; i < kTotal; ++i) {
        if (logger.enqueue(std::to_string(i) + ",0,\"burst\",\"id\",\"\",0\n")) {
          ++accepted;
        }
      }
      logger.stop();

      check(logger.healthy(), "backpressure burst stays healthy");
      check(logger.written_lines() == accepted, "every accepted line is written");
      check(logger.written_lines() + logger.dropped_lines() == kTotal,
            "written + dropped equals total enqueue attempts");
    }

    std::cout << "PASS: " << checks << " async audit logger checks\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
