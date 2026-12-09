#!/usr/bin/env python3
"""自动监控真机 /scan 断流并触发 ydlidar_node 自愈重启的轻量看门狗。

配合 real_hardware.launch.py 中 ydlidar_node 的 respawn=True 使用：
当 ESP-12F Wi-Fi TCP 闪断导致 ydlidar_node 卡死（进程不退出但 /scan 停更）时，
连续超时超过 timeout_sec 后自动向目标进程发送 SIGTERM；若 2.5 秒后仍未退出则升级 SIGKILL，
由 launch 自动在 2 秒后拉起恢复，无需手动执行 scripts/real.sh fix-lidar。
"""
import argparse
import math
import os
import signal
import time
from pathlib import Path


class WatchdogPolicy:
    """无 ROS 依赖的纯状态判定逻辑，便于单测与排查。"""

    def __init__(self, started_at: float, startup_grace_sec: float = 10.0,
                 timeout_sec: float = 3.0, cooldown_sec: float = 10.0):
        if not all(math.isfinite(v) and v > 0 for v in (startup_grace_sec, timeout_sec, cooldown_sec)):
            raise ValueError('watchdog timings must be finite and positive')
        self.started_at = started_at
        self.startup_grace_sec = startup_grace_sec
        self.timeout_sec = timeout_sec
        self.cooldown_sec = cooldown_sec
        self.last_scan_at = None
        self.last_restart_at = None
        self.stale = False
        self.restart_count = 0

    def on_valid_scan(self, now: float) -> bool:
        """收到有效激光帧；若刚从断流中恢复返回 True。"""
        recovered = self.stale
        self.last_scan_at = now
        self.stale = False
        return recovered

    def check_stale(self, now: float) -> tuple[bool, float]:
        """纯判定（不修改计数/冷却）：返回 (是否到期应重启, 已失联时长秒)。"""
        if now - self.started_at < self.startup_grace_sec:
            return False, 0.0
        if self.last_restart_at is not None and now - self.last_restart_at < self.cooldown_sec:
            return False, 0.0

        ref = self.last_scan_at if self.last_scan_at is not None else self.started_at
        age = now - ref
        return (age >= self.timeout_sec), age

    def record_restart(self, now: float) -> int:
        """实际发出重启信号后再记账并进入冷却，避免目标未启动时误扣冷却。"""
        self.stale = True
        self.last_restart_at = now
        self.restart_count += 1
        return self.restart_count


def _is_zombie(proc_dir: Path) -> bool:
    try:
        stat = (proc_dir / 'stat').read_text(encoding='utf-8', errors='ignore')
    except OSError:
        return True
    rparen = stat.rfind(')')
    if rparen == -1 or rparen + 2 >= len(stat):
        return False
    return stat[rparen + 2] == 'Z'


def find_target_pids(target_name: str, exclude_pids: set[int]) -> list[int]:
    """扫描 /proc 精准匹配可执行文件名（跳过自身、父进程与僵尸进程），避免 pkill -f 误伤。"""
    matched = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid in exclude_pids or _is_zombie(entry):
            continue
        try:
            raw = (entry / 'cmdline').read_bytes()
        except OSError:
            continue
        if not raw:
            continue
        argv = [part.decode('utf-8', errors='ignore') for part in raw.split(b'\x00') if part]
        if not argv:
            continue
        if os.path.basename(argv[0]) == target_name:
            matched.append(pid)
    return matched


def send_signal_to_pids(pids: list[int], sig: int) -> list[int]:
    sent = []
    for pid in pids:
        try:
            os.kill(pid, sig)
            sent.append(pid)
        except ProcessLookupError:
            pass
    return sent


def parse_args():
    parser = argparse.ArgumentParser(description='Watch /scan and restart hung ydlidar_node.')
    parser.add_argument('--topic', default='/scan')
    parser.add_argument('--target', default='ydlidar_node')
    parser.add_argument('--startup-grace', type=float, default=10.0)
    parser.add_argument('--timeout', type=float, default=3.0)
    parser.add_argument('--cooldown', type=float, default=10.0)
    parser.add_argument('--kill-escalate', type=float, default=2.5)
    args, _ = parser.parse_known_args()
    return args


def main():
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class LidarWatchdogNode(Node):
        def __init__(self, args):
            super().__init__('lidar_watchdog')
            self.target_name = args.target
            self.kill_escalate_sec = args.kill_escalate
            self.pending_sigkill: dict[int, float] = {}
            self.policy = WatchdogPolicy(
                started_at=time.monotonic(),
                startup_grace_sec=args.startup_grace,
                timeout_sec=args.timeout,
                cooldown_sec=args.cooldown,
            )
            self.sub = self.create_subscription(
                LaserScan, args.topic, self._on_scan, qos_profile_sensor_data
            )
            self.clock = Clock(clock_type=ClockType.STEADY_TIME)
            self.timer = self.create_timer(0.5, self._on_tick, clock=self.clock)
            self.get_logger().info(
                f'LidarWatchdog started: topic={args.topic}, target={args.target}, '
                f'grace={args.startup_grace:.1f}s, timeout={args.timeout:.1f}s, '
                f'cooldown={args.cooldown:.1f}s, sigkill_after={args.kill_escalate:.1f}s'
            )

        def _on_scan(self, msg: LaserScan):
            if not msg.ranges:
                return
            if not any(math.isfinite(r) and r >= msg.range_min for r in msg.ranges):
                return
            self.pending_sigkill.clear()
            if self.policy.on_valid_scan(time.monotonic()):
                self.get_logger().info(
                    f'/scan recovered (total auto-restarts: {self.policy.restart_count})'
                )

        def _check_sigkill_escalation(self, now: float, live_pids: set[int]):
            for pid in list(self.pending_sigkill):
                if pid not in live_pids:
                    self.pending_sigkill.pop(pid, None)
                elif now - self.pending_sigkill[pid] >= self.kill_escalate_sec:
                    sent = send_signal_to_pids([pid], signal.SIGKILL)
                    self.pending_sigkill.pop(pid, None)
                    if sent:
                        self.get_logger().warn(
                            f'{self.target_name} pid={pid} ignored SIGTERM for '
                            f'{self.kill_escalate_sec:.1f}s -> escalated to SIGKILL'
                        )

        def _on_tick(self):
            now = time.monotonic()
            exclude = {os.getpid(), os.getppid()}
            pids = find_target_pids(self.target_name, exclude)
            if self.pending_sigkill:
                self._check_sigkill_escalation(now, set(pids))

            due, age = self.policy.check_stale(now)
            if not due:
                return
            if not pids:
                self.get_logger().warn(
                    f'/scan stale for {age:.1f}s, no running {self.target_name} found; waiting for respawn...'
                )
                return
            sent = send_signal_to_pids(pids, signal.SIGTERM)
            if not sent:
                return
            count = self.policy.record_restart(now)
            for pid in sent:
                self.pending_sigkill[pid] = now
            self.get_logger().warn(
                f'/scan stale for {age:.1f}s -> sent SIGTERM to {self.target_name} pids={sent} '
                f'(auto-restart #{count})'
            )

    args = parse_args()
    rclpy.init()
    node = LidarWatchdogNode(args)

    def _handle_stop(_signum, _frame):
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGTERM, _handle_stop)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
