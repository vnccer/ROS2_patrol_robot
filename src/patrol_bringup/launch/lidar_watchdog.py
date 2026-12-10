#!/usr/bin/env python3
"""监控真机 /scan 断流，超时后向卡死的 ydlidar_node 发 SIGTERM（必要时 SIGKILL）触发 launch respawn 自愈。"""
import argparse
import math
import os
import signal
import time
from pathlib import Path


def find_target_pids(target_name: str) -> list[int]:
    """扫描 /proc 精准匹配进程可执行文件名（跳过自身、父进程与僵尸进程）。"""
    exclude = {os.getpid(), os.getppid()}
    pids = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit() or int(entry.name) in exclude:
            continue
        try:
            stat = (entry / 'stat').read_text(encoding='utf-8', errors='ignore')
            rp = stat.rfind(')')
            if rp != -1 and stat[rp + 2:rp + 3] == 'Z':
                continue
            argv = [p.decode('utf-8', errors='ignore') for p in (entry / 'cmdline').read_bytes().split(b'\x00') if p]
        except OSError:
            continue
        if argv and os.path.basename(argv[0]) == target_name:
            pids.append(int(entry.name))
    return pids


def kill_pids(pids: list[int], sig: int) -> list[int]:
    sent = []
    for pid in pids:
        try:
            os.kill(pid, sig)
            sent.append(pid)
        except ProcessLookupError:
            pass
    return sent


def main():
    parser = argparse.ArgumentParser(description='Watch /scan and restart hung ydlidar_node.')
    parser.add_argument('--topic', default='/scan')
    parser.add_argument('--target', default='ydlidar_node')
    parser.add_argument('--startup-grace', type=float, default=10.0)
    parser.add_argument('--timeout', type=float, default=3.0)
    parser.add_argument('--cooldown', type=float, default=10.0)
    parser.add_argument('--kill-escalate', type=float, default=2.5)
    args, _ = parser.parse_known_args()

    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class LidarWatchdogNode(Node):
        def __init__(self):
            super().__init__('lidar_watchdog')
            self.started_at = time.monotonic()
            self.last_scan_at = None
            self.last_restart_at = None
            self.stale = False
            self.restarts = 0
            self.pending_kill: dict[int, float] = {}

            self.create_subscription(LaserScan, args.topic, self._on_scan, qos_profile_sensor_data)
            self.create_timer(0.5, self._on_tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.get_logger().info(
                f'LidarWatchdog: topic={args.topic}, target={args.target}, '
                f'timeout={args.timeout:.1f}s, grace={args.startup_grace:.1f}s'
            )

        def _on_scan(self, msg: LaserScan):
            if not any(math.isfinite(r) and r >= msg.range_min for r in msg.ranges):
                return
            self.last_scan_at = time.monotonic()
            self.pending_kill.clear()
            if self.stale:
                self.stale = False
                self.get_logger().info(f'/scan recovered (auto-restarts={self.restarts})')

        def _on_tick(self):
            now = time.monotonic()
            pids = find_target_pids(args.target)
            live = set(pids)

            for pid in list(self.pending_kill):
                if pid not in live:
                    self.pending_kill.pop(pid, None)
                elif now - self.pending_kill[pid] >= args.kill_escalate:
                    self.pending_kill.pop(pid, None)
                    if kill_pids([pid], signal.SIGKILL):
                        self.get_logger().warn(f'{args.target} pid={pid} escalated to SIGKILL')

            if now - self.started_at < args.startup_grace:
                return
            if self.last_restart_at is not None and now - self.last_restart_at < args.cooldown:
                return
            age = now - (self.last_scan_at if self.last_scan_at is not None else self.started_at)
            if age < args.timeout or not pids:
                return

            sent = kill_pids(pids, signal.SIGTERM)
            if sent:
                self.stale = True
                self.last_restart_at = now
                self.restarts += 1
                for pid in sent:
                    self.pending_kill[pid] = now
                self.get_logger().warn(
                    f'/scan stale {age:.1f}s -> SIGTERM {args.target} pids={sent} (#{self.restarts})'
                )

    rclpy.init()
    node = LidarWatchdogNode()
    signal.signal(signal.SIGTERM, lambda *_: rclpy.ok() and rclpy.shutdown())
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
