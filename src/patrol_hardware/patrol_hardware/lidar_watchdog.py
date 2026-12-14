"""监控真机 /scan 断流，超时后向卡死的 ydlidar_node 发 SIGTERM（必要时 SIGKILL）触发 launch respawn 自愈。"""
import os
from pathlib import Path
import signal
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

from patrol_hardware.lidar_watchdog_logic import LidarWatchdogPolicy, has_valid_scan


def find_target_pids(target_name: str) -> list[int]:
    """扫描 /proc 精准匹配当前用户的目标进程可执行文件名（跳过自身、父进程与僵尸进程）。"""
    uid = os.getuid()
    exclude = {os.getpid(), os.getppid()}
    pids = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit() or int(entry.name) in exclude:
            continue
        try:
            if entry.stat().st_uid != uid:
                continue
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
        except (ProcessLookupError, PermissionError):
            pass
    return sent


class LidarWatchdogNode(Node):
    def __init__(self):
        super().__init__('lidar_watchdog')
        self.topic = str(self.declare_parameter('topic', '/scan').value)
        self.target = str(self.declare_parameter('target', 'ydlidar_node').value)
        startup_grace = float(self.declare_parameter('startup_grace_sec', 15.0).value)
        timeout = float(self.declare_parameter('timeout_sec', 3.0).value)
        cooldown = float(self.declare_parameter('cooldown_sec', 18.0).value)
        kill_escalate = float(self.declare_parameter('kill_escalate_sec', 2.5).value)

        self.policy = LidarWatchdogPolicy(
            started_at=time.monotonic(),
            startup_grace=startup_grace,
            timeout=timeout,
            cooldown=cooldown,
            kill_escalate=kill_escalate,
        )

        self.create_subscription(LaserScan, self.topic, self._on_scan, qos_profile_sensor_data)
        self.create_timer(0.5, self._on_tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f'LidarWatchdog: topic={self.topic}, target={self.target}, '
            f'timeout={timeout:.1f}s, cooldown={cooldown:.1f}s, '
            f'grace={startup_grace:.1f}s'
        )

    def _on_scan(self, msg: LaserScan):
        if not has_valid_scan(msg.ranges, msg.range_min, msg.range_max):
            return
        if self.policy.on_valid_scan(time.monotonic()):
            self.get_logger().info(f'{self.topic} recovered (auto-restarts={self.policy.restarts})')

    def _on_tick(self):
        now = time.monotonic()
        if not self.policy.needs_process_check(now):
            return

        pids = find_target_pids(self.target)
        to_sigkill, to_sigterm = self.policy.evaluate(now, pids)

        for pid in to_sigkill:
            if kill_pids([pid], signal.SIGKILL):
                self.get_logger().warn(f'{self.target} pid={pid} escalated to SIGKILL')

        if to_sigterm:
            age = self.policy.scan_age(now)
            sent = kill_pids(to_sigterm, signal.SIGTERM)
            if sent:
                self.policy.record_sigterm(sent, now)
                self.get_logger().warn(
                    f'{self.topic} stale {age:.1f}s -> SIGTERM {self.target} pids={sent} '
                    f'(#{self.policy.restarts})'
                )


def main():
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    previous = {
        sig: signal.signal(sig, request_stop)
        for sig in (signal.SIGINT, signal.SIGTERM)
    }
    node = None
    try:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = LidarWatchdogNode()
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
