"""Dependency-free LiDAR stream watchdog policy."""
import math
from typing import Iterable


def has_valid_scan(ranges: Iterable[float], range_min: float, range_max: float) -> bool:
    """Return True if at least one beam is a valid finite measurement or +inf."""
    has_max = math.isfinite(range_max) and range_max > range_min
    return any(
        (math.isfinite(r) and r >= range_min and (not has_max or r <= range_max))
        or (math.isinf(r) and r > 0.0)
        for r in ranges
    )


class LidarWatchdogPolicy:
    """Track /scan freshness, cooldown and SIGTERM -> SIGKILL escalation."""

    def __init__(
        self,
        started_at: float,
        startup_grace: float = 15.0,
        timeout: float = 3.0,
        cooldown: float = 18.0,
        kill_escalate: float = 2.5,
    ):
        if not all(
            math.isfinite(v) and v > 0.0
            for v in (timeout, cooldown, kill_escalate)
        ) or not (math.isfinite(startup_grace) and startup_grace >= 0.0):
            raise ValueError('watchdog timings must be finite and valid')
        self.started_at = started_at
        self.startup_grace = startup_grace
        self.timeout = timeout
        self.cooldown = cooldown
        self.kill_escalate = kill_escalate
        self.last_scan_at: float | None = None
        self.last_restart_at: float | None = None
        self.stale = False
        self.restarts = 0
        self.pending_kill: dict[int, float] = {}

    def on_valid_scan(self, now: float) -> bool:
        """Record a valid scan frame. Returns True if recovering from a stale state."""
        self.last_scan_at = now
        self.pending_kill.clear()
        if self.stale:
            self.stale = False
            return True
        return False

    def scan_age(self, now: float) -> float:
        ref = self.last_scan_at if self.last_scan_at is not None else self.started_at
        return now - ref

    def ready_to_restart(self, now: float) -> bool:
        return (
            now - self.started_at >= self.startup_grace
            and (self.last_restart_at is None or now - self.last_restart_at >= self.cooldown)
            and self.scan_age(now) >= self.timeout
        )

    def needs_process_check(self, now: float) -> bool:
        return bool(self.pending_kill) or self.ready_to_restart(now)

    def evaluate(self, now: float, live_pids: list[int]) -> tuple[list[int], list[int]]:
        """Decide which PIDs should receive SIGKILL escalation and SIGTERM restart."""
        live = set(live_pids)
        to_sigkill: list[int] = []
        for pid in list(self.pending_kill):
            if pid not in live:
                self.pending_kill.pop(pid, None)
            elif now - self.pending_kill[pid] >= self.kill_escalate:
                self.pending_kill.pop(pid, None)
                to_sigkill.append(pid)

        to_sigterm = list(live_pids) if (self.ready_to_restart(now) and live_pids) else []
        return to_sigkill, to_sigterm

    def record_sigterm(self, sent_pids: list[int], now: float) -> None:
        if not sent_pids:
            return
        self.stale = True
        self.last_restart_at = now
        self.restarts += 1
        for pid in sent_pids:
            self.pending_kill[pid] = now
