"""Unit tests for dependency-free LiDAR stream watchdog policy."""
import math
import pytest

from patrol_hardware.lidar_watchdog_logic import LidarWatchdogPolicy, has_valid_scan


def test_has_valid_scan():
    assert has_valid_scan([0.0, 0.5, math.nan], 0.10, 8.0) is True
    assert has_valid_scan([math.inf], 0.10, 8.0) is True
    assert has_valid_scan([], 0.10, 8.0) is False
    assert has_valid_scan([0.0, 0.05, 9.0, math.nan, -math.inf], 0.10, 8.0) is False
    # Unbounded range_max still accepts finite readings >= range_min
    assert has_valid_scan([2.5], 0.10, 0.0) is True


def test_invalid_timings_rejected():
    for kwargs in (
        {'startup_grace': -1.0},
        {'timeout': 0.0},
        {'cooldown': -2.0},
        {'kill_escalate': math.nan},
    ):
        with pytest.raises(ValueError):
            LidarWatchdogPolicy(started_at=0.0, **kwargs)


def test_startup_grace_prevents_premature_restart():
    p = LidarWatchdogPolicy(started_at=100.0, startup_grace=15.0, timeout=3.0, cooldown=18.0)
    assert p.needs_process_check(114.9) is False
    assert p.evaluate(114.9, [1234]) == ([], [])

    # Once startup grace expires without scans, restart triggers
    assert p.needs_process_check(115.0) is True
    assert p.evaluate(115.0, [1234]) == ([], [1234])


def test_stale_triggers_sigterm_cooldown_and_sigkill_escalation():
    p = LidarWatchdogPolicy(
        started_at=0.0,
        startup_grace=15.0,
        timeout=3.0,
        cooldown=18.0,
        kill_escalate=2.5,
    )
    assert p.on_valid_scan(14.0) is False
    assert p.needs_process_check(16.9) is False

    # Stale at 17.0s (age == 3.0s)
    to_kill, to_term = p.evaluate(17.0, [4200])
    assert to_kill == []
    assert to_term == [4200]
    p.record_sigterm([4200], 17.0)
    assert p.stale is True
    assert p.restarts == 1

    # During cooldown, do not re-SIGTERM, and wait for kill_escalate before SIGKILL
    assert p.evaluate(19.0, [4200]) == ([], [])

    # After 2.5s still alive -> escalate to SIGKILL
    to_kill, to_term = p.evaluate(19.5, [4200])
    assert to_kill == [4200]
    assert to_term == []

    # Respawned PID appears during cooldown -> must NOT be killed before 18s cooldown finishes
    assert p.needs_process_check(34.9) is False
    assert p.evaluate(34.9, [4300]) == ([], [])

    # Cooldown ends at 17.0 + 18.0 = 35.0s; if still no scan, trigger second restart
    assert p.evaluate(35.0, [4300]) == ([], [4300])


def test_recovery_clears_stale_and_pending_kill():
    p = LidarWatchdogPolicy(started_at=0.0, startup_grace=10.0, timeout=3.0, cooldown=18.0)
    p.record_sigterm([5000], 13.0)
    assert p.stale is True
    assert p.pending_kill == {5000: 13.0}

    assert p.on_valid_scan(14.0) is True
    assert p.stale is False
    assert p.pending_kill == {}
    # Subsequent healthy scans do not report another recovery
    assert p.on_valid_scan(14.5) is False
