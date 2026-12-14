"""Unit tests for dependency-free velocity watchdog policy."""
import math
import pytest

from patrol_safety.guard_logic import GuardPolicy


def _prime_healthy(policy: GuardPolicy, now: float = 10.0, v: float = 0.2, w: float = 0.5):
    policy.permit(True, now)
    policy.odom_at = now
    policy.scan_at = now
    policy.velocity(v, w, now)


def test_invalid_limits_rejected():
    for args in (
        (0.0, 1.0, 0.5),
        (-0.1, 1.0, 0.5),
        (0.26, 0.0, 0.5),
        (0.26, 1.0, -0.5),
        (math.nan, 1.0, 0.5),
        (0.26, math.inf, 0.5),
    ):
        with pytest.raises(ValueError):
            GuardPolicy(*args)


def test_default_stopped_until_all_four_inputs_fresh():
    p = GuardPolicy(max_linear=0.26, max_angular=1.0, timeout=0.5)
    assert p.output(10.0) == (0.0, 0.0)

    # Missing odom / scan / command
    p.permit(True, 10.0)
    assert p.output(10.0) == (0.0, 0.0)

    p.velocity(0.2, 0.4, 10.0)
    assert p.output(10.0) == (0.0, 0.0)

    p.odom_at = 10.0
    assert p.output(10.0) == (0.0, 0.0)

    p.scan_at = 10.0
    assert p.output(10.0) == (0.2, 0.4)


def test_velocity_clamping_both_signs():
    p = GuardPolicy(max_linear=0.38, max_angular=1.45, timeout=0.8)
    _prime_healthy(p, now=10.0, v=0.9, w=-2.5)
    assert p.output(10.2) == (0.38, -1.45)

    p.velocity(-0.9, 2.5, 10.3)
    assert p.output(10.4) == (-0.38, 1.45)


@pytest.mark.parametrize('stale_channel', ['command_at', 'permit_at', 'odom_at', 'scan_at'])
def test_any_stale_channel_stops_robot(stale_channel):
    p = GuardPolicy(max_linear=0.26, max_angular=1.0, timeout=0.5)
    _prime_healthy(p, now=10.0, v=0.2, w=0.5)
    # Exact boundary still passes
    assert p.output(10.5) == (0.2, 0.5)

    # Refresh the other three channels, leaving one stale
    now = 10.6
    p.permit(True, now)
    p.odom_at = now
    p.scan_at = now
    p.velocity(0.2, 0.5, now)
    setattr(p, stale_channel, now - 0.51)

    assert p.output(now) == (0.0, 0.0)


def test_permit_revocation_and_regrant_do_not_replay_old_command():
    p = GuardPolicy(max_linear=0.26, max_angular=1.0, timeout=0.5)
    _prime_healthy(p, now=10.0, v=0.2, w=0.4)
    assert p.output(10.1) == (0.2, 0.4)

    # Revoking permit immediately stops and clears stored command
    p.permit(False, 10.2)
    assert p.output(10.2) == (0.0, 0.0)

    # Commands sent while not permitted must be discarded
    p.velocity(0.2, 0.4, 10.25)
    p.permit(True, 10.3)
    assert p.output(10.3) == (0.0, 0.0)

    # Fresh command after permit re-granted works again
    p.velocity(0.15, -0.3, 10.35)
    assert p.output(10.35) == (0.15, -0.3)


@pytest.mark.parametrize('bad_v,bad_w', [
    (math.nan, 0.0),
    (0.1, math.nan),
    (math.inf, 0.0),
    (0.0, -math.inf),
])
def test_non_finite_velocity_invalidates_command(bad_v, bad_w):
    p = GuardPolicy(max_linear=0.26, max_angular=1.0, timeout=0.5)
    _prime_healthy(p, now=10.0, v=0.2, w=0.3)
    assert p.output(10.1) == (0.2, 0.3)

    p.velocity(bad_v, bad_w, 10.2)
    assert p.output(10.2) == (0.0, 0.0)
