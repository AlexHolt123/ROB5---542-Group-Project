# ORIGIN: NEW - written for ROB5.
"""Unit tests for the per-finger state machine (no ROS needed)."""
from hand_driver.tactile_digit import (
    APPROACH, FORCE, OPEN, RELEASE, DigitSettings, TactileDigit,
)

DT = 0.05


def make():
    return TactileDigit("Index", DigitSettings())


def test_open_follows_preshape():
    d = make()
    d.set_preshape(0.3)
    goal, torque = d.step(DT, 0.0, 0.0, 0.0, 0.0)
    assert d.state == OPEN
    assert goal == 0.3
    assert torque == DigitSettings().preshape_torque_nm


def test_approach_closes_until_contact_then_force():
    d = make()
    d.close(0.0)
    assert d.state == APPROACH
    measured = 0.0
    for _ in range(10):
        goal, torque = d.step(DT, measured, 0.0, 0.0, 99.0)
        measured = goal
    assert 0.0 < goal < 1.0
    assert torque == DigitSettings().approach_torque_nm
    d.step(DT, measured, 1.2, 0.0, 0.0)
    assert d.state == FORCE


def test_force_follows_command_and_limits_lead():
    d = make()
    d.close(0.5)
    d.step(DT, 0.5, 1.0, 0.0, 0.0)
    assert d.state == FORCE
    # Finger is blocked at 0.5: goal must not run more than max_goal_lead ahead.
    for _ in range(100):
        goal, _ = d.step(DT, 0.5, 1.0, 1.0, 0.0)
    assert abs(goal - 0.6) < 1e-9
    # Negative command opens.
    goal, _ = d.step(DT, 0.5, 1.0, -1.0, 0.0)
    assert goal < 0.6


def test_stale_command_holds():
    d = make()
    d.close(0.5)
    d.step(DT, 0.5, 1.0, 0.0, 0.0)
    goal_before, _ = d.step(DT, 0.5, 1.0, 0.0, 0.0)
    goal_after, _ = d.step(DT, 0.5, 1.0, 1.0, 10.0)
    assert goal_after == goal_before


def test_contact_lost_goes_back_to_approach():
    d = make()
    d.close(0.5)
    d.step(DT, 0.5, 1.0, 0.0, 0.0)
    for _ in range(10):
        d.step(DT, 0.5, 0.0, 0.0, 0.0)
    assert d.state == APPROACH


def test_release_ramps_back_to_open():
    d = make()
    d.set_preshape(0.1)
    d.close(0.1)
    d.goal = 0.6  # finger has closed to 0.6
    d.open()
    assert d.state == RELEASE
    goal, _ = d.step(DT, 0.6, 0.0, 0.0, 0.0)
    # Moves toward the preshape by release_speed * dt, not in one jump.
    assert abs((0.6 - goal) - DigitSettings().release_speed * DT) < 1e-9
    for _ in range(200):
        goal, _ = d.step(DT, goal, 0.0, 0.0, 0.0)
        if d.state == OPEN:
            break
    assert d.state == OPEN
    assert abs(goal - 0.1) <= DigitSettings().release_tolerance
