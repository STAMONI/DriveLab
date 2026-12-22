"""Check the charging-triggered relocalization state machine."""

import math

import pytest

from fishbot_bringup.charge_logic import (DONE, SEEDING, WAITING,
                                          ChargeRelocalizer, angle_diff)

DOCK = (4.208, 1.278, math.radians(-77.6))


def make(**overrides):
    args = dict(
        charge_status=1,
        min_charge_seconds=3.0,
        speed_epsilon=0.02,
        dock=DOCK,
        tolerance_xy=0.12,
        tolerance_yaw=0.18,
        stable_samples=3,
        timeout=15.0,
        nomotion_interval=1.0,
        nomotion_max_updates=20,
        cooldown_seconds=30.0,
    )
    args.update(overrides)
    return ChargeRelocalizer(**args)


def start_charging(machine, now, speed=0.0):
    machine.on_battery(now, 1)
    machine.on_odom(now, speed)


def at(machine, now, speed=0.0):
    """/odom publishes at 20 Hz; refresh it before every tick."""
    machine.on_odom(now, speed)
    return machine.tick(now)


def test_angle_diff_wraps_across_pi():
    assert angle_diff(math.radians(179), math.radians(-179)) == pytest.approx(
        math.radians(-2.0))
    assert angle_diff(math.radians(-90), math.radians(270)) == pytest.approx(0.0)


def test_digital_twin_waits_for_min_charge_time_and_stationarity():
    machine = make()
    machine.on_battery(0.0, 0)
    machine.on_odom(0.0, 0.0)
    assert machine.tick(1.0) == []

    start_charging(machine, 2.0)
    assert at(machine, 4.9) == []  # 2.9 s < 3.0 s
    assert at(machine, 5.0) == ['set_pose']
    assert machine.state == SEEDING


def test_moving_robot_never_relocalizes():
    machine = make()
    start_charging(machine, 0.0, speed=0.4)
    assert machine.tick(10.0) == []
    assert machine.state == WAITING


def test_stale_or_missing_odometry_blocks_auto_trigger():
    machine = make()
    machine.on_battery(0.0, 1)
    assert machine.tick(10.0) == []  # 没收到 /odom，不知道是否静止


def test_converges_after_stable_samples():
    machine = make()
    start_charging(machine, 0.0)
    assert at(machine, 3.0) == ['set_pose']
    assert at(machine, 3.1) == ['nomotion']
    machine.on_amcl_pose(3.1, *DOCK)
    assert at(machine, 3.2) == []
    assert at(machine, 3.3) == []
    assert at(machine, 3.4) == ['converged']
    assert machine.state == DONE


def test_wrong_pose_keeps_stabilizing_counter_at_zero():
    machine = make()
    start_charging(machine, 0.0)
    at(machine, 3.0)
    machine.on_amcl_pose(3.1, 0.0, 0.0, 0.0)
    for tick_at in (3.2, 3.3, 3.4, 3.5):
        assert at(machine, tick_at) != ['converged']
    assert machine.state == SEEDING


def test_timeout_can_fall_back_to_global_relocalization_once():
    machine = make(fallback_global=True)
    start_charging(machine, 0.0)
    at(machine, 3.0)
    assert at(machine, 18.1) == ['global']
    assert at(machine, 33.2) == ['timeout']
    assert machine.state == DONE


def test_timeout_without_fallback_reports_timeout_only():
    machine = make()
    start_charging(machine, 0.0)
    at(machine, 3.0)
    assert at(machine, 18.1) == ['timeout']
    assert machine.last_failure == 'timeout'


def test_leaving_dock_resets_and_cooldown_blocks_immediate_retrigger():
    machine = make()
    start_charging(machine, 0.0)
    at(machine, 3.0)
    machine.on_amcl_pose(3.1, *DOCK)
    for tick_at in (3.2, 3.3):
        at(machine, tick_at)
    assert at(machine, 3.4) == ['converged']

    machine.on_battery(4.0, 0)  # 拔枪
    assert machine.state == WAITING
    start_charging(machine, 5.0)  # 5 s 后重新充上
    assert at(machine, 10.0) == []  # 还在 30 s 冷却里
    assert at(machine, 35.0) == ['set_pose']


def test_manual_trigger_works_outside_charging_but_needs_stationary():
    machine = make()
    machine.on_odom(0.0, 0.05)
    assert machine.trigger(1.0) is True
    assert machine.tick(1.1) == []
    machine.on_odom(1.2, 0.0)
    assert machine.tick(1.3) == ['set_pose']


def test_manual_trigger_rejected_while_seeding():
    machine = make()
    start_charging(machine, 0.0)
    at(machine, 3.0)
    assert machine.trigger(3.5) is False


def test_nomotion_requests_are_bounded_then_timeout():
    machine = make(timeout=60.0, nomotion_max_updates=3, nomotion_interval=1.0)
    start_charging(machine, 0.0)
    at(machine, 3.0)
    sent = 0
    for tick_at in (3.1, 4.2, 5.3):
        events = at(machine, tick_at)
        sent += events.count('nomotion')
    assert sent == 3  # 用满 nomotion_max_updates 次
    assert at(machine, 6.4) == ['timeout']


def test_invalid_parameters_are_rejected():
    with pytest.raises(ValueError):
        make(timeout=0)
    with pytest.raises(ValueError):
        make(tolerance_xy=0)
    with pytest.raises(ValueError):
        make(nomotion_interval=0.1)
    with pytest.raises(ValueError):
        make(stable_samples=0)


def test_dock_pose_roundtrip():
    machine = make()
    assert machine.dock_pose() == DOCK
