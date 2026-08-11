"""Pure tests for gesture-to-Mirobot routing and safety gates."""

from mirobot_gesture_control.control_logic import (
    ACTION_MOVE_TO_PICK,
    ACTION_PUMP_OFF,
    ACTION_PUMP_ON,
    ACTION_READY,
    ACTION_RETURN_TO_START,
    GestureActionPlanner,
    normalize_action,
)

import pytest


@pytest.mark.parametrize(
    ('command', 'action'),
    [
        ('Thumb_Up', ACTION_PUMP_ON),
        ('thumb_down', ACTION_PUMP_OFF),
        ('Closed_Fist', ACTION_MOVE_TO_PICK),
        ('return_to_start', ACTION_RETURN_TO_START),
        ('Open_Palm', ACTION_READY),
        ('READY', ACTION_READY),
    ],
)
def test_gesture_names_and_action_strings_are_accepted(
    command: str,
    action: str,
) -> None:
    """The controller accepts both sides of the documented mapping."""
    assert normalize_action(command) == action


def test_unknown_command_is_harmless() -> None:
    """Unsupported strings never produce output and cancel an old READY."""
    planner = GestureActionPlanner(
        controller_dry_run=True,
        driver_dry_run=True,
    )
    planner.handle('READY', now=1.0)

    decision = planner.handle('Pointing_Up', now=1.1)

    assert decision.dispatch is False
    assert decision.reason == 'unsupported_command'
    assert planner.ready is False


def test_ready_is_one_shot_and_pump_on_requires_it() -> None:
    """Pump ON needs READY and consumes the deliberate one-shot arm."""
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=True,
    )
    planner.update_robot_state(
        driver_dry_run=True,
        motion_enabled=True,
        busy=False,
    )

    blocked = planner.handle('Thumb_Up', now=1.0)
    armed = planner.handle('Open_Palm', now=1.1)
    sent = planner.handle('Thumb_Up', now=1.2)
    repeated = planner.handle('Thumb_Up', now=1.3)

    assert blocked.reason == 'not_ready'
    assert armed.reason == 'ready_armed'
    assert sent.dispatch is True
    assert sent.pump_enabled is True
    assert planner.ready is False
    assert repeated.reason == 'not_ready'


def test_pump_off_bypasses_ready_connection_and_hardware_gate() -> None:
    """PUMP_OFF remains routable as the sole real-driver gate exception."""
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=False,
        hardware_enabled=False,
    )

    decision = planner.handle('PUMP_OFF')

    assert decision.dispatch is True
    assert decision.pump_enabled is False
    assert planner.ready is False


def test_pump_off_cancels_an_existing_ready_arm() -> None:
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=True,
    )
    planner.update_robot_state(
        driver_dry_run=True,
        motion_enabled=True,
        busy=False,
    )
    planner.handle('READY', now=1.0)

    stopped = planner.handle('PUMP_OFF', now=1.1)
    later = planner.handle('PUMP_ON', now=1.2)

    assert stopped.dispatch is True
    assert planner.ready is False
    assert later.reason == 'not_ready'


def test_controller_dry_run_blocks_every_actual_output() -> None:
    """Even PUMP_OFF cannot leave the node in controller dry-run mode."""
    planner = GestureActionPlanner(
        controller_dry_run=True,
        driver_dry_run=True,
    )

    decision = planner.handle('Thumb_Down')

    assert decision.dispatch is False
    assert decision.reason == 'controller_dry_run'


def test_real_pump_on_requires_connection_and_hardware_enable() -> None:
    """A real pump ON needs verified healthy state and hardware enable."""
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=False,
        hardware_enabled=False,
    )
    planner.update_robot_state(
        driver_dry_run=False,
        connected=True,
        motion_enabled=True,
        busy=False,
    )

    planner.handle('READY', now=1.0)
    disabled = planner.handle('PUMP_ON', now=1.1)
    assert planner.ready is False
    planner.hardware_enabled = True
    planner.handle('READY', now=1.2)
    sent = planner.handle('PUMP_ON', now=1.3)

    assert disabled.reason == 'hardware_not_enabled'
    assert sent.dispatch is True
    assert planner.ready is False


@pytest.mark.parametrize(
    ('state', 'reason'),
    [
        ({}, 'driver_mode_unknown'),
        (
            {
                'driver_dry_run': False,
                'connected': False,
                'motion_enabled': True,
                'busy': False,
            },
            'driver_not_connected',
        ),
        (
            {
                'driver_dry_run': False,
                'connected': True,
                'motion_enabled': False,
                'busy': False,
            },
            'motion_not_enabled',
        ),
        (
            {
                'driver_dry_run': False,
                'connected': True,
                'motion_enabled': True,
                'busy': True,
            },
            'robot_busy',
        ),
    ],
)
def test_ready_requires_a_verified_healthy_driver(
    state: dict[str, bool],
    reason: str,
) -> None:
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=False,
        hardware_enabled=True,
    )
    planner.update_robot_state(**state)

    decision = planner.handle('READY', now=2.0)

    assert decision.reason == reason
    assert planner.ready is False


def test_driver_dry_run_allows_unconfigured_example_motion() -> None:
    """Bundled driver dry-run can exercise the full topic path safely."""
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=True,
        pick_position_configured=False,
    )
    planner.update_robot_state(
        driver_dry_run=True,
        motion_enabled=True,
        busy=False,
    )
    planner.handle('Open_Palm', now=3.0)

    decision = planner.handle('Closed_Fist', now=3.1)

    assert decision.dispatch is True
    assert decision.target_position_m == pytest.approx((0.2, 0.0, 0.15))
    assert planner.ready is False


def test_real_motion_requires_validated_configured_position() -> None:
    """Example coordinates cannot reach a real driver while unconfigured."""
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=False,
        hardware_enabled=True,
        start_position_configured=False,
    )
    planner.update_robot_state(
        driver_dry_run=False,
        connected=True,
        motion_enabled=True,
        busy=False,
    )
    planner.handle('READY', now=4.0)

    blocked = planner.handle('Victory', now=4.1)
    assert planner.ready is False
    planner.start_position_configured = True
    planner.handle('READY', now=4.2)
    sent = planner.handle('RETURN_TO_START', now=4.3)

    assert blocked.reason == 'position_not_configured'
    assert planner.ready is False
    assert sent.dispatch is True
    assert sent.target_position_m == pytest.approx((0.2, 0.0, 0.22))


@pytest.mark.parametrize(
    'state_change',
    [
        {'motion_enabled': False},
        {'busy': True},
        {'connected': False},
    ],
)
def test_unhealthy_real_driver_state_clears_ready(
    state_change: dict[str, bool],
) -> None:
    """Disconnect, disable, or busy feedback immediately cancels READY."""
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=False,
        hardware_enabled=True,
    )
    planner.update_robot_state(
        driver_dry_run=False,
        connected=True,
        motion_enabled=True,
        busy=False,
    )
    planner.handle('READY', now=5.0)

    planner.update_robot_state(**state_change)
    decision = planner.handle('MOVE_TO_PICK', now=5.1)

    assert planner.ready is False
    assert decision.reason == 'not_ready'


def test_ready_expires_using_monotonic_elapsed_time() -> None:
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=True,
        ready_timeout_s=5.0,
    )
    planner.update_robot_state(
        driver_dry_run=True,
        motion_enabled=True,
        busy=False,
    )
    planner.handle('READY', now=10.0)

    decision = planner.handle('PUMP_ON', now=15.0)

    assert decision.reason == 'ready_expired'
    assert planner.ready is False


def test_driver_dry_run_report_is_required_and_must_match() -> None:
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=True,
    )
    planner.update_robot_state(motion_enabled=True, busy=False)
    unknown = planner.handle('READY', now=20.0)
    planner.update_robot_state(driver_dry_run=False)
    mismatch = planner.handle('READY', now=20.1)
    planner.update_robot_state(driver_dry_run=True)
    matched = planner.handle('READY', now=20.2)

    assert unknown.reason == 'driver_mode_unknown'
    assert mismatch.reason == 'driver_mode_mismatch'
    assert matched.reason == 'ready_armed'


def test_failed_supported_attempt_consumes_ready() -> None:
    """A READY token cannot survive a failed hardware gate for later reuse."""
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=False,
        hardware_enabled=False,
    )
    planner.update_robot_state(
        driver_dry_run=False,
        connected=True,
        motion_enabled=True,
        busy=False,
    )
    planner.handle('READY', now=30.0)

    failed = planner.handle('PUMP_ON', now=30.1)
    repeated = planner.handle('PUMP_ON', now=30.2)

    assert failed.reason == 'hardware_not_enabled'
    assert repeated.reason == 'not_ready'
    assert planner.ready is False


def test_position_validation_rejects_bad_parameter_values() -> None:
    """Malformed or non-finite ROS position parameters fail at startup."""
    with pytest.raises(ValueError):
        GestureActionPlanner(pick_position_m=(0.2, 0.0))
    with pytest.raises(ValueError):
        GestureActionPlanner(start_position_m=(0.2, 0.0, float('nan')))
    with pytest.raises(ValueError):
        GestureActionPlanner(ready_timeout_s=0.0)
