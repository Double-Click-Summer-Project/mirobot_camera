"""Pure tests for gesture and keyboard Mirobot routing safety gates."""

from mirobot_gesture_control.control_logic import (
    ACTION_KEYBOARD_CONTROL,
    ACTION_KEYBOARD_MOVE,
    ACTION_PUMP_OFF,
    ACTION_PUMP_ON,
    ACTION_RETURN_TO_START,
    GestureActionPlanner,
    JOINT_NAMES,
    normalize_action,
)

import pytest


def _healthy_dry_run_planner(**kwargs: object) -> GestureActionPlanner:
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=True,
        **kwargs,
    )
    planner.update_robot_state(
        driver_dry_run=True,
        motion_enabled=True,
        busy=False,
    )
    return planner


def _healthy_real_planner(**kwargs: object) -> GestureActionPlanner:
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=False,
        hardware_enabled=True,
        **kwargs,
    )
    planner.update_robot_state(
        driver_dry_run=False,
        connected=True,
        motion_enabled=True,
        busy=False,
    )
    return planner


def _ns(seconds: float) -> int:
    return round(seconds * 1_000_000_000)


def _gate(
    planner: GestureActionPlanner,
    active: bool,
    source_time: float,
    received_time: float | None = None,
    activation_time: float | None = None,
) -> bool:
    if activation_time is None:
        current_activation = planner._keyboard_activation_ns
        if current_activation is not None:
            activation_ns = current_activation
        elif active:
            activation_ns = _ns(source_time)
        else:
            activation_ns = planner._last_keyboard_activation_ns
    else:
        activation_ns = _ns(activation_time)
    return planner.update_keyboard_active(
        active,
        source_monotonic_ns=_ns(source_time),
        source_activation_ns=activation_ns,
        now=source_time if received_time is None else received_time,
    )


def _key(
    planner: GestureActionPlanner,
    key: str,
    source_time: float,
    received_time: float | None = None,
    activation_time: float | None = None,
):
    activation_ns = (
        planner._keyboard_activation_ns
        if activation_time is None
        else _ns(activation_time)
    )
    return planner.handle_keyboard(
        key,
        source_monotonic_ns=_ns(source_time),
        source_activation_ns=(
            0 if activation_ns is None else activation_ns
        ),
        now=source_time if received_time is None else received_time,
    )


@pytest.mark.parametrize(
    ('command', 'action'),
    [
        ('Thumb_Up', ACTION_PUMP_ON),
        ('thumb_down', ACTION_PUMP_OFF),
        ('return_to_start', ACTION_RETURN_TO_START),
        ('Open_Palm', ACTION_KEYBOARD_CONTROL),
        ('keyboard_control', ACTION_KEYBOARD_CONTROL),
    ],
)
def test_gesture_names_and_current_action_strings_are_accepted(
    command: str,
    action: str,
) -> None:
    assert normalize_action(command) == action


def test_old_ready_label_and_unknown_commands_are_unsupported() -> None:
    planner = _healthy_dry_run_planner()

    assert normalize_action('READY') is None
    assert normalize_action('MOVE_TO_PICK') is None
    decision = planner.handle('Pointing_Up')

    assert decision.dispatch is False
    assert decision.reason == 'unsupported_command'


def test_thumb_up_and_thumb_down_are_direct_actions() -> None:
    planner = _healthy_dry_run_planner()

    pump_on = planner.handle('Thumb_Up')
    pump_off = planner.handle('Thumb_Down')

    assert pump_on.dispatch is True
    assert pump_on.pump_enabled is True
    assert pump_off.dispatch is True
    assert pump_off.pump_enabled is False


def test_open_palm_reports_keyboard_state_without_robot_output() -> None:
    planner = _healthy_dry_run_planner()

    decision = planner.handle('Open_Palm')

    assert decision.action == ACTION_KEYBOARD_CONTROL
    assert decision.dispatch is False
    assert decision.reason == 'keyboard_control'
    assert decision.pump_enabled is None
    assert decision.target_position_m is None
    assert decision.joint_positions_rad is None


def test_closed_fist_is_explicitly_unsupported_and_has_no_output() -> None:
    planner = _healthy_dry_run_planner()

    decision = planner.handle('Closed_Fist')

    assert decision.action is None
    assert decision.dispatch is False
    assert decision.reason == 'unsupported_command'
    assert decision.pump_enabled is None
    assert decision.target_position_m is None
    assert decision.joint_positions_rad is None


def test_victory_dispatches_six_zero_joint_positions_once_per_event() -> None:
    planner = _healthy_dry_run_planner()

    decision = planner.handle('Victory')

    assert decision.action == ACTION_RETURN_TO_START
    assert decision.dispatch is True
    assert JOINT_NAMES == (
        'joint1',
        'joint2',
        'joint3',
        'joint4',
        'joint5',
        'joint6',
    )
    assert decision.joint_positions_rad == (0.0,) * 6
    assert decision.target_position_m is None


def test_pump_off_bypasses_connection_motion_and_hardware_gates() -> None:
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=False,
        hardware_enabled=False,
    )

    decision = planner.handle('PUMP_OFF')

    assert decision.dispatch is True
    assert decision.pump_enabled is False


def test_controller_dry_run_blocks_every_actual_output() -> None:
    planner = GestureActionPlanner(
        controller_dry_run=True,
        driver_dry_run=True,
    )

    pump = planner.handle('Thumb_Down')
    joints = planner.handle('Victory')

    assert pump.dispatch is False
    assert pump.reason == 'controller_dry_run'
    assert joints.dispatch is False
    assert joints.reason == 'controller_dry_run'
    assert joints.joint_positions_rad == (0.0,) * 6


def test_real_pump_on_requires_hardware_enable() -> None:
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

    decision = planner.handle('PUMP_ON')

    assert decision.dispatch is False
    assert decision.reason == 'hardware_not_enabled'


@pytest.mark.parametrize(
    ('state', 'reason'),
    [
        ({}, 'driver_mode_unknown'),
        ({'driver_dry_run': True}, 'driver_mode_mismatch'),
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
def test_direct_non_off_actions_require_a_verified_healthy_driver(
    state: dict[str, bool],
    reason: str,
) -> None:
    planner = GestureActionPlanner(
        controller_dry_run=False,
        driver_dry_run=False,
        hardware_enabled=True,
    )
    planner.update_robot_state(**state)

    pump = planner.handle('Thumb_Up')
    joints = planner.handle('Victory')

    assert pump.reason == reason
    assert joints.reason == reason


@pytest.mark.parametrize(
    ('key', 'expected'),
    [
        ('w', (0.205, 0.000, 0.220)),
        ('s', (0.195, 0.000, 0.220)),
        ('a', (0.200, 0.005, 0.220)),
        ('d', (0.200, -0.005, 0.220)),
        ('r', (0.200, 0.000, 0.225)),
        ('f', (0.200, 0.000, 0.215)),
    ],
)
def test_keyboard_keys_apply_expected_xyz_delta(
    key: str,
    expected: tuple[float, float, float],
) -> None:
    planner = _healthy_dry_run_planner()
    assert _gate(planner, True, 1.0) is True

    decision = _key(planner, key, 1.0, 1.1)

    assert decision.action == ACTION_KEYBOARD_MOVE
    assert decision.dispatch is True
    assert decision.target_position_m == pytest.approx(expected)


def test_dry_run_keyboard_position_accumulates_successful_steps() -> None:
    planner = _healthy_dry_run_planner(
        dry_run_initial_xyz_m=(0.3, 0.1, 0.2),
        keyboard_step_m=0.01,
    )
    assert _gate(planner, True, 2.0) is True

    first = _key(planner, 'W', 2.0, 2.1)
    assert _gate(planner, True, 2.2) is True
    second = _key(planner, 'a', 2.2)

    assert first.target_position_m == pytest.approx((0.31, 0.1, 0.2))
    assert second.target_position_m == pytest.approx((0.31, 0.11, 0.2))


def test_keyboard_is_blocked_when_inactive_or_explicitly_deactivated() -> None:
    planner = _healthy_dry_run_planner()

    never_active = _key(planner, 'w', 3.0)
    assert _gate(planner, True, 3.1) is True
    assert _gate(planner, False, 3.2) is True
    hand_lost = _key(planner, 'w', 3.2, 3.21)

    assert never_active.reason == 'keyboard_inactive'
    assert hand_lost.reason == 'keyboard_inactive'


def test_keyboard_heartbeat_expires_quickly() -> None:
    planner = _healthy_dry_run_planner(keyboard_active_timeout_s=0.3)
    assert _gate(planner, True, 4.0) is True

    fresh = _key(planner, 'w', 4.0, 4.299)
    assert _gate(planner, True, 5.0) is True
    expired = _key(planner, 'w', 5.0, 5.301)
    later = _key(planner, 'w', 5.0, 5.31)

    assert fresh.dispatch is True
    assert expired.reason == 'keyboard_active_timeout'
    assert later.reason == 'keyboard_inactive'


def test_unsupported_key_never_moves() -> None:
    planner = _healthy_dry_run_planner()
    assert _gate(planner, True, 6.0) is True

    decision = _key(planner, 'q', 6.0, 6.1)

    assert decision.dispatch is False
    assert decision.reason == 'unsupported_key'


def test_real_keyboard_requires_current_xyz_feedback() -> None:
    planner = _healthy_real_planner(xyz_feedback_timeout_s=0.5)
    assert _gate(planner, True, 10.0) is True

    unavailable = _key(planner, 'r', 10.0, 10.1)
    assert planner.update_xyz((0.25, 0.01, 0.18), now=10.2) is True
    assert _gate(planner, True, 10.2) is True
    fresh = _key(planner, 'r', 10.2, 10.3)
    assert _gate(planner, True, 10.8) is True
    stale = _key(planner, 'r', 10.8)

    assert unavailable.reason == 'xyz_unavailable'
    assert fresh.dispatch is True
    assert fresh.target_position_m == pytest.approx((0.25, 0.01, 0.185))
    assert stale.reason == 'xyz_feedback_stale'


@pytest.mark.parametrize(
    ('state_change', 'reason'),
    [
        ({'busy': True}, 'robot_busy'),
        ({'motion_enabled': False}, 'motion_not_enabled'),
        ({'connected': False}, 'driver_not_connected'),
        ({'driver_dry_run': True}, 'driver_mode_mismatch'),
    ],
)
def test_keyboard_preserves_driver_safety_gates(
    state_change: dict[str, bool],
    reason: str,
) -> None:
    planner = _healthy_real_planner()
    assert _gate(planner, True, 20.0) is True
    planner.update_xyz((0.2, 0.0, 0.2), now=20.0)
    planner.update_robot_state(**state_change)

    decision = _key(planner, 'w', 20.0, 20.1)

    assert decision.dispatch is False
    assert decision.reason == reason


def test_real_keyboard_preserves_hardware_gate() -> None:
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
    assert _gate(planner, True, 21.0) is True
    planner.update_xyz((0.2, 0.0, 0.2), now=21.0)

    decision = _key(planner, 'w', 21.0, 21.1)

    assert decision.dispatch is False
    assert decision.reason == 'hardware_not_enabled'


def test_invalid_xyz_feedback_is_discarded() -> None:
    planner = _healthy_real_planner()
    assert _gate(planner, True, 30.0) is True

    accepted = planner.update_xyz((0.2, float('nan'), 0.2), now=30.0)
    decision = _key(planner, 'w', 30.0, 30.1)

    assert accepted is False
    assert decision.reason == 'xyz_unavailable'


def test_gate_source_timestamps_are_fresh_and_strictly_increasing() -> None:
    planner = _healthy_dry_run_planner(keyboard_active_timeout_s=0.3)

    assert _gate(planner, True, 40.0) is True
    assert _gate(planner, False, 39.9, 40.1) is False
    assert planner.keyboard_active is False
    assert _gate(planner, True, 40.2) is True
    assert _gate(planner, True, 40.3, 40.61) is False
    assert planner.keyboard_active is False


def test_previous_activation_key_is_rejected() -> None:
    planner = _healthy_dry_run_planner()
    assert _gate(planner, True, 50.0) is True
    assert _gate(planner, False, 50.1) is True
    assert _gate(planner, True, 50.2) is True

    decision = _key(
        planner,
        'w',
        50.0,
        50.21,
        activation_time=50.0,
    )

    assert decision.dispatch is False
    assert decision.reason == 'keyboard_activation_mismatch'


def test_continuous_heartbeat_keeps_the_same_activation() -> None:
    planner = _healthy_dry_run_planner()

    assert _gate(planner, True, 52.0) is True
    assert _gate(planner, True, 52.1) is True
    decision = _key(planner, 'w', 52.1, 52.11)

    assert planner._keyboard_activation_ns == _ns(52.0)
    assert decision.dispatch is True


def test_closed_activation_cannot_be_reactivated() -> None:
    planner = _healthy_dry_run_planner()
    assert _gate(planner, True, 54.0) is True
    assert _gate(planner, False, 54.1) is True

    reused = _gate(
        planner,
        True,
        54.2,
        activation_time=54.0,
    )

    assert reused is False
    assert planner.keyboard_active is False
    assert _gate(planner, True, 54.3) is True


def test_new_activation_separates_intervals_when_false_is_lost() -> None:
    planner = _healthy_dry_run_planner()
    assert _gate(planner, True, 56.0) is True

    assert _gate(
        planner,
        True,
        56.2,
        activation_time=56.2,
    ) is True
    old_key = _key(
        planner,
        'w',
        56.1,
        56.21,
        activation_time=56.0,
    )
    new_key = _key(planner, 'w', 56.2, 56.22)

    assert old_key.reason == 'keyboard_activation_mismatch'
    assert new_key.dispatch is True


def test_new_activation_id_must_increase() -> None:
    planner = _healthy_dry_run_planner()
    assert _gate(planner, True, 58.0) is True

    rejected = _gate(
        planner,
        True,
        58.1,
        activation_time=57.9,
    )

    assert rejected is False
    assert planner.keyboard_active is False

    future_activation = _gate(
        planner,
        True,
        58.2,
        activation_time=58.3,
    )
    assert future_activation is False


def test_key_requires_an_observed_gate_from_its_source_frame() -> None:
    planner = _healthy_dry_run_planner()
    assert _gate(planner, True, 60.0) is True

    decision = _key(planner, 'w', 60.1, 60.1)
    assert _gate(planner, True, 60.1) is True
    replayed_after_gate = _key(planner, 'w', 60.1, 60.11)

    assert decision.dispatch is False
    assert decision.reason == 'keyboard_gate_out_of_order'
    assert replayed_after_gate.reason == 'keyboard_command_out_of_order'


def test_stale_and_replayed_key_envelopes_are_rejected() -> None:
    planner = _healthy_dry_run_planner(keyboard_active_timeout_s=0.3)
    assert _gate(planner, True, 70.0) is True
    accepted = _key(planner, 'w', 70.0, 70.1)
    assert _gate(planner, True, 70.2) is True
    replayed = _key(planner, 'w', 70.0, 70.2)
    stale = _key(planner, 'a', 70.0, 70.31)

    assert accepted.dispatch is True
    assert replayed.reason == 'keyboard_command_out_of_order'
    assert stale.reason == 'keyboard_command_stale'


def test_future_and_invalid_key_source_timestamps_are_rejected() -> None:
    planner = _healthy_dry_run_planner()
    assert _gate(planner, True, 80.0) is True

    future = planner.handle_keyboard(
        'w',
        source_monotonic_ns=_ns(80.1),
        source_activation_ns=_ns(80.0),
        now=80.0,
    )
    invalid = planner.handle_keyboard(
        'w',
        source_monotonic_ns=0,
        source_activation_ns=_ns(80.0),
        now=80.0,
    )
    invalid_activation = planner.handle_keyboard(
        'w',
        source_monotonic_ns=_ns(80.0),
        source_activation_ns=0,
        now=80.0,
    )
    before_activation = planner.handle_keyboard(
        'w',
        source_monotonic_ns=_ns(79.9),
        source_activation_ns=_ns(80.0),
        now=80.1,
    )

    assert future.reason == 'keyboard_command_from_future'
    assert invalid.reason == 'keyboard_command_timestamp_invalid'
    assert invalid_activation.reason == 'keyboard_activation_invalid'
    assert before_activation.reason == 'keyboard_command_before_activation'


def test_successful_dry_run_victory_resets_accumulated_xyz() -> None:
    planner = _healthy_dry_run_planner()
    assert _gate(planner, True, 90.0) is True
    moved = _key(planner, 'w', 90.0, 90.1)

    returned = planner.handle('Victory', now=90.2)
    assert _gate(planner, True, 90.3) is True
    moved_after_return = _key(planner, 'w', 90.3, 90.4)

    assert moved.target_position_m == pytest.approx((0.205, 0.0, 0.22))
    assert returned.dispatch is True
    assert moved_after_return.target_position_m == pytest.approx(
        (0.205, 0.0, 0.22)
    )


@pytest.mark.parametrize(
    'kwargs',
    [
        {'keyboard_active_timeout_s': 0.0},
        {'xyz_feedback_timeout_s': float('inf')},
        {'keyboard_step_m': -0.01},
        {'dry_run_initial_xyz_m': (0.2, 0.0)},
        {'dry_run_initial_xyz_m': (0.2, 0.0, float('nan'))},
    ],
)
def test_keyboard_parameter_validation_rejects_bad_values(
    kwargs: dict[str, object],
) -> None:
    with pytest.raises(ValueError):
        GestureActionPlanner(**kwargs)
