"""Pure unit tests for the Mirobot command protocol helpers."""

import math

import pytest

from mirobot_driver.protocol import (
    CommandValidationError,
    make_joint_command,
    make_pump_command,
    make_xyz_command,
    ordered_joint_positions,
    parse_status,
)


JOINT_NAMES = tuple(f"joint{index}" for index in range(1, 7))
JOINT_LOWER = (-100.0, -30.0, -170.0, -350.0, -205.0, -360.0)
JOINT_UPPER = (160.0, 70.0, 60.0, 350.0, 36.0, 360.0)
XYZ_LOWER = (140.0, -270.0, 40.0)
XYZ_UPPER = (290.0, 270.0, 300.0)


def test_joint_command_reorders_names_and_converts_radians_to_degrees():
    names = tuple(reversed(JOINT_NAMES))
    degrees_by_input_name = (30.0, 20.0, 10.0, 0.0, -20.0, 15.0)
    positions = tuple(math.radians(value) for value in degrees_by_input_name)

    command = make_joint_command(
        names,
        positions,
        JOINT_NAMES,
        JOINT_LOWER,
        JOINT_UPPER,
        2000,
    )

    assert command == (
        "M21 G90 X15.00 Y-20.00 Z0.00 "
        "A10.00 B20.00 C30.00 F2000"
    )


def test_victory_zero_joint_target_builds_absolute_start_command():
    command = make_joint_command(
        JOINT_NAMES,
        (0.0,) * 6,
        JOINT_NAMES,
        JOINT_LOWER,
        JOINT_UPPER,
        2000,
    )

    assert command == (
        "M21 G90 X0.00 Y0.00 Z0.00 "
        "A0.00 B0.00 C0.00 F2000"
    )


def test_unnamed_joint_state_requires_exactly_six_finite_positions():
    positions = ordered_joint_positions([], [0.0] * 6, JOINT_NAMES)
    assert positions == [0.0] * 6

    with pytest.raises(CommandValidationError, match="exactly six"):
        ordered_joint_positions([], [0.0] * 5, JOINT_NAMES)

    with pytest.raises(CommandValidationError, match="NaN or infinity"):
        ordered_joint_positions([], [0.0] * 5 + [math.nan], JOINT_NAMES)


@pytest.mark.parametrize(
    ("names", "positions", "message"),
    [
        (
            ("joint1", "joint1", "joint3", "joint4", "joint5", "joint6"),
            (0.0,) * 6,
            "duplicate",
        ),
        (
            ("joint1", "joint2", "joint3", "joint4", "joint5"),
            (0.0,) * 5,
            "missing",
        ),
        (
            JOINT_NAMES,
            (0.0,) * 5,
            "equal lengths",
        ),
    ],
)
def test_joint_name_validation(names, positions, message):
    with pytest.raises(CommandValidationError, match=message):
        ordered_joint_positions(names, positions, JOINT_NAMES)


def test_joint_command_rejects_configured_limit_violation():
    positions = [0.0] * 6
    positions[0] = math.radians(JOINT_UPPER[0] + 0.1)

    with pytest.raises(CommandValidationError, match="joint1=.*outside"):
        make_joint_command(
            JOINT_NAMES,
            positions,
            JOINT_NAMES,
            JOINT_LOWER,
            JOINT_UPPER,
            2000,
        )


def test_xyz_command_converts_metres_to_millimetres():
    command = make_xyz_command(
        (0.200, -0.050, 0.150),
        XYZ_LOWER,
        XYZ_UPPER,
        2000,
        "g0",
    )

    assert command == "M20 G90 G0 X200.00 Y-50.00 Z150.00 F2000"


@pytest.mark.parametrize(
    ("xyz", "message"),
    [
        ((0.139, 0.0, 0.150), "x=.*outside"),
        ((0.200, 0.271, 0.150), "y=.*outside"),
        ((0.200, 0.0, 0.301), "z=.*outside"),
        ((math.inf, 0.0, 0.150), "NaN or infinity"),
    ],
)
def test_xyz_command_rejects_unsafe_values(xyz, message):
    with pytest.raises(CommandValidationError, match=message):
        make_xyz_command(
            xyz,
            XYZ_LOWER,
            XYZ_UPPER,
            2000,
            "G0",
        )


def test_xyz_command_rejects_unknown_motion_mode():
    with pytest.raises(CommandValidationError, match="G0 or G1"):
        make_xyz_command(
            (0.200, 0.0, 0.150),
            XYZ_LOWER,
            XYZ_UPPER,
            2000,
            "G2",
        )


@pytest.mark.parametrize(
    ("pwm", "expected"),
    [(0, "M3S0"), (1, "M3S1"), (1000, "M3S1000")],
)
def test_pump_command_accepts_bounded_integer_pwm(pwm, expected):
    assert make_pump_command(pwm) == expected


@pytest.mark.parametrize("pwm", [-1, 1001, 12.5, True])
def test_pump_command_rejects_invalid_pwm(pwm):
    with pytest.raises(CommandValidationError):
        make_pump_command(pwm)


def test_status_parser_extracts_state_joints_and_xyz_with_rail():
    line = (
        "<Idle,Angle(ABCDXYZ):1,2,3,4,5,6,7,"
        "Cartesian coordinate(XYZ RxRyRz):200,-50,150,0,0,0,"
        "Pump PWM:0>"
    )

    status = parse_status(line)

    assert status is not None
    assert status.state == "Idle"
    assert status.joint_degrees == (5.0, 6.0, 7.0, 1.0, 2.0, 3.0)
    assert status.xyz_mm == (200.0, -50.0, 150.0)
    assert status.complete is True


def test_status_parser_accepts_six_angle_firmware_variant():
    line = (
        "<Run,Angle(ABCDXYZ):1,2,3,4,5,6,"
        "Cartesian coordinate(XYZ RxRyRz):210,10,160,0,0,0,"
        "Valve PWM:100>"
    )

    status = parse_status(line)

    assert status is not None
    assert status.state == "Run"
    assert status.joint_degrees == (4.0, 5.0, 6.0, 1.0, 2.0, 3.0)
    assert status.xyz_mm == (210.0, 10.0, 160.0)
    assert status.complete is True


def test_status_parser_marks_partial_frame_incomplete():
    status = parse_status("<Idle,Angle(ABCDXYZ):1,2,3>")

    assert status is not None
    assert status.state == "Idle"
    assert status.joint_degrees is None
    assert status.xyz_mm is None
    assert status.complete is False


def test_status_parser_ignores_non_status_text():
    assert parse_status("ok") is None
