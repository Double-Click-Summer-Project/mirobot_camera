"""Focused unit tests for the driver's hardware authorization boundary."""

from __future__ import annotations

import threading
import time

from std_srvs.srv import SetBool, Trigger

from mirobot_driver.driver import MirobotDriver


class _Logger:
    def __init__(self) -> None:
        self.messages: list[tuple[str, str]] = []

    def info(self, message: str) -> None:
        self.messages.append(("info", message))

    def warning(self, message: str) -> None:
        self.messages.append(("warning", message))

    def error(self, message: str) -> None:
        self.messages.append(("error", message))


class _Publisher:
    def __init__(self) -> None:
        self.values: list[bool] = []

    def publish(self, message: object) -> None:
        self.values.append(bool(message.data))


class _Serial:
    def __init__(self) -> None:
        self.is_open = True
        self.payloads: list[bytes] = []

    def write(self, payload: bytes) -> int:
        self.payloads.append(payload)
        return len(payload)

    def close(self) -> None:
        self.is_open = False

    def reset_input_buffer(self) -> None:
        pass

    def reset_output_buffer(self) -> None:
        pass


def _safe_real_driver(now: float = 100.0) -> MirobotDriver:
    driver = object.__new__(MirobotDriver)
    driver.dry_run = False
    driver.hardware_enabled = True
    driver.status_timeout = 2.0
    driver._last_status_time = now
    driver._last_state = "Idle"
    driver._homed = True
    driver._motion_enabled = True
    driver._busy = False
    driver._command_reserved = False
    driver._pending_joint_target = None
    driver._pending_xyz_target = None
    driver._homing_reserved = False
    driver._homing_requested = False
    driver._auto_home_state = "disabled"
    driver._state_lock = threading.RLock()
    return driver


def _auto_home_driver(*, dry_run: bool) -> tuple[MirobotDriver, _Logger]:
    """Build the minimum state needed to exercise the auto-home timer."""
    now = time.monotonic()
    driver = _safe_real_driver(now)
    logger = _Logger()
    driver.dry_run = dry_run
    driver._auto_home_state = "waiting_home_request"
    driver._homed = dry_run
    driver._motion_enabled = False
    driver._homing_started = False
    driver._homing_sent_time = 0.0
    driver.enable_motion_after_auto_home = False
    driver.get_logger = lambda: logger
    return driver, logger


def test_homing_requires_observed_non_idle_transition_by_default() -> None:
    driver = _safe_real_driver()
    driver._homing_started = False
    driver._homing_sent_time = 10.0
    driver.homing_idle_confirmation_delay = 3.0
    driver.allow_idle_only_homing_confirmation = False

    assert driver._homing_idle_confirmation_ready_locked(100.0) is False

    driver._homing_started = True
    assert driver._homing_idle_confirmation_ready_locked(100.0) is True


def test_idle_only_homing_confirmation_is_explicit_opt_in() -> None:
    driver = _safe_real_driver()
    driver._homing_started = False
    driver._homing_sent_time = 10.0
    driver.homing_idle_confirmation_delay = 3.0
    driver.allow_idle_only_homing_confirmation = True

    assert driver._homing_idle_confirmation_ready_locked(12.9) is False
    assert driver._homing_idle_confirmation_ready_locked(13.0) is True


def test_dry_run_auto_home_logs_home_and_keeps_motion_disabled() -> None:
    driver, logger = _auto_home_driver(dry_run=True)
    driver._is_connected = lambda: False
    driver._last_status_time = 0.0
    driver._last_state = None

    driver._auto_home_timer()

    assert driver._auto_home_state == "waiting_home_completion"
    assert driver._homed is True
    assert driver._motion_enabled is False
    assert [
        message
        for level, message in logger.messages
        if level == "info" and "TX: $H" in message
    ] == ["[dry-run] TX: $H"]

    driver._auto_home_timer()

    assert driver._auto_home_state == "complete"
    assert driver._motion_enabled is False


def test_real_auto_home_waits_for_connected_fresh_safe_status() -> None:
    driver, _logger = _auto_home_driver(dry_run=False)
    connected = False
    home_calls: list[str] = []

    def on_home(
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        home_calls.append("home")
        response.success = True
        response.message = "homing command sent"
        return response

    driver._is_connected = lambda: connected
    driver._on_home = on_home

    # A fresh-looking state must not matter until Serial is connected.
    driver._last_status_time = time.monotonic()
    driver._last_state = "Idle"
    driver._auto_home_timer()

    connected = True
    driver._last_status_time = 0.0
    driver._last_state = None
    driver._auto_home_timer()

    driver._last_status_time = time.monotonic() - driver.status_timeout - 1.0
    driver._last_state = "Idle"
    driver._auto_home_timer()

    driver._last_status_time = time.monotonic()
    driver._last_state = "Run"
    driver._auto_home_timer()

    assert home_calls == []
    assert driver._auto_home_state == "waiting_home_request"


def test_real_auto_home_proceeds_from_fresh_idle_status() -> None:
    driver, _logger = _auto_home_driver(dry_run=False)
    home_calls: list[str] = []

    def on_home(
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        home_calls.append("home")
        response.success = True
        response.message = "homing command sent"
        return response

    driver._is_connected = lambda: True
    driver._last_status_time = time.monotonic()
    driver._last_state = "Idle"
    driver._on_home = on_home

    driver._auto_home_timer()

    assert home_calls == ["home"]
    assert driver._auto_home_state == "waiting_home_completion"
    assert driver._motion_enabled is False


def test_real_auto_home_allows_fresh_alarm_status() -> None:
    driver, _logger = _auto_home_driver(dry_run=False)
    home_calls: list[str] = []

    def on_home(
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        home_calls.append("home")
        response.success = True
        response.message = "homing command sent"
        return response

    driver._is_connected = lambda: True
    driver._last_status_time = time.monotonic()
    driver._last_state = "Alarm"
    driver._on_home = on_home

    driver._auto_home_timer()

    assert home_calls == ["home"]
    assert driver._auto_home_state == "waiting_home_completion"


def test_auto_home_enables_motion_only_after_confirmed_completion() -> None:
    """An in-progress Home cannot arm motion before confirmation."""
    driver, logger = _auto_home_driver(dry_run=False)
    driver.enable_motion_after_auto_home = True
    driver._auto_home_state = "waiting_home_completion"
    driver._homed = False
    driver._homing_reserved = False
    driver._homing_requested = True
    driver._motion_enabled = False

    driver._auto_home_timer()

    assert driver._auto_home_state == "waiting_home_completion"
    assert driver._motion_enabled is False

    driver._homed = True
    driver._homing_requested = False
    driver._auto_home_timer()

    assert driver._auto_home_state == "complete"
    assert driver._motion_enabled is True
    assert (
        "info",
        "Automatic homing complete; motion commands remain enabled",
    ) in logger.messages


def test_auto_home_timeout_fails_without_enabling_motion() -> None:
    """A timed-out Home cannot reach the automatic motion-enable path."""
    driver, logger = _auto_home_driver(dry_run=False)
    now = time.monotonic()
    driver.enable_motion_after_auto_home = True
    driver._auto_home_state = "waiting_home_completion"
    driver._homed = False
    driver._homing_requested = True
    driver._homing_sent_time = now - 10.0
    driver._motion_enabled = False
    driver._last_status_time = now
    driver._last_state = "Idle"
    driver._pending_motion_time = 0.0
    driver._stale_warning_active = False
    driver.homing_timeout = 1.0
    driver.motion_completion_timeout = 120.0
    driver._connected_publisher = _Publisher()
    driver._motion_enabled_publisher = _Publisher()
    driver._dry_run_publisher = _Publisher()
    driver._hardware_enabled_publisher = _Publisher()
    driver._busy_publisher = _Publisher()
    driver._is_connected = lambda: True

    driver._state_publish_timer()

    assert driver._homing_requested is False
    assert driver._homed is False
    assert driver._motion_enabled is False
    assert driver._motion_enabled_publisher.values[-1] is False
    assert any(
        level == "error" and "Homing confirmation timed out" in message
        for level, message in logger.messages
    )

    driver._auto_home_timer()

    assert driver._auto_home_state == "failed"
    assert driver._motion_enabled is False


def test_fault_disables_motion_when_auto_enable_is_configured() -> None:
    """A fault revokes motion even after an auto-Home enabled it."""
    driver, logger = _auto_home_driver(dry_run=False)
    driver.enable_motion_after_auto_home = True
    driver._auto_home_state = "complete"
    driver._homed = True
    driver._motion_enabled = True
    driver._connection_epoch = 4

    driver._set_fault_state("Alarm: test fault", source_epoch=4)

    assert driver._motion_enabled is False
    assert driver._homed is False
    assert driver._homing_requested is False
    assert driver._busy is True

    driver._auto_home_timer()

    assert driver._motion_enabled is False
    assert any(
        level == "error" and "motion disabled" in message
        for level, message in logger.messages
    )


def test_reconnect_cannot_reenable_motion_before_new_home(
    monkeypatch,
) -> None:
    """Each new Serial connection requires a newly confirmed auto-Home."""
    driver, _logger = _auto_home_driver(dry_run=False)
    driver.enable_motion_after_auto_home = True
    driver.auto_home = True
    driver._auto_home_state = "complete"
    driver._homed = True
    driver._motion_enabled = True
    driver._connection_epoch = 10
    driver._serial_lock = threading.RLock()
    driver._write_lock = threading.Lock()
    driver._last_send_time = 0.0
    driver.min_send_period = 0.0
    driver.port = "/dev/test-mirobot"
    driver.baud_rate = 115200

    disconnected_serial = _Serial()
    driver._serial = disconnected_serial
    driver._drop_serial(disconnected_serial, OSError("test disconnect"))

    assert disconnected_serial.is_open is False
    assert driver._auto_home_state == "waiting_home_request"
    assert driver._homed is False
    assert driver._motion_enabled is False

    reconnected_serial = _Serial()
    monkeypatch.setattr(
        "mirobot_driver.driver.serial.Serial",
        lambda **_kwargs: reconnected_serial,
    )
    driver._try_connect()

    assert driver._serial is reconnected_serial
    assert driver._auto_home_state == "waiting_home_request"
    assert driver._homed is False
    assert driver._motion_enabled is False

    # Reconnection alone has no status proof and therefore cannot start Home.
    driver._auto_home_timer()
    assert reconnected_serial.payloads == []
    assert driver._motion_enabled is False

    # A fresh safe state starts a new Home, but still does not arm motion.
    driver._last_status_time = time.monotonic()
    driver._last_state = "Idle"
    driver._auto_home_timer()

    assert reconnected_serial.payloads == [b"$H\r\n"]
    assert driver._auto_home_state == "waiting_home_completion"
    assert driver._homing_requested is True
    assert driver._homed is False
    assert driver._motion_enabled is False

    driver._auto_home_timer()
    assert driver._motion_enabled is False

    driver._homed = True
    driver._homing_requested = False
    driver._busy = False
    driver._auto_home_timer()

    assert driver._auto_home_state == "complete"
    assert driver._motion_enabled is True


def test_real_auto_home_fails_closed_without_hardware_authorization() -> None:
    driver, logger = _auto_home_driver(dry_run=False)

    def fail_serial_write(*_args: object, **_kwargs: object) -> bool:
        raise AssertionError(
            "automatic Home must not reach the serial writer"
        )

    driver.hardware_enabled = False
    driver._is_connected = lambda: True
    driver._last_status_time = time.monotonic()
    driver._last_state = "Idle"
    driver._send_line = fail_serial_write

    driver._auto_home_timer()

    assert driver._auto_home_state == "failed"
    assert driver._motion_enabled is False
    assert any(
        level == "error" and "hardware access is disabled" in message
        for level, message in logger.messages
    )


def test_real_home_and_motion_enable_require_hardware_authorization() -> None:
    driver = _safe_real_driver()
    driver.hardware_enabled = False
    driver._is_connected = lambda: True

    home = driver._on_home(Trigger.Request(), Trigger.Response())
    enable = driver._on_set_motion_enabled(
        SetBool.Request(data=True),
        SetBool.Response(),
    )

    assert home.success is False
    assert "hardware access is disabled" in home.message
    assert enable.success is False
    assert "hardware access is disabled" in enable.message
    assert driver._motion_enabled is False


def test_real_motion_reservation_revalidates_hardware_authorization() -> None:
    driver = _safe_real_driver()
    driver._command_reserved = True

    assert driver._motion_reservation_is_valid_locked(100.0) is True

    driver.hardware_enabled = False
    assert driver._motion_reservation_is_valid_locked(100.0) is False


def test_real_pump_on_requires_complete_safe_idle_state() -> None:
    driver = _safe_real_driver()

    assert driver._pump_on_rejection_locked(100.0) is None

    driver._busy = True
    assert driver._pump_on_rejection_locked(100.0) == "Mirobot is busy"
    driver._busy = False

    driver._last_status_time = 90.0
    assert "missing or stale" in driver._pump_on_rejection_locked(100.0)
    driver._last_status_time = 100.0

    driver._motion_enabled = False
    assert driver._pump_on_rejection_locked(100.0) == (
        "motion is not enabled"
    )


def test_pump_on_is_revalidated_at_serial_write_boundary() -> None:
    driver = _safe_real_driver()
    driver._last_status_time = time.monotonic()
    driver._serial = _Serial()
    driver._serial_lock = threading.RLock()
    driver._write_lock = threading.Lock()
    driver.min_send_period = 0.0
    driver._last_send_time = 0.0

    sent = driver._send_line("M3S1000", require_safe_pump_on=True)
    assert sent is True
    assert driver._serial.payloads == [b"M3S1000\r\n"]

    driver._busy = True
    sent = driver._send_line("M3S1000", require_safe_pump_on=True)
    assert sent is False
    assert driver._serial.payloads == [b"M3S1000\r\n"]


def test_pump_off_bypasses_real_hardware_and_robot_state_gates() -> None:
    driver = _safe_real_driver()
    driver.hardware_enabled = False
    driver._homed = False
    driver._motion_enabled = False
    driver._last_status_time = 0.0
    driver.pump_on_pwm = 1000
    driver.pump_off_pwm = 0
    calls: list[tuple[str, bool]] = []

    def send_line(
        command: str,
        *,
        log_command: bool,
        require_safe_pump_on: bool,
    ) -> bool:
        calls.append((command, require_safe_pump_on))
        return True

    driver._send_line = send_line
    response = driver._on_set_pump(
        SetBool.Request(data=False),
        SetBool.Response(),
    )

    assert response.success is True
    assert calls == [("M3S0", False)]


def test_shutdown_pump_off_is_configurable_and_best_effort() -> None:
    driver = _safe_real_driver()
    driver.pump_off_on_shutdown = True
    driver.pump_off_pwm = 0
    driver._is_connected = lambda: True
    driver.get_logger = lambda: _Logger()
    calls: list[str] = []
    driver._send_line = (
        lambda command, **_kwargs: calls.append(command) or True
    )

    assert driver._send_shutdown_pump_off() is True
    assert calls == ["M3S0"]

    driver.pump_off_on_shutdown = False
    assert driver._send_shutdown_pump_off() is False
    assert calls == ["M3S0"]


def test_static_safety_topics_publish_actual_driver_mode() -> None:
    driver = _safe_real_driver()
    driver.dry_run = True
    driver.hardware_enabled = False
    driver._dry_run_publisher = _Publisher()
    driver._hardware_enabled_publisher = _Publisher()

    driver._publish_static_safety_state()

    assert driver._dry_run_publisher.values == [True]
    assert driver._hardware_enabled_publisher.values == [False]
