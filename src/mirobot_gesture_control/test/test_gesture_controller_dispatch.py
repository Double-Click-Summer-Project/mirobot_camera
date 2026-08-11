"""Mocked controller dispatch tests that require no ROS graph or hardware."""

from __future__ import annotations

from typing import Callable, Optional

from builtin_interfaces.msg import Time

from mirobot_gesture_control.control_logic import (
    ACTION_KEYBOARD_MOVE,
    ACTION_PUMP_OFF,
    ACTION_PUMP_ON,
    ACTION_RETURN_TO_START,
    ActionDecision,
)
from mirobot_gesture_control.gesture_controller import GestureController
from mirobot_gesture_control.keyboard_protocol import (
    encode_keyboard_command,
    encode_keyboard_gate,
)

from std_msgs.msg import String


class FakeLogger:
    """Collect controller log calls without constructing a ROS node."""

    def __init__(self) -> None:
        self.entries: list[tuple[str, str]] = []

    def info(self, message: str) -> None:
        self.entries.append(('info', message))

    def warning(self, message: str) -> None:
        self.entries.append(('warning', message))

    def error(self, message: str) -> None:
        self.entries.append(('error', message))


class FakeResponse:
    """Simple SetBool-like result value."""

    def __init__(self, success: bool = True, message: str = 'ok') -> None:
        self.success = success
        self.message = message


class FakeFuture:
    """Minimal controllable stand-in for an rclpy service future."""

    def __init__(self) -> None:
        self.callback: Optional[Callable[[object], None]] = None
        self.response: object = FakeResponse()
        self.error: Optional[Exception] = None

    def add_done_callback(self, callback: Callable[[object], None]) -> None:
        self.callback = callback

    def result(self) -> object:
        if self.error is not None:
            raise self.error
        return self.response

    def complete(self) -> None:
        assert self.callback is not None
        self.callback(self)


class FakePumpClient:
    """Record requests and return manually completed futures."""

    def __init__(self, ready: bool = True) -> None:
        self.ready = ready
        self.requests: list[bool] = []
        self.futures: list[FakeFuture] = []

    def service_is_ready(self) -> bool:
        return self.ready

    def call_async(self, request: object) -> FakeFuture:
        self.requests.append(bool(request.data))  # type: ignore[attr-defined]
        future = FakeFuture()
        self.futures.append(future)
        return future


class FakePublisher:
    """Record topic messages in publication order."""

    def __init__(self) -> None:
        self.messages: list[object] = []

    def publish(self, message: object) -> None:
        self.messages.append(message)


class FakeNow:
    """Return a stable ROS-compatible test timestamp."""

    def to_msg(self) -> Time:
        return Time(sec=123, nanosec=456)


class FakeClock:
    """Expose the subset of the rclpy clock used by dispatch."""

    def now(self) -> FakeNow:
        return FakeNow()


class ControllerHarness:
    """Bind controller dispatch methods without constructing a ROS node."""

    _send_pump = GestureController._send_pump
    _on_pump_response = GestureController._on_pump_response
    _send_position = GestureController._send_position
    _send_joint_position = GestureController._send_joint_position
    _route_decision = GestureController._route_decision

    def __init__(self, *, service_ready: bool = True) -> None:
        self._pump_client = FakePumpClient(service_ready)
        self._pump_futures: dict[
            int,
            tuple[object, str, bool],
        ] = {}
        self._xyz_publisher = FakePublisher()
        self._joint_publisher = FakePublisher()
        self._clock = FakeClock()
        self._logger = FakeLogger()

    def get_logger(self) -> FakeLogger:
        return self._logger

    def get_clock(self) -> FakeClock:
        return self._clock


class FakeEnvelopePlanner:
    """Record decoded gate and command values passed by ROS callbacks."""

    def __init__(self) -> None:
        self.gates: list[tuple[bool, int, int]] = []
        self.commands: list[tuple[str, int, int]] = []
        self.deactivations = 0

    def update_keyboard_active(
        self,
        active: bool,
        *,
        source_monotonic_ns: int,
        source_activation_ns: int,
    ) -> bool:
        self.gates.append(
            (active, source_monotonic_ns, source_activation_ns)
        )
        return True

    def deactivate_keyboard(self) -> None:
        self.deactivations += 1

    def handle_keyboard(
        self,
        key: str,
        *,
        source_monotonic_ns: int,
        source_activation_ns: int,
    ) -> ActionDecision:
        self.commands.append(
            (key, source_monotonic_ns, source_activation_ns)
        )
        return ActionDecision(
            command=key,
            action=ACTION_KEYBOARD_MOVE,
            dispatch=False,
            reason='keyboard_inactive',
        )


class EnvelopeCallbackHarness:
    """Bind only the String-envelope callbacks and record routing."""

    _on_keyboard_active = GestureController._on_keyboard_active
    _on_keyboard_command = GestureController._on_keyboard_command

    def __init__(self) -> None:
        self._planner = FakeEnvelopePlanner()
        self._logger = FakeLogger()
        self.routed: list[ActionDecision] = []

    def get_logger(self) -> FakeLogger:
        return self._logger

    def _route_decision(self, decision: ActionDecision) -> None:
        self.routed.append(decision)


def _decision(enabled: bool) -> ActionDecision:
    action = ACTION_PUMP_ON if enabled else ACTION_PUMP_OFF
    return ActionDecision(
        command=action,
        action=action,
        dispatch=True,
        reason='dispatch',
        pump_enabled=enabled,
    )


def test_pump_off_is_sent_while_pump_on_response_is_pending() -> None:
    """An in-flight ON request must never suppress the safer OFF request."""
    controller = ControllerHarness()

    controller._send_pump(_decision(True))
    controller._send_pump(_decision(False))

    assert controller._pump_client.requests == [True, False]
    assert len(controller._pump_futures) == 2

    controller._pump_client.futures[1].complete()
    controller._pump_client.futures[0].complete()
    assert controller._pump_futures == {}


def test_second_pump_on_is_suppressed_until_response() -> None:
    """Coalesce concurrent ON requests while keeping OFF privileged."""
    controller = ControllerHarness()

    controller._send_pump(_decision(True))
    controller._send_pump(_decision(True))

    assert controller._pump_client.requests == [True]
    assert len(controller._pump_futures) == 1
    assert any(
        level == 'warning' and 'still pending' in message
        for level, message in controller._logger.entries
    )


def test_unavailable_service_does_not_create_a_tracked_request() -> None:
    controller = ControllerHarness(service_ready=False)

    controller._send_pump(_decision(False))

    assert controller._pump_client.requests == []
    assert controller._pump_futures == {}
    assert any(
        level == 'error' and 'unavailable' in message
        for level, message in controller._logger.entries
    )


def test_failed_response_is_removed_from_pending_tracking() -> None:
    controller = ControllerHarness()
    controller._send_pump(_decision(True))
    future = controller._pump_client.futures[0]
    future.error = RuntimeError('driver disappeared')

    future.complete()

    assert controller._pump_futures == {}
    assert any(
        level == 'error' and 'driver disappeared' in message
        for level, message in controller._logger.entries
    )


def test_return_to_start_publishes_one_six_zero_joint_state() -> None:
    controller = ControllerHarness()
    decision = ActionDecision(
        command='Victory',
        action=ACTION_RETURN_TO_START,
        dispatch=True,
        reason='dispatch',
        joint_positions_rad=(0.0,) * 6,
    )

    controller._route_decision(decision)

    assert len(controller._joint_publisher.messages) == 1
    message = controller._joint_publisher.messages[0]
    assert message.name == [f'joint{index}' for index in range(1, 7)]
    assert list(message.position) == [0.0] * 6
    assert message.header.stamp.sec == 123
    assert controller._xyz_publisher.messages == []


def test_keyboard_decision_publishes_one_xyz_point() -> None:
    controller = ControllerHarness()
    decision = ActionDecision(
        command='w',
        action=ACTION_KEYBOARD_MOVE,
        dispatch=True,
        reason='dispatch',
        target_position_m=(0.205, -0.01, 0.22),
    )

    controller._route_decision(decision)

    assert len(controller._xyz_publisher.messages) == 1
    message = controller._xyz_publisher.messages[0]
    assert (message.x, message.y, message.z) == (0.205, -0.01, 0.22)
    assert controller._joint_publisher.messages == []


def test_keyboard_callbacks_decode_string_envelopes_before_planning() -> None:
    controller = EnvelopeCallbackHarness()
    gate = String()
    gate.data = encode_keyboard_gate(True, 123_456_789, 123_000_000)
    command = String()
    command.data = encode_keyboard_command(
        'W',
        123_456_789,
        123_000_000,
    )

    controller._on_keyboard_active(gate)
    controller._on_keyboard_command(command)

    assert controller._planner.gates == [
        (True, 123_456_789, 123_000_000)
    ]
    assert controller._planner.commands == [
        ('w', 123_456_789, 123_000_000)
    ]
    assert len(controller.routed) == 1


def test_malformed_gate_deactivates_and_malformed_key_never_routes() -> None:
    controller = EnvelopeCallbackHarness()
    malformed_gate = String()
    malformed_gate.data = 'not-an-envelope'
    malformed_command = String()
    malformed_command.data = 'v1:123:100:q'

    controller._on_keyboard_active(malformed_gate)
    controller._on_keyboard_command(malformed_command)

    assert controller._planner.deactivations == 1
    assert controller._planner.gates == []
    assert controller._planner.commands == []
    assert controller.routed == []
    assert sum(
        level == 'warning' and 'malformed' in message
        for level, message in controller._logger.entries
    ) == 2
