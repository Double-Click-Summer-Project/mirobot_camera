"""Mocked controller dispatch tests that require no ROS graph or hardware."""

from __future__ import annotations

from typing import Callable, Optional

from mirobot_gesture_control.control_logic import (
    ACTION_PUMP_OFF,
    ACTION_PUMP_ON,
    ActionDecision,
)
from mirobot_gesture_control.gesture_controller import GestureController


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


class ControllerHarness:
    """Bind only the two dispatch methods under test."""

    _send_pump = GestureController._send_pump
    _on_pump_response = GestureController._on_pump_response

    def __init__(self, *, service_ready: bool = True) -> None:
        self._pump_client = FakePumpClient(service_ready)
        self._pump_futures: dict[
            int,
            tuple[object, str, bool],
        ] = {}
        self._logger = FakeLogger()

    def get_logger(self) -> FakeLogger:
        return self._logger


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
