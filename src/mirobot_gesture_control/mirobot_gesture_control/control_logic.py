"""ROS-independent safety and mapping logic for gesture robot commands."""

from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Mapping, Optional, Sequence

from .gesture_logic import GESTURE_ACTIONS


ACTION_PUMP_ON = 'PUMP_ON'
ACTION_PUMP_OFF = 'PUMP_OFF'
ACTION_MOVE_TO_PICK = 'MOVE_TO_PICK'
ACTION_RETURN_TO_START = 'RETURN_TO_START'
ACTION_READY = 'READY'
DEFAULT_READY_TIMEOUT_S = 5.0

SUPPORTED_ACTIONS = frozenset(GESTURE_ACTIONS.values())
_GESTURES_CASEFOLD: Mapping[str, str] = {
    name.casefold(): name for name in GESTURE_ACTIONS
}
_ACTIONS_CASEFOLD: Mapping[str, str] = {
    action.casefold(): action for action in SUPPORTED_ACTIONS
}


def normalize_action(command: str) -> Optional[str]:
    """Map either a gesture name or action label to a canonical action."""
    normalized = str(command).strip()
    if not normalized:
        return None

    gesture = _GESTURES_CASEFOLD.get(normalized.casefold())
    if gesture is not None:
        return GESTURE_ACTIONS[gesture]
    return _ACTIONS_CASEFOLD.get(normalized.casefold())


def _position(values: Sequence[float], label: str) -> tuple[float, ...]:
    converted = tuple(float(value) for value in values)
    if len(converted) != 3 or not all(math.isfinite(v) for v in converted):
        raise ValueError(f'{label} must contain three finite coordinates')
    return converted


@dataclass(frozen=True)
class ActionDecision:
    """Result of applying controller state and safety gates to one command."""

    command: str
    action: Optional[str]
    dispatch: bool
    reason: str
    pump_enabled: Optional[bool] = None
    target_position_m: Optional[tuple[float, ...]] = None


class GestureActionPlanner:
    """Turn gesture events into at-most-one safe downstream operation."""

    def __init__(
        self,
        *,
        controller_dry_run: bool = True,
        driver_dry_run: bool = False,
        hardware_enabled: bool = False,
        pick_position_m: Sequence[float] = (0.2, 0.0, 0.15),
        start_position_m: Sequence[float] = (0.2, 0.0, 0.22),
        pick_position_configured: bool = False,
        start_position_configured: bool = False,
        ready_timeout_s: float = DEFAULT_READY_TIMEOUT_S,
    ) -> None:
        """Configure independent controller, driver, and hardware gates."""
        self.controller_dry_run = bool(controller_dry_run)
        self.driver_dry_run = bool(driver_dry_run)
        self.hardware_enabled = bool(hardware_enabled)
        self.pick_position_m = _position(
            pick_position_m,
            'pick_position_m',
        )
        self.start_position_m = _position(
            start_position_m,
            'start_position_m',
        )
        self.pick_position_configured = bool(
            pick_position_configured
        )
        self.start_position_configured = bool(
            start_position_configured
        )
        ready_timeout = float(ready_timeout_s)
        if not math.isfinite(ready_timeout) or ready_timeout <= 0.0:
            raise ValueError(
                'ready_timeout_s must be a positive finite number'
            )
        self.ready_timeout_s = ready_timeout
        self.ready = False
        self._ready_since: Optional[float] = None
        self.reported_driver_dry_run: Optional[bool] = None
        self.connected = False
        self.motion_enabled = False
        self.busy = False

    @staticmethod
    def _monotonic_time(now: Optional[float]) -> float:
        current_time = time.monotonic() if now is None else float(now)
        if not math.isfinite(current_time):
            raise ValueError('now must be a finite monotonic timestamp')
        return current_time

    def _clear_ready(self) -> None:
        self.ready = False
        self._ready_since = None

    def _arm_ready(self, now: float) -> None:
        self.ready = True
        self._ready_since = now

    def _ready_expired(self, now: float) -> bool:
        if not self.ready:
            return False
        if self._ready_since is None:
            self._clear_ready()
            return True
        if (
            now >= self._ready_since
            and now - self._ready_since < self.ready_timeout_s
        ):
            return False
        self._clear_ready()
        return True

    def _driver_mode_rejection(self) -> Optional[str]:
        if self.reported_driver_dry_run is None:
            return 'driver_mode_unknown'
        if self.reported_driver_dry_run != self.driver_dry_run:
            return 'driver_mode_mismatch'
        return None

    def _healthy_driver_rejection(self) -> Optional[str]:
        mode_rejection = self._driver_mode_rejection()
        if mode_rejection is not None:
            return mode_rejection
        if not self.reported_driver_dry_run and not self.connected:
            return 'driver_not_connected'
        if not self.motion_enabled:
            return 'motion_not_enabled'
        if self.busy:
            return 'robot_busy'
        return None

    def update_robot_state(
        self,
        *,
        connected: Optional[bool] = None,
        motion_enabled: Optional[bool] = None,
        busy: Optional[bool] = None,
        driver_dry_run: Optional[bool] = None,
    ) -> None:
        """Update only state fields supplied by driver status callbacks."""
        if driver_dry_run is not None:
            self.reported_driver_dry_run = bool(driver_dry_run)
            if self.reported_driver_dry_run != self.driver_dry_run:
                self._clear_ready()
        if connected is not None:
            self.connected = bool(connected)
            if not self.connected and self.reported_driver_dry_run is not True:
                self._clear_ready()
        if motion_enabled is not None:
            self.motion_enabled = bool(motion_enabled)
            if not self.motion_enabled:
                self._clear_ready()
        if busy is not None:
            self.busy = bool(busy)
            if self.busy:
                self._clear_ready()

    def _blocked(
        self,
        command: str,
        action: Optional[str],
        reason: str,
    ) -> ActionDecision:
        return ActionDecision(command, action, False, reason)

    def _output_gate(
        self,
        command: str,
        action: str,
        *,
        pump_enabled: Optional[bool] = None,
        target_position_m: Optional[tuple[float, ...]] = None,
    ) -> ActionDecision:
        if self.controller_dry_run:
            return ActionDecision(
                command,
                action,
                False,
                'controller_dry_run',
                pump_enabled,
                target_position_m,
            )
        if (
            self.reported_driver_dry_run is not True
            and not self.hardware_enabled
            and action != ACTION_PUMP_OFF
        ):
            return ActionDecision(
                command,
                action,
                False,
                'hardware_not_enabled',
                pump_enabled,
                target_position_m,
            )
        return ActionDecision(
            command,
            action,
            True,
            'dispatch',
            pump_enabled,
            target_position_m,
        )

    def handle(
        self,
        command: str,
        *,
        now: Optional[float] = None,
    ) -> ActionDecision:
        """Plan one command without importing or calling ROS interfaces."""
        current_time = self._monotonic_time(now)
        expired = self._ready_expired(current_time)
        command_text = str(command).strip()
        action = normalize_action(command_text)
        if action is None:
            self._clear_ready()
            return self._blocked(
                command_text,
                None,
                'unsupported_command',
            )

        if action == ACTION_READY:
            if not self.controller_dry_run:
                rejection = self._healthy_driver_rejection()
                if rejection is not None:
                    self._clear_ready()
                    return self._blocked(command_text, action, rejection)
            self._arm_ready(current_time)
            return ActionDecision(
                command_text,
                action,
                False,
                'ready_armed',
            )

        if action == ACTION_PUMP_OFF:
            self._clear_ready()
            return self._output_gate(
                command_text,
                action,
                pump_enabled=False,
            )

        if not self.ready:
            return self._blocked(
                command_text,
                action,
                'ready_expired' if expired else 'not_ready',
            )

        # READY authorizes exactly one supported attempt.  Consume it before
        # any downstream state or transport gate so a failed attempt cannot
        # leave a stale arm active.
        self._clear_ready()

        if self.controller_dry_run:
            if action == ACTION_PUMP_ON:
                return self._output_gate(
                    command_text,
                    action,
                    pump_enabled=True,
                )
            is_pick = action == ACTION_MOVE_TO_PICK
            target = self.pick_position_m if is_pick else self.start_position_m
            return self._output_gate(
                command_text,
                action,
                target_position_m=target,
            )

        rejection = self._healthy_driver_rejection()
        if rejection is not None:
            return self._blocked(command_text, action, rejection)

        if action == ACTION_PUMP_ON:
            return self._output_gate(
                command_text,
                action,
                pump_enabled=True,
            )

        is_pick = action == ACTION_MOVE_TO_PICK
        configured = (
            self.pick_position_configured
            if is_pick
            else self.start_position_configured
        )
        target = (
            self.pick_position_m if is_pick else self.start_position_m
        )
        if self.reported_driver_dry_run is not True and not configured:
            return self._blocked(
                command_text,
                action,
                'position_not_configured',
            )
        return self._output_gate(
            command_text,
            action,
            target_position_m=target,
        )
