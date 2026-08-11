"""ROS-independent safety and mapping logic for gesture robot commands."""

from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Mapping, Optional, Sequence

from .gesture_logic import GESTURE_ACTIONS


ACTION_PUMP_ON = 'PUMP_ON'
ACTION_PUMP_OFF = 'PUMP_OFF'
ACTION_RETURN_TO_START = 'RETURN_TO_START'
ACTION_KEYBOARD_CONTROL = 'KEYBOARD_CONTROL'
ACTION_KEYBOARD_MOVE = 'KEYBOARD_MOVE'

DEFAULT_KEYBOARD_ACTIVE_TIMEOUT_S = 0.3
DEFAULT_XYZ_FEEDBACK_TIMEOUT_S = 0.5
DEFAULT_KEYBOARD_STEP_M = 0.005
DEFAULT_DRY_RUN_INITIAL_XYZ_M = (0.2, 0.0, 0.22)
JOINT_NAMES = tuple(f'joint{index}' for index in range(1, 7))
ZERO_JOINT_POSITIONS_RAD = (0.0,) * len(JOINT_NAMES)

SUPPORTED_ACTIONS = frozenset(GESTURE_ACTIONS.values())
_GESTURES_CASEFOLD: Mapping[str, str] = {
    name.casefold(): name for name in GESTURE_ACTIONS
}
_ACTIONS_CASEFOLD: Mapping[str, str] = {
    action.casefold(): action for action in SUPPORTED_ACTIONS
}
_KEY_DELTAS: Mapping[str, tuple[float, float, float]] = {
    'w': (1.0, 0.0, 0.0),
    's': (-1.0, 0.0, 0.0),
    'a': (0.0, 1.0, 0.0),
    'd': (0.0, -1.0, 0.0),
    'r': (0.0, 0.0, 1.0),
    'f': (0.0, 0.0, -1.0),
}


def normalize_action(command: str) -> Optional[str]:
    """Map either a gesture name or action label to a controller action."""
    normalized = str(command).strip()
    if not normalized:
        return None

    gesture = _GESTURES_CASEFOLD.get(normalized.casefold())
    if gesture is not None:
        return GESTURE_ACTIONS[gesture]
    return _ACTIONS_CASEFOLD.get(normalized.casefold())


def _positive_finite(value: float, label: str) -> float:
    converted = float(value)
    if not math.isfinite(converted) or converted <= 0.0:
        raise ValueError(f'{label} must be a positive finite number')
    return converted


def _position(values: Sequence[float], label: str) -> tuple[float, ...]:
    converted = tuple(float(value) for value in values)
    if len(converted) != 3 or not all(math.isfinite(v) for v in converted):
        raise ValueError(f'{label} must contain three finite coordinates')
    return converted


@dataclass(frozen=True)
class ActionDecision:
    """Result of applying controller state and safety gates to one input."""

    command: str
    action: Optional[str]
    dispatch: bool
    reason: str
    pump_enabled: Optional[bool] = None
    target_position_m: Optional[tuple[float, ...]] = None
    joint_positions_rad: Optional[tuple[float, ...]] = None


class GestureActionPlanner:
    """Turn gesture and keyboard events into safe downstream operations."""

    def __init__(
        self,
        *,
        controller_dry_run: bool = True,
        driver_dry_run: bool = False,
        hardware_enabled: bool = False,
        keyboard_active_timeout_s: float = (
            DEFAULT_KEYBOARD_ACTIVE_TIMEOUT_S
        ),
        xyz_feedback_timeout_s: float = DEFAULT_XYZ_FEEDBACK_TIMEOUT_S,
        keyboard_step_m: float = DEFAULT_KEYBOARD_STEP_M,
        dry_run_initial_xyz_m: Sequence[float] = (
            DEFAULT_DRY_RUN_INITIAL_XYZ_M
        ),
    ) -> None:
        """Configure independent controller, driver, and hardware gates."""
        self.controller_dry_run = bool(controller_dry_run)
        self.driver_dry_run = bool(driver_dry_run)
        self.hardware_enabled = bool(hardware_enabled)
        self.keyboard_active_timeout_s = _positive_finite(
            keyboard_active_timeout_s,
            'keyboard_active_timeout_s',
        )
        self._keyboard_active_timeout_ns = max(
            1,
            int(self.keyboard_active_timeout_s * 1_000_000_000),
        )
        self.xyz_feedback_timeout_s = _positive_finite(
            xyz_feedback_timeout_s,
            'xyz_feedback_timeout_s',
        )
        self.keyboard_step_m = _positive_finite(
            keyboard_step_m,
            'keyboard_step_m',
        )
        self.dry_run_initial_xyz_m = _position(
            dry_run_initial_xyz_m,
            'dry_run_initial_xyz_m',
        )

        self.reported_driver_dry_run: Optional[bool] = None
        self.connected = False
        self.motion_enabled = False
        self.busy = False

        self.keyboard_active = False
        self._keyboard_gate_source_ns: Optional[int] = None
        self._keyboard_activation_ns: Optional[int] = None
        self._last_keyboard_activation_ns = 0
        self._last_keyboard_gate_source_ns: Optional[int] = None
        self._last_keyboard_command_source_ns: Optional[int] = None
        self._xyz_position_m: Optional[tuple[float, ...]] = None
        self._xyz_feedback_time: Optional[float] = None
        self._dry_run_xyz_m = self.dry_run_initial_xyz_m

    @staticmethod
    def _monotonic_time(now: Optional[float]) -> float:
        current_time = time.monotonic() if now is None else float(now)
        if not math.isfinite(current_time):
            raise ValueError('now must be a finite monotonic timestamp')
        return current_time

    @staticmethod
    def _seconds_to_ns(value: float) -> int:
        return int(value * 1_000_000_000)

    @staticmethod
    def _source_monotonic_ns(value: int) -> int:
        if isinstance(value, bool):
            raise ValueError('source_monotonic_ns must be a positive integer')
        converted = int(value)
        if converted != value or converted <= 0:
            raise ValueError('source_monotonic_ns must be a positive integer')
        return converted

    @staticmethod
    def _source_activation_ns(value: int) -> int:
        if isinstance(value, bool):
            raise ValueError(
                'source_activation_ns must be a non-negative integer'
            )
        converted = int(value)
        if converted != value or converted < 0:
            raise ValueError(
                'source_activation_ns must be a non-negative integer'
            )
        return converted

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
        if connected is not None:
            self.connected = bool(connected)
        if motion_enabled is not None:
            self.motion_enabled = bool(motion_enabled)
        if busy is not None:
            self.busy = bool(busy)

    def update_keyboard_active(
        self,
        active: bool,
        *,
        source_monotonic_ns: int,
        source_activation_ns: int,
        now: Optional[float] = None,
    ) -> bool:
        """Accept one fresh, strictly ordered source gate heartbeat."""
        current_time = self._monotonic_time(now)
        try:
            source_time = self._source_monotonic_ns(source_monotonic_ns)
            activation = self._source_activation_ns(source_activation_ns)
        except (TypeError, ValueError):
            self.deactivate_keyboard()
            return False

        is_active = bool(active)
        if is_active and activation == 0:
            self.deactivate_keyboard()
            return False
        if activation > source_time:
            self.deactivate_keyboard()
            return False

        last_source = self._last_keyboard_gate_source_ns
        if last_source is not None and source_time <= last_source:
            self.deactivate_keyboard()
            return False

        current_time_ns = self._seconds_to_ns(current_time)
        source_age_ns = current_time_ns - source_time
        if source_age_ns < 0:
            self.deactivate_keyboard()
            return False

        self._last_keyboard_gate_source_ns = source_time
        if source_age_ns >= self._keyboard_active_timeout_ns:
            self.deactivate_keyboard()
            return False

        if is_active:
            is_continuous = (
                self.keyboard_active
                and activation == self._keyboard_activation_ns
            )
            is_new_activation = (
                activation > self._last_keyboard_activation_ns
            )
            if not is_continuous and not is_new_activation:
                self.deactivate_keyboard()
                return False
            self.keyboard_active = True
            self._keyboard_activation_ns = activation
            self._last_keyboard_activation_ns = max(
                self._last_keyboard_activation_ns,
                activation,
            )
            self._keyboard_gate_source_ns = source_time
            return True

        if activation < self._last_keyboard_activation_ns:
            self.deactivate_keyboard()
            return False
        self._last_keyboard_activation_ns = activation
        self.deactivate_keyboard()
        return True

    def deactivate_keyboard(self) -> None:
        """Fail closed without advancing the accepted source sequence."""
        self.keyboard_active = False
        self._keyboard_gate_source_ns = None
        self._keyboard_activation_ns = None

    def update_xyz(
        self,
        position_m: Sequence[float],
        *,
        now: Optional[float] = None,
    ) -> bool:
        """Record finite driver XYZ feedback and its monotonic receive time."""
        current_time = self._monotonic_time(now)
        try:
            position = _position(position_m, 'xyz feedback')
        except (TypeError, ValueError):
            self._xyz_position_m = None
            self._xyz_feedback_time = None
            return False
        self._xyz_position_m = position
        self._xyz_feedback_time = current_time
        return True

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
        joint_positions_rad: Optional[tuple[float, ...]] = None,
    ) -> ActionDecision:
        if self.controller_dry_run:
            return ActionDecision(
                command,
                action,
                False,
                'controller_dry_run',
                pump_enabled,
                target_position_m,
                joint_positions_rad,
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
                joint_positions_rad,
            )
        return ActionDecision(
            command,
            action,
            True,
            'dispatch',
            pump_enabled,
            target_position_m,
            joint_positions_rad,
        )

    def handle(
        self,
        command: str,
        *,
        now: Optional[float] = None,
    ) -> ActionDecision:
        """Plan one stable gesture without importing ROS interfaces."""
        # Validate injectable timestamps consistently for every gesture.
        self._monotonic_time(now)
        command_text = str(command).strip()
        action = normalize_action(command_text)
        if action is None:
            return self._blocked(command_text, None, 'unsupported_command')

        if action == ACTION_KEYBOARD_CONTROL:
            return ActionDecision(
                command_text,
                action,
                False,
                'keyboard_control',
            )

        if action == ACTION_PUMP_OFF:
            # Emergency-safe pump release retains the sole exception to the
            # hardware and driver-health gates. Controller dry-run still
            # prevents every actual output.
            return self._output_gate(
                command_text,
                action,
                pump_enabled=False,
            )

        if action == ACTION_PUMP_ON:
            if not self.controller_dry_run:
                rejection = self._healthy_driver_rejection()
                if rejection is not None:
                    return self._blocked(command_text, action, rejection)
            return self._output_gate(
                command_text,
                action,
                pump_enabled=True,
            )

        if action == ACTION_RETURN_TO_START:
            if not self.controller_dry_run:
                rejection = self._healthy_driver_rejection()
                if rejection is not None:
                    return self._blocked(command_text, action, rejection)
            decision = self._output_gate(
                command_text,
                action,
                joint_positions_rad=ZERO_JOINT_POSITIONS_RAD,
            )
            if decision.dispatch and self.reported_driver_dry_run:
                self._dry_run_xyz_m = self.dry_run_initial_xyz_m
            return decision

        return self._blocked(command_text, action, 'unsupported_action')

    def _keyboard_active_rejection(self, now_ns: int) -> Optional[str]:
        if not self.keyboard_active or self._keyboard_gate_source_ns is None:
            return 'keyboard_inactive'
        age_ns = now_ns - self._keyboard_gate_source_ns
        if age_ns < 0 or age_ns >= self._keyboard_active_timeout_ns:
            self.deactivate_keyboard()
            return 'keyboard_active_timeout'
        return None

    def _real_xyz_rejection(self, now: float) -> Optional[str]:
        if self._xyz_position_m is None or self._xyz_feedback_time is None:
            return 'xyz_unavailable'
        age = now - self._xyz_feedback_time
        if age < 0.0 or age >= self.xyz_feedback_timeout_s:
            return 'xyz_feedback_stale'
        return None

    def handle_keyboard(
        self,
        command: str,
        *,
        source_monotonic_ns: int,
        source_activation_ns: int,
        now: Optional[float] = None,
    ) -> ActionDecision:
        """Plan one relative XYZ key command while an open palm is recent."""
        current_time = self._monotonic_time(now)
        current_time_ns = self._seconds_to_ns(current_time)
        command_text = str(command).strip()
        normalized_key = command_text.casefold()
        delta = _KEY_DELTAS.get(normalized_key)
        if delta is None:
            return self._blocked(
                command_text,
                ACTION_KEYBOARD_MOVE,
                'unsupported_key',
            )

        active_rejection = self._keyboard_active_rejection(current_time_ns)
        if active_rejection is not None:
            return self._blocked(
                command_text,
                ACTION_KEYBOARD_MOVE,
                active_rejection,
            )

        try:
            command_source_ns = self._source_monotonic_ns(
                source_monotonic_ns
            )
        except (TypeError, ValueError):
            return self._blocked(
                command_text,
                ACTION_KEYBOARD_MOVE,
                'keyboard_command_timestamp_invalid',
            )
        try:
            command_activation_ns = self._source_activation_ns(
                source_activation_ns
            )
        except (TypeError, ValueError):
            return self._blocked(
                command_text,
                ACTION_KEYBOARD_MOVE,
                'keyboard_activation_invalid',
            )
        if command_activation_ns == 0:
            return self._blocked(
                command_text,
                ACTION_KEYBOARD_MOVE,
                'keyboard_activation_invalid',
            )

        command_age_ns = current_time_ns - command_source_ns
        if command_age_ns < 0:
            return self._blocked(
                command_text,
                ACTION_KEYBOARD_MOVE,
                'keyboard_command_from_future',
            )
        if command_age_ns >= self._keyboard_active_timeout_ns:
            return self._blocked(
                command_text,
                ACTION_KEYBOARD_MOVE,
                'keyboard_command_stale',
            )

        active_activation = self._keyboard_activation_ns
        if command_activation_ns != active_activation:
            return self._blocked(
                command_text,
                ACTION_KEYBOARD_MOVE,
                'keyboard_activation_mismatch',
            )
        if command_source_ns < command_activation_ns:
            return self._blocked(
                command_text,
                ACTION_KEYBOARD_MOVE,
                'keyboard_command_before_activation',
            )

        gate_source = self._keyboard_gate_source_ns
        if gate_source is None or command_source_ns > gate_source:
            last_command = self._last_keyboard_command_source_ns
            if last_command is None or command_source_ns > last_command:
                self._last_keyboard_command_source_ns = command_source_ns
            return self._blocked(
                command_text,
                ACTION_KEYBOARD_MOVE,
                'keyboard_gate_out_of_order',
            )

        last_command = self._last_keyboard_command_source_ns
        if last_command is not None and command_source_ns <= last_command:
            return self._blocked(
                command_text,
                ACTION_KEYBOARD_MOVE,
                'keyboard_command_out_of_order',
            )
        # Consume an authenticated envelope before downstream state gates so
        # a rejected attempt cannot be replayed later under healthier state.
        self._last_keyboard_command_source_ns = command_source_ns

        if self.controller_dry_run:
            base = self.dry_run_initial_xyz_m
            target = tuple(
                value + direction * self.keyboard_step_m
                for value, direction in zip(base, delta)
            )
            decision = self._output_gate(
                command_text,
                ACTION_KEYBOARD_MOVE,
                target_position_m=target,
            )
            return decision

        rejection = self._healthy_driver_rejection()
        if rejection is not None:
            return self._blocked(
                command_text,
                ACTION_KEYBOARD_MOVE,
                rejection,
            )

        if self.reported_driver_dry_run:
            base = self._dry_run_xyz_m
        else:
            xyz_rejection = self._real_xyz_rejection(current_time)
            if xyz_rejection is not None:
                return self._blocked(
                    command_text,
                    ACTION_KEYBOARD_MOVE,
                    xyz_rejection,
                )
            # The rejection check establishes both fields as non-None.
            assert self._xyz_position_m is not None
            base = self._xyz_position_m

        target = tuple(
            value + direction * self.keyboard_step_m
            for value, direction in zip(base, delta)
        )
        decision = self._output_gate(
            command_text,
            ACTION_KEYBOARD_MOVE,
            target_position_m=target,
        )
        if decision.dispatch and self.reported_driver_dry_run:
            # The dry-run driver has no serial status stream, so maintain a
            # deterministic simulated position for successive key presses.
            self._dry_run_xyz_m = target
        return decision
