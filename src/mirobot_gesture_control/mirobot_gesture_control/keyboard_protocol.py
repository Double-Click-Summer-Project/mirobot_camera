"""Versioned, timestamped messages for Open-Palm keyboard control."""

from __future__ import annotations

from dataclasses import dataclass


PROTOCOL_VERSION = 'v1'
KEYBOARD_KEYS = frozenset('wsadrf')


@dataclass(frozen=True)
class KeyboardGateEvent:
    """One camera-frame keyboard activation heartbeat."""

    timestamp_ns: int
    activation_ns: int
    active: bool


@dataclass(frozen=True)
class KeyboardCommandEvent:
    """One key captured during a specific active camera frame."""

    timestamp_ns: int
    activation_ns: int
    key: str


def _timestamp_ns(value: int) -> int:
    if isinstance(value, bool):
        raise ValueError('timestamp_ns must be a positive integer')
    timestamp = int(value)
    if timestamp != value or timestamp <= 0:
        raise ValueError('timestamp_ns must be a positive integer')
    return timestamp


def _activation_ns(value: int) -> int:
    if isinstance(value, bool):
        raise ValueError('activation_ns must be a non-negative integer')
    activation = int(value)
    if activation != value or activation < 0:
        raise ValueError('activation_ns must be a non-negative integer')
    return activation


def _parts(payload: str, label: str) -> tuple[str, int, int, str]:
    fields = str(payload).strip().split(':')
    if len(fields) != 4 or fields[0] != PROTOCOL_VERSION:
        raise ValueError(
            f'{label} must use '
            f'{PROTOCOL_VERSION}:timestamp_ns:activation_ns:value'
        )
    try:
        timestamp = _timestamp_ns(int(fields[1]))
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{label} has an invalid timestamp_ns') from exc
    try:
        activation = _activation_ns(int(fields[2]))
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{label} has an invalid activation_ns') from exc
    return fields[0], timestamp, activation, fields[3]


def encode_keyboard_gate(
    active: bool,
    timestamp_ns: int,
    activation_ns: int,
) -> str:
    """Encode one active/locked frame heartbeat."""
    timestamp = _timestamp_ns(timestamp_ns)
    activation = _activation_ns(activation_ns)
    is_active = bool(active)
    if is_active and activation == 0:
        raise ValueError('an active keyboard gate requires activation_ns')
    if activation > timestamp:
        raise ValueError('activation_ns cannot be later than timestamp_ns')
    state = '1' if is_active else '0'
    return f'{PROTOCOL_VERSION}:{timestamp}:{activation}:{state}'


def decode_keyboard_gate(payload: str) -> KeyboardGateEvent:
    """Decode and validate one keyboard heartbeat."""
    _, timestamp, activation, state = _parts(payload, 'keyboard gate')
    if state not in {'0', '1'}:
        raise ValueError('keyboard gate state must be 0 or 1')
    active = state == '1'
    if active and activation == 0:
        raise ValueError('an active keyboard gate requires activation_ns')
    if activation > timestamp:
        raise ValueError('activation_ns cannot be later than timestamp_ns')
    return KeyboardGateEvent(timestamp, activation, active)


def encode_keyboard_command(
    key: str,
    timestamp_ns: int,
    activation_ns: int,
) -> str:
    """Encode one normalized XYZ jog key and its camera-frame time."""
    normalized_key = str(key).strip().casefold()
    if normalized_key not in KEYBOARD_KEYS:
        raise ValueError('keyboard command key must be one of wsadrf')
    timestamp = _timestamp_ns(timestamp_ns)
    activation = _activation_ns(activation_ns)
    if activation == 0:
        raise ValueError('a keyboard command requires activation_ns')
    if activation > timestamp:
        raise ValueError('activation_ns cannot be later than timestamp_ns')
    return (
        f'{PROTOCOL_VERSION}:{timestamp}:{activation}:{normalized_key}'
    )


def decode_keyboard_command(payload: str) -> KeyboardCommandEvent:
    """Decode and validate one timestamped XYZ jog key."""
    _, timestamp, activation, key = _parts(payload, 'keyboard command')
    if key not in KEYBOARD_KEYS:
        raise ValueError('keyboard command key must be one of wsadrf')
    if activation == 0:
        raise ValueError('a keyboard command requires activation_ns')
    if activation > timestamp:
        raise ValueError('activation_ns cannot be later than timestamp_ns')
    return KeyboardCommandEvent(timestamp, activation, key)
