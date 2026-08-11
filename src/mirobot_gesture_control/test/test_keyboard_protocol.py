"""Pure tests for timestamped Open-Palm keyboard messages."""

from mirobot_gesture_control.keyboard_protocol import (
    decode_keyboard_command,
    decode_keyboard_gate,
    encode_keyboard_command,
    encode_keyboard_gate,
    KeyboardCommandEvent,
    KeyboardGateEvent,
)

import pytest


def test_keyboard_protocol_round_trips_gate_and_command() -> None:
    assert decode_keyboard_gate(
        encode_keyboard_gate(True, 123456789, 123456700)
    ) == KeyboardGateEvent(123456789, 123456700, True)
    assert decode_keyboard_gate(
        encode_keyboard_gate(False, 123456790, 123456700)
    ) == KeyboardGateEvent(123456790, 123456700, False)
    assert decode_keyboard_gate(
        encode_keyboard_gate(False, 123456791, 0)
    ) == KeyboardGateEvent(123456791, 0, False)
    assert decode_keyboard_command(
        encode_keyboard_command('W', 123456789, 123456700)
    ) == KeyboardCommandEvent(123456789, 123456700, 'w')


def test_keyboard_protocol_uses_versioned_activation_envelope() -> None:
    assert (
        encode_keyboard_gate(True, 200, 100)
        == 'v1:200:100:1'
    )
    assert (
        encode_keyboard_gate(False, 201, 100)
        == 'v1:201:100:0'
    )
    assert (
        encode_keyboard_command('A', 202, 100)
        == 'v1:202:100:a'
    )


@pytest.mark.parametrize(
    'payload',
    [
        '',
        'v1:123:1',
        'v2:123:100:1',
        'v1:0:100:1',
        'v1:-1:100:1',
        'v1:not-a-number:100:1',
        'v1:123:-1:1',
        'v1:123:not-a-number:1',
        'v1:123:0:1',
        'v1:123:124:1',
        'v1:123:124:0',
        'v1:123:100:true',
        'v1:123:100:1:extra',
    ],
)
def test_invalid_keyboard_gate_is_rejected(payload: str) -> None:
    with pytest.raises(ValueError):
        decode_keyboard_gate(payload)


@pytest.mark.parametrize(
    'payload',
    [
        '',
        'v1:123:w',
        'v2:123:100:w',
        'v1:-1:100:w',
        'v1:123:-1:w',
        'v1:123:0:w',
        'v1:123:124:w',
        'v1:123:100:q',
        'v1:123:100:W',
        'v1:123:100:w:extra',
    ],
)
def test_invalid_keyboard_command_is_rejected(payload: str) -> None:
    with pytest.raises(ValueError):
        decode_keyboard_command(payload)


@pytest.mark.parametrize(
    ('active', 'timestamp_ns', 'activation_ns'),
    [
        (True, 123, 0),
        (True, 0, 123),
        (False, -1, 0),
        (False, 123, -1),
        (False, 123, True),
        (False, 123, 124),
    ],
)
def test_invalid_keyboard_gate_values_cannot_be_encoded(
    active: bool,
    timestamp_ns: int,
    activation_ns: int,
) -> None:
    with pytest.raises(ValueError):
        encode_keyboard_gate(active, timestamp_ns, activation_ns)


@pytest.mark.parametrize(
    ('key', 'timestamp_ns', 'activation_ns'),
    [
        ('q', 123, 100),
        ('w', 0, 100),
        ('w', 123, 0),
        ('w', 123, -1),
        ('w', 123, False),
        ('w', 123, 124),
    ],
)
def test_invalid_keyboard_command_values_cannot_be_encoded(
    key: str,
    timestamp_ns: int,
    activation_ns: int,
) -> None:
    with pytest.raises(ValueError):
        encode_keyboard_command(key, timestamp_ns, activation_ns)
