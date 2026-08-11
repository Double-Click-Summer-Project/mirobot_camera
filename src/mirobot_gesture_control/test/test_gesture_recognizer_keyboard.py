"""Keyboard-gate tests for the ROS gesture recognizer node."""

from __future__ import annotations

from types import SimpleNamespace
from typing import Any

from mirobot_gesture_control import (
    gesture_recognizer_node as recognizer_module,
)
from mirobot_gesture_control.gesture_recognizer_node import (
    _is_keyboard_active,
    _keyboard_command,
    _keyboard_overlay_lines,
    GestureRecognizerNode,
    KEYBOARD_HELP,
)
from mirobot_gesture_control.keyboard_protocol import (
    decode_keyboard_command,
    decode_keyboard_gate,
    KeyboardCommandEvent,
    KeyboardGateEvent,
)


class FakePublisher:
    """Collect ROS message data without constructing a ROS graph."""

    def __init__(self, *, fail: bool = False) -> None:
        self.values: list[Any] = []
        self.fail = fail

    def publish(self, message: Any) -> None:
        if self.fail:
            raise RuntimeError('publisher unavailable')
        self.values.append(message.data)


class FakeLogger:
    """Collect log calls made by exit and error paths."""

    def __init__(self) -> None:
        self.entries: list[tuple[str, str]] = []

    def info(self, message: str) -> None:
        self.entries.append(('info', message))

    def error(self, message: str) -> None:
        self.entries.append(('error', message))


class FakeTimer:
    """Record whether a shutdown path cancels frame processing."""

    def __init__(self) -> None:
        self.cancelled = False

    def cancel(self) -> None:
        self.cancelled = True


class KeyboardPublisherHarness:
    """Bind the keyboard publisher methods without opening a camera."""

    _publish_keyboard_active = GestureRecognizerNode._publish_keyboard_active
    _publish_keyboard_command = (
        GestureRecognizerNode._publish_keyboard_command
    )

    def __init__(self) -> None:
        self._keyboard_active = False
        self._keyboard_activation_ns = 0
        self._keyboard_active_publisher = FakePublisher()
        self._keyboard_command_publisher = FakePublisher()


class FakeCapture:
    """Return a valid opaque frame for each requested processing cycle."""

    def read(self) -> tuple[bool, object]:
        return True, object()


class FakeCv2:
    """Provide only the non-GUI image operations used by headless mode."""

    COLOR_BGR2RGB = 1

    def flip(self, frame: object, code: int) -> object:
        return frame

    def cvtColor(self, frame: object, code: int) -> object:
        return frame

    def waitKey(self, delay: int) -> int:
        raise AssertionError(
            'headless processing must not read keyboard input'
        )


class FakeWindowCv2(FakeCv2):
    """Return one configured key from an otherwise inert OpenCV window."""

    def __init__(self, key: int) -> None:
        self.key = key
        self.imshow_calls = 0

    def imshow(self, title: str, frame: object) -> None:
        self.imshow_calls += 1

    def waitKey(self, delay: int) -> int:
        return self.key


class FakeRecognizer:
    """Return a result whose details are ignored by the fake stabilizer."""

    def recognize_for_video(self, image: object, timestamp: int) -> object:
        return SimpleNamespace(hand_landmarks=[], gestures=[])


class FakeStabilizer:
    """Expose a replaceable state while accepting frame observations."""

    def __init__(self, state: SimpleNamespace) -> None:
        self.state = state
        self.min_score = 0.7

    def update(self, *args: Any) -> SimpleNamespace:
        return self.state


class FakeLatch:
    """Suppress unrelated stable gesture events in keyboard tests."""

    def update(self, state: SimpleNamespace) -> None:
        return None


class HeadlessFrameHarness(KeyboardPublisherHarness):
    """Run the real frame callback with camera and ROS edges replaced."""

    _process_frame = GestureRecognizerNode._process_frame

    def __init__(self, state: SimpleNamespace) -> None:
        super().__init__()
        self._capture = FakeCapture()
        self._camera_index = 0
        self._fps = 0.0
        self._previous_frame_time = None
        self._last_video_timestamp = None
        self._cv2 = FakeCv2()
        self._mp = SimpleNamespace(
            ImageFormat=SimpleNamespace(SRGB=1),
            Image=lambda **kwargs: object(),
        )
        self._recognizer = FakeRecognizer()
        self._model_path = 'fake.task'
        self._stabilizer = FakeStabilizer(state)
        self._latch = FakeLatch()
        self._publisher = FakePublisher()
        self._show_window = False


class WindowFrameHarness(HeadlessFrameHarness):
    """Run one real frame callback through the OpenCV key branch."""

    def __init__(self, state: SimpleNamespace, key: int) -> None:
        super().__init__(state)
        self._cv2 = FakeWindowCv2(key)
        self._show_window = True
        self._timer = FakeTimer()
        self._logger = FakeLogger()

    def get_logger(self) -> FakeLogger:
        return self._logger


class CleanupHarness(KeyboardPublisherHarness):
    """Bind runtime cleanup with no real camera or GUI resources."""

    _cleanup_runtime = GestureRecognizerNode._cleanup_runtime

    def __init__(self) -> None:
        super().__init__()
        self._cleaned = False
        self._capture = None
        self._recognizer = None
        self._cv2 = None


class ErrorHarness(KeyboardPublisherHarness):
    """Bind the processing error shutdown path without a ROS node."""

    _stop_after_error = GestureRecognizerNode._stop_after_error

    def __init__(self) -> None:
        super().__init__()
        self._exit_code = 0
        self._timer = FakeTimer()
        self._logger = FakeLogger()

    def get_logger(self) -> FakeLogger:
        return self._logger


def _state(
    gesture_name: str | None,
    *,
    stable: bool,
    supported: bool = True,
) -> SimpleNamespace:
    return SimpleNamespace(
        gesture_name=gesture_name,
        stable=stable,
        supported=supported,
    )


def test_only_stable_supported_open_palm_activates_keyboard() -> None:
    assert _is_keyboard_active(
        _state('Open_Palm', stable=True),
    ) is True

    locked_states = (
        _state('Open_Palm', stable=False),
        _state('Open_Palm', stable=True, supported=False),
        _state('Victory', stable=True),
        _state(None, stable=False, supported=False),
    )
    assert all(not _is_keyboard_active(state) for state in locked_states)


def test_axis_keys_require_active_state_and_publish_lowercase() -> None:
    expected = {
        'w': 'w',
        's': 's',
        'a': 'a',
        'd': 'd',
        'r': 'r',
        'f': 'f',
        'W': 'w',
        'S': 's',
        'A': 'a',
        'D': 'd',
        'R': 'r',
        'F': 'f',
    }
    for key, command in expected.items():
        assert _keyboard_command(ord(key), True) == command
        assert _keyboard_command(ord(key), False) is None

    assert _keyboard_command(ord('q'), True) is None
    assert _keyboard_command(27, True) is None
    assert _keyboard_command(255, True) is None


def test_keyboard_publishers_emit_gate_updates_and_guard_commands() -> None:
    harness = KeyboardPublisherHarness()

    harness._publish_keyboard_active(True, 101)
    assert harness._publish_keyboard_command(ord('W'), True, 101) is True
    harness._publish_keyboard_active(False, 102)
    assert [
        decode_keyboard_gate(payload)
        for payload in harness._keyboard_active_publisher.values
    ] == [
        KeyboardGateEvent(101, 101, True),
        KeyboardGateEvent(102, 101, False),
    ]
    assert harness._keyboard_active is False

    assert harness._publish_keyboard_command(ord('w'), False, 103) is False
    assert decode_keyboard_command(
        harness._keyboard_command_publisher.values[0]
    ) == KeyboardCommandEvent(101, 101, 'w')


def test_activation_id_changes_only_on_a_new_rising_edge() -> None:
    harness = KeyboardPublisherHarness()

    for active, timestamp_ns in (
        (False, 100),
        (True, 200),
        (True, 300),
        (False, 400),
        (False, 500),
        (True, 600),
    ):
        harness._publish_keyboard_active(active, timestamp_ns)

    events = [
        decode_keyboard_gate(payload)
        for payload in harness._keyboard_active_publisher.values
    ]
    assert events == [
        KeyboardGateEvent(100, 0, False),
        KeyboardGateEvent(200, 200, True),
        KeyboardGateEvent(300, 200, True),
        KeyboardGateEvent(400, 200, False),
        KeyboardGateEvent(500, 200, False),
        KeyboardGateEvent(600, 600, True),
    ]


def test_headless_frame_publishes_gate_but_never_reads_keys() -> None:
    harness = HeadlessFrameHarness(_state('Open_Palm', stable=True))

    harness._process_frame()
    harness._stabilizer.state = _state(
        None,
        stable=False,
        supported=False,
    )
    harness._process_frame()

    events = [
        decode_keyboard_gate(payload)
        for payload in harness._keyboard_active_publisher.values
    ]
    assert [event.active for event in events] == [True, False]
    assert all(event.timestamp_ns > 0 for event in events)
    assert events[0].activation_ns == events[0].timestamp_ns
    assert events[1].activation_ns == events[0].activation_ns
    assert harness._keyboard_command_publisher.values == []


def _disable_drawing(monkeypatch: Any) -> None:
    monkeypatch.setattr(
        recognizer_module,
        '_draw_hand',
        lambda *args, **kwargs: None,
    )
    monkeypatch.setattr(
        recognizer_module,
        '_draw_information_panel',
        lambda *args, **kwargs: None,
    )
    monkeypatch.setattr(
        recognizer_module,
        '_build_overlay_lines',
        lambda *args, **kwargs: [],
    )


def test_active_frames_share_timestamp_with_key_and_keep_activation_id(
    monkeypatch: Any,
) -> None:
    _disable_drawing(monkeypatch)
    timestamps = iter((987654321, 987654400))
    monkeypatch.setattr(
        recognizer_module.time,
        'monotonic_ns',
        lambda: next(timestamps),
    )
    harness = WindowFrameHarness(
        _state('Open_Palm', stable=True),
        ord('W'),
    )

    harness._process_frame()
    harness._process_frame()

    gates = [
        decode_keyboard_gate(payload)
        for payload in harness._keyboard_active_publisher.values
    ]
    commands = [
        decode_keyboard_command(payload)
        for payload in harness._keyboard_command_publisher.values
    ]
    assert gates == [
        KeyboardGateEvent(987654321, 987654321, True),
        KeyboardGateEvent(987654400, 987654321, True),
    ]
    assert commands == [
        KeyboardCommandEvent(987654321, 987654321, 'w'),
        KeyboardCommandEvent(987654400, 987654321, 'w'),
    ]


def test_q_or_escape_publishes_a_new_lock_envelope_before_stopping(
    monkeypatch: Any,
) -> None:
    _disable_drawing(monkeypatch)
    monkeypatch.setattr(recognizer_module.rclpy, 'ok', lambda: False)
    for exit_key in (ord('q'), 27):
        timestamps = iter((1000000000, 1000000001))
        monkeypatch.setattr(
            recognizer_module.time,
            'monotonic_ns',
            lambda: next(timestamps),
        )
        harness = WindowFrameHarness(
            _state('Open_Palm', stable=True),
            exit_key,
        )

        harness._process_frame()

        events = [
            decode_keyboard_gate(payload)
            for payload in harness._keyboard_active_publisher.values
        ]
        assert events == [
            KeyboardGateEvent(1000000000, 1000000000, True),
            KeyboardGateEvent(1000000001, 1000000000, False),
        ]
        assert harness._keyboard_command_publisher.values == []
        assert harness._timer.cancelled is True


def test_cleanup_publishes_a_timestamped_lock(monkeypatch: Any) -> None:
    monkeypatch.setattr(
        recognizer_module.time,
        'monotonic_ns',
        lambda: 2000000000,
    )
    harness = CleanupHarness()
    harness._keyboard_active = True
    harness._keyboard_activation_ns = 1999999999

    harness._cleanup_runtime()

    assert decode_keyboard_gate(
        harness._keyboard_active_publisher.values[0]
    ) == KeyboardGateEvent(2000000000, 1999999999, False)
    assert harness._keyboard_active is False


def test_error_publishes_a_timestamped_lock(monkeypatch: Any) -> None:
    monkeypatch.setattr(
        recognizer_module.time,
        'monotonic_ns',
        lambda: 3000000000,
    )
    monkeypatch.setattr(recognizer_module.rclpy, 'ok', lambda: False)
    harness = ErrorHarness()
    harness._keyboard_active = True
    harness._keyboard_activation_ns = 2999999999

    harness._stop_after_error('camera failed')

    assert decode_keyboard_gate(
        harness._keyboard_active_publisher.values[0]
    ) == KeyboardGateEvent(3000000000, 2999999999, False)
    assert harness._exit_code == 1
    assert harness._timer.cancelled is True


def test_cleanup_publish_can_be_best_effort() -> None:
    harness = KeyboardPublisherHarness()
    harness._keyboard_active = True
    harness._keyboard_active_publisher = FakePublisher(fail=True)

    harness._publish_keyboard_active(False, best_effort=True)

    assert harness._keyboard_active is False


def test_overlay_always_shows_gate_state_and_axis_mapping() -> None:
    active = _keyboard_overlay_lines(True)
    locked = _keyboard_overlay_lines(False)

    assert active[0].text == 'Keyboard: ACTIVE'
    assert locked[0].text == 'Keyboard: LOCKED'
    assert active[1].text == KEYBOARD_HELP
    assert locked[1].text == KEYBOARD_HELP
    assert '+X/-X' in KEYBOARD_HELP
    assert '+Y/-Y' in KEYBOARD_HELP
    assert '+Z/-Z' in KEYBOARD_HELP
