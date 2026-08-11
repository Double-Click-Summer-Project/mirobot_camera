"""ROS 2 MediaPipe recognizer that publishes stable gesture-name events."""

from __future__ import annotations

import math
from pathlib import Path
import time
from typing import Any, Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from std_msgs.msg import String

from .gesture_logic import (
    DEFAULT_HOLD_SECONDS,
    DEFAULT_MAX_FRAME_GAP_SECONDS,
    DEFAULT_MIN_SCORE,
    GestureStabilizer,
    resolve_model_path,
    StableGestureCommandLatch,
)
from .keyboard_protocol import (
    encode_keyboard_command,
    encode_keyboard_gate,
)
from .mediapipe_gesture_test import (
    _build_overlay_lines,
    _create_recognizer,
    _draw_hand,
    _draw_information_panel,
    _extract_observation,
    _load_runtime_dependencies,
    _safe_destroy_windows,
    _state_color,
    _update_fps,
    _video_timestamp_ms,
    GREEN,
    OverlayLine,
    YELLOW,
)


WINDOW_TITLE = 'Mirobot Gesture Recognizer - q/ESC to quit'
OPEN_PALM_GESTURE = 'Open_Palm'
KEYBOARD_COMMANDS = {
    ord(key): key.lower()
    for key in 'wsadrfWSADRF'
}
KEYBOARD_HELP = 'Keys: W/S=+X/-X  A/D=+Y/-Y  R/F=+Z/-Z'


def _is_keyboard_active(state: Any) -> bool:
    """Allow jog keys only throughout a stable Open_Palm interval."""
    return bool(
        state.stable
        and state.supported
        and state.gesture_name == OPEN_PALM_GESTURE
    )


def _keyboard_command(key: int, active: bool) -> Optional[str]:
    """Translate an OpenCV key code only while keyboard control is active."""
    if not active:
        return None
    return KEYBOARD_COMMANDS.get(key)


def _keyboard_overlay_lines(active: bool) -> list[OverlayLine]:
    """Build the always-visible keyboard lock status and axis key guide."""
    status = 'ACTIVE' if active else 'LOCKED'
    color = GREEN if active else YELLOW
    return [
        OverlayLine(f'Keyboard: {status}', color),
        OverlayLine(KEYBOARD_HELP, color),
    ]


class GestureRecognizerNode(Node):
    """Recognize one hand and publish each stable interval exactly once."""

    def __init__(self) -> None:
        """Open configured recognition resources without robot interfaces."""
        super().__init__('gesture_recognizer_node')
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('model_path', '')
        self.declare_parameter('min_score', DEFAULT_MIN_SCORE)
        self.declare_parameter('hold_seconds', DEFAULT_HOLD_SECONDS)
        self.declare_parameter(
            'max_frame_gap_seconds',
            DEFAULT_MAX_FRAME_GAP_SECONDS,
        )
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('show_window', True)
        self.declare_parameter('timer_period_s', 0.01)
        self.declare_parameter('gesture_topic', '/gesture_cmd')
        self.declare_parameter(
            'keyboard_active_topic',
            '/gesture_keyboard_active',
        )
        self.declare_parameter(
            'keyboard_command_topic',
            '/gesture_keyboard_cmd',
        )

        self._camera_index = int(
            self.get_parameter('camera_index').value
        )
        self._width = int(self.get_parameter('width').value)
        self._height = int(self.get_parameter('height').value)
        self._show_window = bool(
            self.get_parameter('show_window').value
        )
        min_score = float(self.get_parameter('min_score').value)
        hold_seconds = float(
            self.get_parameter('hold_seconds').value
        )
        max_frame_gap_seconds = float(
            self.get_parameter('max_frame_gap_seconds').value
        )
        timer_period = float(
            self.get_parameter('timer_period_s').value
        )
        gesture_topic = str(
            self.get_parameter('gesture_topic').value
        )
        keyboard_active_topic = str(
            self.get_parameter('keyboard_active_topic').value
        )
        keyboard_command_topic = str(
            self.get_parameter('keyboard_command_topic').value
        )
        explicit_model = str(
            self.get_parameter('model_path').value
        ).strip()

        if self._camera_index < 0:
            raise ValueError('camera_index must be zero or greater')
        if self._width <= 0 or self._height <= 0:
            raise ValueError('width and height must be greater than zero')
        if not math.isfinite(timer_period) or timer_period <= 0.0:
            raise ValueError('timer_period_s must be a positive finite value')

        self._stabilizer = GestureStabilizer(
            min_score,
            hold_seconds,
            max_frame_gap_seconds,
        )
        self._latch = StableGestureCommandLatch()
        self._last_video_timestamp: Optional[int] = None
        self._previous_frame_time: Optional[float] = None
        self._fps = 0.0
        self._capture = None
        self._recognizer = None
        self._cv2 = None
        self._keyboard_active_publisher = None
        self._keyboard_command_publisher = None
        self._keyboard_active = False
        self._keyboard_activation_ns = 0
        self._cleaned = False
        self._exit_code = 0

        model_path = resolve_model_path(explicit_model or None)
        self._model_path = Path(model_path)
        cv2, mp, mp_python, vision = _load_runtime_dependencies()
        self._cv2 = cv2
        self._mp = mp
        try:
            try:
                self._recognizer = _create_recognizer(
                    mp_python,
                    vision,
                    self._model_path,
                )
            except Exception as exc:  # noqa: B902 - MediaPipe errors vary.
                raise RuntimeError(
                    'failed to load MediaPipe Gesture Recognizer model at '
                    f"'{self._model_path}': {exc}"
                ) from exc

            try:
                self._capture = cv2.VideoCapture(self._camera_index)
                opened = self._capture.isOpened()
            except Exception as exc:  # noqa: B902 - camera backends vary.
                raise RuntimeError(
                    f'could not open camera index {self._camera_index}: {exc}'
                ) from exc
            if not opened:
                raise RuntimeError(
                    f'could not open camera index {self._camera_index}; check '
                    'the USB connection, permissions, other camera '
                    'applications, or try another camera_index'
                )

            try:
                self._capture.set(cv2.CAP_PROP_FRAME_WIDTH, self._width)
                self._capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self._height)
            except Exception as exc:  # noqa: B902 - backend setters vary.
                self.get_logger().warning(
                    f'Could not request {self._width}x{self._height}: {exc}'
                )
        except Exception:  # noqa: B902 - cleanup then preserve root failure.
            self._cleanup_runtime()
            raise

        try:
            command_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self._publisher = self.create_publisher(
                String,
                gesture_topic,
                command_qos,
            )
            self._keyboard_active_publisher = self.create_publisher(
                String,
                keyboard_active_topic,
                command_qos,
            )
            self._keyboard_command_publisher = self.create_publisher(
                String,
                keyboard_command_topic,
                command_qos,
            )
            self._publish_keyboard_active(False)
            self._timer = self.create_timer(
                timer_period,
                self._process_frame,
            )
        except Exception:  # noqa: B902 - cleanup then preserve root failure.
            self._cleanup_runtime()
            raise
        self.get_logger().info(
            f'Recognizer ready: camera={self._camera_index}, '
            f'model={self._model_path}, topic={gesture_topic}, '
            f'keyboard_active_topic={keyboard_active_topic}, '
            f'keyboard_command_topic={keyboard_command_topic}'
        )

    def _stop_after_error(self, message: str) -> None:
        self.get_logger().error(message)
        self._exit_code = 1
        self._publish_keyboard_active(False, best_effort=True)
        self._timer.cancel()
        if rclpy.ok():
            rclpy.shutdown()

    def _publish_keyboard_active(
        self,
        active: bool,
        timestamp_ns: Optional[int] = None,
        *,
        best_effort: bool = False,
    ) -> None:
        """Publish the per-frame keyboard gate, optionally during cleanup."""
        event_time_ns = (
            time.monotonic_ns()
            if timestamp_ns is None
            else timestamp_ns
        )
        is_active = bool(active)
        if is_active and not self._keyboard_active:
            self._keyboard_activation_ns = event_time_ns
        self._keyboard_active = is_active
        publisher = self._keyboard_active_publisher
        if publisher is None:
            return
        message = String()
        message.data = encode_keyboard_gate(
            self._keyboard_active,
            event_time_ns,
            self._keyboard_activation_ns,
        )
        try:
            publisher.publish(message)
        except Exception:  # noqa: B902 - shutdown invalidates ROS handles.
            if not best_effort:
                raise

    def _publish_keyboard_command(
        self,
        key: int,
        active: bool,
        timestamp_ns: int,
    ) -> bool:
        """Publish one normalized jog key if the current frame permits it."""
        command = _keyboard_command(key, active)
        if command is None:
            return False
        message = String()
        message.data = encode_keyboard_command(
            command,
            timestamp_ns,
            self._keyboard_activation_ns,
        )
        self._keyboard_command_publisher.publish(message)
        return True

    def _process_frame(self) -> None:
        try:
            ok, frame = self._capture.read()
        except Exception as exc:  # noqa: B902 - camera backends vary.
            self._stop_after_error(
                f'Failed to read camera index {self._camera_index}: {exc}'
            )
            return
        if not ok or frame is None:
            self._stop_after_error(
                f'Failed to read camera index {self._camera_index}; stopping '
                'instead of retrying indefinitely'
            )
            return

        frame_timestamp_ns = time.monotonic_ns()
        now = frame_timestamp_ns / 1_000_000_000.0
        self._fps = _update_fps(
            now,
            self._previous_frame_time,
            self._fps,
        )
        self._previous_frame_time = now
        timestamp_ms = _video_timestamp_ms(
            now,
            self._last_video_timestamp,
        )
        self._last_video_timestamp = timestamp_ms

        try:
            frame = self._cv2.flip(frame, 1)
            rgb_frame = self._cv2.cvtColor(
                frame,
                self._cv2.COLOR_BGR2RGB,
            )
            image = self._mp.Image(
                image_format=self._mp.ImageFormat.SRGB,
                data=rgb_frame,
            )
            result = self._recognizer.recognize_for_video(
                image,
                timestamp_ms,
            )
        except Exception as exc:  # noqa: B902 - runtime backends vary.
            self._stop_after_error(
                f'MediaPipe recognition failed with {self._model_path}: {exc}'
            )
            return

        observation = _extract_observation(result)
        state = self._stabilizer.update(
            observation.hand_detected,
            observation.gesture_name,
            observation.score,
            now,
        )
        command = self._latch.update(state)
        if command is not None:
            message = String()
            message.data = command
            self._publisher.publish(message)
            self.get_logger().info(
                f'Published stable gesture: {command} '
                f'(score={state.score:.2f})'
            )

        keyboard_active = _is_keyboard_active(state)
        try:
            self._publish_keyboard_active(
                keyboard_active,
                frame_timestamp_ns,
            )
        except Exception as exc:  # noqa: B902 - ROS failures vary.
            self._stop_after_error(
                f'Failed to publish keyboard active state: {exc}'
            )
            return

        if not self._show_window:
            return
        color = _state_color(state)
        _draw_hand(self._cv2, frame, observation.landmarks, color)
        overlay_lines = _build_overlay_lines(
            state,
            min_score=self._stabilizer.min_score,
            fps=self._fps,
        )
        overlay_lines.extend(_keyboard_overlay_lines(keyboard_active))
        _draw_information_panel(self._cv2, frame, overlay_lines)
        try:
            self._cv2.imshow(WINDOW_TITLE, frame)
            key = self._cv2.waitKey(1) & 0xFF
        except Exception as exc:  # noqa: B902 - GUI backends vary.
            self._stop_after_error(
                f'OpenCV could not display the webcam window: {exc}'
            )
            return
        if key in (ord('q'), 27):
            self.get_logger().info('Closing gesture recognizer')
            self._publish_keyboard_active(False, best_effort=True)
            self._timer.cancel()
            if rclpy.ok():
                rclpy.shutdown()
            return
        try:
            self._publish_keyboard_command(
                key,
                keyboard_active,
                frame_timestamp_ns,
            )
        except Exception as exc:  # noqa: B902 - ROS failures vary.
            self._stop_after_error(
                f'Failed to publish keyboard command: {exc}'
            )

    def _cleanup_runtime(self) -> None:
        if self._cleaned:
            return
        self._cleaned = True
        self._publish_keyboard_active(False, best_effort=True)
        if self._capture is not None:
            try:
                self._capture.release()
            except Exception as exc:  # noqa: B902 - cleanup stays best effort.
                self.get_logger().warning(
                    f'VideoCapture.release() failed: {exc}'
                )
        if self._recognizer is not None:
            try:
                self._recognizer.close()
            except Exception:  # noqa: B902 - cleanup stays best effort.
                pass
        if self._cv2 is not None:
            _safe_destroy_windows(self._cv2)

    def destroy_node(self) -> None:
        """Release camera, recognizer, and OpenCV resources before ROS."""
        self._cleanup_runtime()
        super().destroy_node()

    @property
    def exit_code(self) -> int:
        """Return zero for operator exit and one for processing failure."""
        return self._exit_code


def main(args: Optional[list[str]] = None) -> int:
    """Run the MediaPipe ROS publisher with deterministic cleanup."""
    rclpy.init(args=args)
    node = None
    try:
        node = GestureRecognizerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        return 0
    except ExternalShutdownException:
        return 0 if node is None else node.exit_code
    except Exception as exc:  # noqa: B902 - startup failures vary by backend.
        print(f'Error: gesture recognizer node failed: {exc}')
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
