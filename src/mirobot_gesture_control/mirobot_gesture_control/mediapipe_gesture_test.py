"""Standalone MediaPipe Gesture Recognizer webcam test.

This executable is intentionally not a ROS2 node.  It imports no robot,
serial, ROS message, or publisher code and the mapped actions shown in the
window are labels only.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import time
from typing import Any, Optional, Sequence

from .gesture_logic import (
    DEFAULT_HOLD_SECONDS,
    DEFAULT_MAX_FRAME_GAP_SECONDS,
    DEFAULT_MIN_SCORE,
    GestureStabilizer,
    get_mapped_action,
    ModelPathError,
    resolve_model_path,
)


WINDOW_TITLE = 'MediaPipe Gesture Test - q/ESC to quit'

# MediaPipe's 21 hand landmark indices.  Keeping the connections here avoids
# depending on the legacy ``mediapipe.solutions`` drawing API.
HAND_CONNECTIONS = (
    (0, 1),
    (1, 2),
    (2, 3),
    (3, 4),
    (0, 5),
    (5, 6),
    (6, 7),
    (7, 8),
    (5, 9),
    (9, 10),
    (10, 11),
    (11, 12),
    (9, 13),
    (13, 14),
    (14, 15),
    (15, 16),
    (13, 17),
    (0, 17),
    (17, 18),
    (18, 19),
    (19, 20),
)

WHITE = (255, 255, 255)
GREEN = (80, 220, 80)
YELLOW = (0, 220, 255)
RED = (60, 60, 255)
BLACK = (0, 0, 0)


class RuntimeDependencyError(RuntimeError):
    """Raised when OpenCV or the MediaPipe Tasks API cannot be imported."""


@dataclass(frozen=True)
class RecognitionObservation:
    """The raw result for the current frame, before stabilization."""

    hand_detected: bool
    gesture_name: Optional[str]
    score: Optional[float]
    landmarks: Any = None


@dataclass(frozen=True)
class OverlayLine:
    """One line of information and its OpenCV BGR display color."""

    text: str
    color: tuple[int, int, int]


def _positive_int(value: str) -> int:
    parsed = int(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError('value must be greater than zero')
    return parsed


def _camera_index(value: str) -> int:
    parsed = int(value)
    if parsed < 0:
        raise argparse.ArgumentTypeError(
            'camera index must be zero or greater'
        )
    return parsed


def _score(value: str) -> float:
    parsed = float(value)
    if not math.isfinite(parsed) or not 0.0 <= parsed <= 1.0:
        raise argparse.ArgumentTypeError(
            'minimum score must be a finite value between 0 and 1'
        )
    return parsed


def _non_negative_seconds(value: str) -> float:
    parsed = float(value)
    if not math.isfinite(parsed) or parsed < 0.0:
        raise argparse.ArgumentTypeError(
            'hold seconds must be a finite non-negative value'
        )
    return parsed


def _positive_seconds(value: str) -> float:
    parsed = float(value)
    if not math.isfinite(parsed) or parsed <= 0.0:
        raise argparse.ArgumentTypeError(
            'seconds must be a positive finite value'
        )
    return parsed


def build_parser() -> argparse.ArgumentParser:
    """Create the command-line parser without importing camera libraries."""
    parser = argparse.ArgumentParser(
        description=(
            'Test a webcam with MediaPipe Gesture Recognizer without starting '
            'ROS2, connecting a Mirobot, or sending robot commands.'
        ),
        epilog=(
            'Mapped Action is a display-only label; this program never '
            'publishes a topic or controls a robot.'
        ),
    )
    parser.add_argument('--camera-index', type=_camera_index, default=0)
    parser.add_argument(
        '--model-path',
        default=None,
        help=(
            'Gesture Recognizer .task file. By default, use the model '
            'installed under share/mirobot_gesture_control/models.'
        ),
    )
    parser.add_argument('--min-score', type=_score, default=DEFAULT_MIN_SCORE)
    parser.add_argument(
        '--hold-seconds',
        type=_non_negative_seconds,
        default=DEFAULT_HOLD_SECONDS,
    )
    parser.add_argument(
        '--max-frame-gap-seconds',
        type=_positive_seconds,
        default=DEFAULT_MAX_FRAME_GAP_SECONDS,
        help=(
            'Reset an in-progress hold when frames are separated by more '
            'than this many real seconds.'
        ),
    )
    parser.add_argument('--width', type=_positive_int, default=640)
    parser.add_argument('--height', type=_positive_int, default=480)
    return parser


def _safe_destroy_windows(cv2: Any) -> None:
    """Attempt GUI cleanup without replacing the program's exit status."""
    try:
        cv2.destroyAllWindows()
    except Exception:  # noqa: B902 - cleanup must remain best effort.
        pass


def _load_runtime_dependencies() -> tuple[Any, Any, Any, Any]:
    """Import optional runtime dependencies only when the program is run."""
    try:
        import cv2
    except Exception as exc:  # noqa: B902 - import backends vary by platform.
        raise RuntimeDependencyError(
            "OpenCV is required. Install python3-opencv (or the project's "
            f'requirements) before running this test. Details: {exc}'
        ) from exc

    try:
        import mediapipe as mp
        from mediapipe.tasks import python as mp_python
        from mediapipe.tasks.python import vision
    except KeyboardInterrupt:
        _safe_destroy_windows(cv2)
        raise
    except Exception as exc:  # noqa: B902 - ABI/import failures vary.
        _safe_destroy_windows(cv2)
        raise RuntimeDependencyError(
            "MediaPipe with the Tasks API is required. Install the project's "
            f'requirements (including mediapipe). Details: {exc}'
        ) from exc

    return cv2, mp, mp_python, vision


def _create_recognizer(
    mp_python: Any,
    vision: Any,
    model_path: Path,
) -> Any:
    """Create a one-hand recognizer in the required VIDEO running mode."""
    base_options = mp_python.BaseOptions(model_asset_path=str(model_path))
    options = vision.GestureRecognizerOptions(
        base_options=base_options,
        running_mode=vision.RunningMode.VIDEO,
        num_hands=1,
    )
    return vision.GestureRecognizer.create_from_options(options)


def _video_timestamp_ms(now: float, previous_ms: Optional[int]) -> int:
    """Convert a monotonic time to a strictly increasing VIDEO timestamp."""
    if not math.isfinite(now):
        raise ValueError('the monotonic timestamp must be finite')
    timestamp_ms = int(now * 1000.0)
    if previous_ms is not None:
        timestamp_ms = max(timestamp_ms, previous_ms + 1)
    return timestamp_ms


def _extract_observation(result: Any) -> RecognitionObservation:
    """Extract the first hand and top category from a MediaPipe result."""
    hands = getattr(result, 'hand_landmarks', None) or []
    if not hands:
        return RecognitionObservation(False, None, None, None)

    gesture_name: Optional[str] = None
    score: Optional[float] = None
    gestures = getattr(result, 'gestures', None) or []
    if gestures and gestures[0]:
        category = gestures[0][0]
        raw_name = getattr(category, 'category_name', None)
        if raw_name is not None:
            gesture_name = str(raw_name)
        raw_score = getattr(category, 'score', None)
        if raw_score is not None:
            try:
                parsed_score = float(raw_score)
            except (TypeError, ValueError):
                parsed_score = math.nan
            if math.isfinite(parsed_score):
                score = parsed_score

    return RecognitionObservation(True, gesture_name, score, hands[0])


def _state_color(state: Any) -> tuple[int, int, int]:
    """Choose the required semantic color without relying on status strings."""
    if state.gesture_name is not None and not state.supported:
        return RED
    if state.stable:
        return GREEN
    return YELLOW


def _build_overlay_lines(
    state: Any,
    *,
    min_score: float,
    fps: float,
) -> list[OverlayLine]:
    """Build all user-facing fields from current and stabilized state."""
    state_color = _state_color(state)
    if not state.hand_detected:
        gesture_text = 'Gesture: --'
        status_text = 'No hand detected'
    elif state.gesture_name is None:
        gesture_text = 'Gesture: Unknown'
        status_text = None
    else:
        gesture_text = f'Gesture: {state.gesture_name}'
        if not state.supported:
            status_text = f'Unsupported: {state.gesture_name}'
        elif state.score is None or state.score < min_score:
            status_text = 'Low confidence'
        elif state.stable:
            status_text = None
        else:
            status_text = 'Hold gesture...'

    score_text = '--' if state.score is None else f'{state.score:.2f}'
    action = get_mapped_action(state.gesture_name)
    stable_text = 'YES' if state.stable else 'NO'
    lines = [
        OverlayLine(gesture_text, state_color),
        OverlayLine(f'Score: {score_text}', WHITE),
        OverlayLine(f'Hold Time: {state.hold_time:.2f} s', WHITE),
        OverlayLine(
            f'Stable: {stable_text}',
            GREEN if state.stable else state_color,
        ),
        OverlayLine(f'Mapped Action: {action}', WHITE),
    ]
    if status_text is not None:
        lines.append(OverlayLine(status_text, state_color))
    lines.append(OverlayLine(f'FPS: {fps:.1f}', WHITE))
    return lines


def _normalized_pixel(
    landmark: Any,
    width: int,
    height: int,
) -> Optional[tuple[int, int]]:
    """Convert and clamp a normalized landmark so off-screen hands are safe."""
    try:
        x = float(landmark.x)
        y = float(landmark.y)
    except (AttributeError, TypeError, ValueError):
        return None
    if not math.isfinite(x) or not math.isfinite(y):
        return None

    x = min(1.0, max(0.0, x))
    y = min(1.0, max(0.0, y))
    return (
        int(round(x * max(0, width - 1))),
        int(round(y * max(0, height - 1))),
    )


def _draw_hand(
    cv2: Any,
    frame: Any,
    landmarks: Any,
    color: tuple[int, int, int],
) -> None:
    """Draw 21 landmarks, their connections, and a clipped hand box."""
    if not landmarks:
        return
    height, width = frame.shape[:2]
    if width <= 0 or height <= 0:
        return

    points = [
        _normalized_pixel(landmark, width, height) for landmark in landmarks
    ]
    valid_points = [point for point in points if point is not None]
    if not valid_points:
        return

    padding = max(8, int(round(min(width, height) * 0.02)))
    left = max(0, min(point[0] for point in valid_points) - padding)
    top = max(0, min(point[1] for point in valid_points) - padding)
    right = min(width - 1, max(point[0] for point in valid_points) + padding)
    bottom = min(height - 1, max(point[1] for point in valid_points) + padding)
    cv2.rectangle(frame, (left, top), (right, bottom), color, 2)

    for first_index, second_index in HAND_CONNECTIONS:
        if first_index >= len(points) or second_index >= len(points):
            continue
        first = points[first_index]
        second = points[second_index]
        if first is not None and second is not None:
            cv2.line(frame, first, second, color, 2, cv2.LINE_AA)

    for point in valid_points:
        cv2.circle(frame, point, 5, BLACK, -1, cv2.LINE_AA)
        cv2.circle(frame, point, 3, color, -1, cv2.LINE_AA)


def _draw_information_panel(
    cv2: Any,
    frame: Any,
    lines: Sequence[OverlayLine],
) -> None:
    """Draw a dark translucent panel that remains legible on any scene."""
    if not lines:
        return
    height, width = frame.shape[:2]
    if width <= 0 or height <= 0:
        return

    margin = 10
    font = cv2.FONT_HERSHEY_SIMPLEX
    # Fit all lines vertically on unusually small capture frames while keeping
    # normal webcam text comfortably readable.
    vertical_scale = (height - 2 * margin) / max(1.0, len(lines) * 34.0)
    font_scale = min(0.68, max(0.35, vertical_scale * 0.68))
    thickness = 2 if font_scale >= 0.55 else 1
    line_height = max(18, int(round(31 * font_scale / 0.68)))

    text_width = max(
        cv2.getTextSize(line.text, font, font_scale, thickness)[0][0]
        for line in lines
    )
    panel_right = min(width - 1, margin + text_width + 24)
    panel_bottom = min(
        height - 1,
        margin + 14 + line_height * len(lines),
    )

    overlay = frame.copy()
    cv2.rectangle(
        overlay,
        (margin, margin),
        (panel_right, panel_bottom),
        BLACK,
        -1,
    )
    cv2.addWeighted(overlay, 0.62, frame, 0.38, 0.0, frame)

    baseline_y = margin + line_height
    for index, line in enumerate(lines):
        y = baseline_y + index * line_height
        if y > panel_bottom - 3:
            break
        cv2.putText(
            frame,
            line.text,
            (margin + 12, y),
            font,
            font_scale,
            line.color,
            thickness,
            cv2.LINE_AA,
        )


def _update_fps(
    now: float,
    previous_time: Optional[float],
    previous_fps: float,
) -> float:
    """Return a lightly smoothed frame rate without using frame counts."""
    if previous_time is None or now <= previous_time:
        return previous_fps
    instantaneous = 1.0 / (now - previous_time)
    if previous_fps <= 0.0:
        return instantaneous
    return previous_fps * 0.8 + instantaneous * 0.2


def _run_camera_loop(
    *,
    cv2: Any,
    mp: Any,
    recognizer: Any,
    capture: Any,
    stabilizer: GestureStabilizer,
    camera_index: int,
    min_score: float,
    model_path: Path,
) -> int:
    """Read, recognize, annotate, and display frames until asked to stop."""
    last_video_timestamp: Optional[int] = None
    previous_frame_time: Optional[float] = None
    fps = 0.0

    while True:
        try:
            ok, frame = capture.read()
        except Exception as exc:  # noqa: B902 - camera backends vary.
            print(
                'Error: failed to read a frame from camera index '
                f'{camera_index}. Details: {exc}'
            )
            return 1
        if not ok or frame is None:
            print(
                'Error: failed to read a frame from camera index '
                f'{camera_index}. The camera may have disconnected or become '
                'busy; stopping instead of retrying indefinitely.'
            )
            return 1

        now = time.monotonic()
        fps = _update_fps(now, previous_frame_time, fps)
        previous_frame_time = now
        timestamp_ms = _video_timestamp_ms(now, last_video_timestamp)
        last_video_timestamp = timestamp_ms

        try:
            # Recognition runs on the same mirrored pixels that are displayed,
            # so landmark coordinates need no horizontal remapping.
            frame = cv2.flip(frame, 1)
            rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(
                image_format=mp.ImageFormat.SRGB,
                data=rgb_frame,
            )
            result = recognizer.recognize_for_video(mp_image, timestamp_ms)
        except Exception as exc:  # noqa: B902 - backend errors vary by build.
            print(
                'Error: frame processing or MediaPipe recognition failed '
                'using model '
                f"'{model_path}': {exc}"
            )
            return 1

        observation = _extract_observation(result)
        state = stabilizer.update(
            hand_detected=observation.hand_detected,
            gesture_name=observation.gesture_name,
            score=observation.score,
            now=now,
        )
        color = _state_color(state)
        _draw_hand(cv2, frame, observation.landmarks, color)
        _draw_information_panel(
            cv2,
            frame,
            _build_overlay_lines(state, min_score=min_score, fps=fps),
        )

        try:
            cv2.imshow(WINDOW_TITLE, frame)
            key = cv2.waitKey(1) & 0xFF
        except Exception as exc:  # noqa: B902 - GUI backend errors vary.
            print(
                'Error: OpenCV could not display the webcam window. Check '
                f'that a graphical desktop is available. Details: {exc}'
            )
            return 1
        if key in (ord('q'), 27):
            return 0


def _main(argv: Optional[Sequence[str]] = None) -> int:
    """Run the implementation while guaranteeing acquired-resource cleanup."""
    args = build_parser().parse_args(argv)
    try:
        model_path = resolve_model_path(args.model_path)
    except ModelPathError as exc:
        print(f'Error: {exc}')
        return 2

    try:
        cv2, mp, mp_python, vision = _load_runtime_dependencies()
    except RuntimeDependencyError as exc:
        print(f'Error: {exc}')
        return 2

    capture = None
    recognizer = None
    try:
        try:
            recognizer = _create_recognizer(
                mp_python,
                vision,
                model_path,
            )
        except Exception as exc:  # noqa: B902 - MediaPipe backend errors vary.
            print(
                'Error: failed to load MediaPipe Gesture Recognizer model at '
                f"'{model_path}'. Verify that it is a valid, complete .task "
                f'model. Details: {exc}'
            )
            return 2

        try:
            capture = cv2.VideoCapture(args.camera_index)
            camera_opened = capture.isOpened()
        except Exception as exc:  # noqa: B902 - camera backends vary.
            print(
                f'Error: could not open camera index {args.camera_index}. '
                f'Details: {exc}'
            )
            return 1
        if not camera_opened:
            print(
                f'Error: could not open camera index {args.camera_index}. '
                'Check the USB connection and camera permissions, close other '
                'applications using the webcam, or try --camera-index 0/1.'
            )
            return 1

        try:
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        except Exception as exc:  # noqa: B902 - camera backends vary.
            print(
                'Warning: could not request camera resolution '
                f'{args.width}x{args.height}; using the native size. '
                f'Details: {exc}'
            )
        stabilizer = GestureStabilizer(
            min_score=args.min_score,
            hold_seconds=args.hold_seconds,
            max_frame_gap_seconds=args.max_frame_gap_seconds,
        )
        return _run_camera_loop(
            cv2=cv2,
            mp=mp,
            recognizer=recognizer,
            capture=capture,
            stabilizer=stabilizer,
            camera_index=args.camera_index,
            min_score=args.min_score,
            model_path=model_path,
        )
    finally:
        if capture is not None:
            try:
                capture.release()
            except Exception as exc:  # noqa: B902 - preserve cleanup chain.
                print(f'Warning: VideoCapture.release() failed: {exc}')
        if recognizer is not None:
            try:
                recognizer.close()
            except Exception:  # noqa: B902 - cleanup cannot hide exit status.
                pass
        # This call is intentionally unconditional after OpenCV loads, even if
        # model or camera startup fails after that point.
        _safe_destroy_windows(cv2)


def main(argv: Optional[Sequence[str]] = None) -> int:
    """Run the safe test and handle Ctrl+C at every startup stage."""
    try:
        return _main(argv)
    except KeyboardInterrupt:
        print('Interrupted; closing the MediaPipe gesture test.')
        return 0


if __name__ == '__main__':
    raise SystemExit(main())
