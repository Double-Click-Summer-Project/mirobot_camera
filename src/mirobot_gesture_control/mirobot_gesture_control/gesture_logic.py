"""ROS-independent gesture classification and stabilization helpers.

This module deliberately depends only on the Python standard library so the
decision logic can be tested without ROS, MediaPipe, OpenCV, or a webcam.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import shlex
import time
from typing import Mapping, Optional, Union


DEFAULT_MIN_SCORE = 0.7
DEFAULT_HOLD_SECONDS = 0.7
DEFAULT_MAX_FRAME_GAP_SECONDS = 0.5
MODEL_FILENAME = 'gesture_recognizer.task'
MODEL_DOWNLOAD_URL = (
    'https://storage.googleapis.com/mediapipe-models/gesture_recognizer/'
    'gesture_recognizer/float16/latest/gesture_recognizer.task'
)

GESTURE_ACTIONS: Mapping[str, str] = {
    'Thumb_Up': 'PUMP_ON',
    'Thumb_Down': 'PUMP_OFF',
    'Closed_Fist': 'MOVE_TO_PICK',
    'Victory': 'RETURN_TO_START',
    'Open_Palm': 'READY',
}

STATUS_NO_HAND = 'no_hand'
STATUS_UNKNOWN = 'unknown'
STATUS_LOW_CONFIDENCE = 'low_confidence'
STATUS_HOLDING = 'holding'
STATUS_STABLE = 'stable'
STATUS_UNSUPPORTED = 'unsupported'

_UNKNOWN_GESTURE_NAMES = frozenset(('', 'None', 'Unknown'))
PathLike = Union[str, Path]


class ModelPathError(FileNotFoundError):
    """Raised when a usable MediaPipe task model cannot be found."""


@dataclass(frozen=True)
class GestureState:
    """The current frame result plus its independent stabilization state."""

    hand_detected: bool
    gesture_name: Optional[str]
    score: Optional[float]
    hold_time: float
    stable: bool
    supported: bool
    status: str
    mapped_action: str


def get_mapped_action(gesture_name: Optional[str]) -> str:
    """Return the display-only action for a supported gesture."""
    return GESTURE_ACTIONS.get(gesture_name or '', 'N/A')


def _model_error(
    path: Path,
    reason: Optional[BaseException] = None,
) -> ModelPathError:
    reason_text = f'Path error: {reason}\n' if reason is not None else ''
    quoted_parent = shlex.quote(str(path.parent))
    quoted_path = shlex.quote(str(path))
    return ModelPathError(
        'MediaPipe Gesture Recognizer model was not found or is empty at: '
        f'{path}\n'
        f'{reason_text}'
        'Download the official model with:\n'
        f'  mkdir -p {quoted_parent}\n'
        f'  curl -L {MODEL_DOWNLOAD_URL} -o {quoted_path}\n'
        'Then rebuild/source the ROS2 workspace, or pass its location with '
        '--model-path /path/to/gesture_recognizer.task.'
    )


def _default_package_share() -> Path:
    """Find the installed share directory, with a source-tree dev fallback."""
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory('mirobot_gesture_control'))
    except (ImportError, LookupError):
        # In a source checkout the Python package is one directory below the
        # ROS package root. This fallback keeps diagnostics and local tests
        # useful before colcon has installed the package.
        return Path(__file__).resolve().parent.parent


def resolve_model_path(
    explicit_path: Optional[PathLike] = None,
    package_share: Optional[PathLike] = None,
) -> Path:
    """Resolve and validate the model path without creating placeholder files.

    Args:
        explicit_path: User-provided task model path, if any.
        package_share: Injectable package share directory used by tests.

    Returns:
        The absolute path of a non-empty model file.

    Raises:
        ModelPathError: If the resolved path is missing, not a file, or empty.
    """
    if explicit_path is not None:
        candidate = Path(explicit_path)
    else:
        share = (
            Path(package_share)
            if package_share is not None
            else _default_package_share()
        )
        candidate = share / 'models' / MODEL_FILENAME

    try:
        path = candidate.expanduser().resolve()
    except (OSError, RuntimeError, ValueError) as exc:
        raise _model_error(candidate, exc) from exc

    try:
        is_usable = path.is_file() and path.stat().st_size > 0
    except OSError:
        is_usable = False

    if not is_usable:
        raise _model_error(path)
    return path


class GestureStabilizer:
    """Stabilize supported gestures using confidence and elapsed time."""

    def __init__(
        self,
        min_score: float = DEFAULT_MIN_SCORE,
        hold_seconds: float = DEFAULT_HOLD_SECONDS,
        max_frame_gap_seconds: float = DEFAULT_MAX_FRAME_GAP_SECONDS,
    ) -> None:
        """Configure the confidence threshold and required hold duration."""
        if not math.isfinite(min_score) or not 0.0 <= min_score <= 1.0:
            raise ValueError(
                'min_score must be a finite value between 0 and 1'
            )
        if not math.isfinite(hold_seconds) or hold_seconds < 0.0:
            raise ValueError(
                'hold_seconds must be a finite non-negative value'
            )
        if (
            not math.isfinite(max_frame_gap_seconds)
            or max_frame_gap_seconds <= 0.0
        ):
            raise ValueError(
                'max_frame_gap_seconds must be a positive finite value'
            )

        self.min_score = float(min_score)
        self.hold_seconds = float(hold_seconds)
        self.max_frame_gap_seconds = float(max_frame_gap_seconds)
        self._candidate_gesture: Optional[str] = None
        self._candidate_since: Optional[float] = None
        self._last_update_time: Optional[float] = None

    @property
    def candidate_gesture(self) -> Optional[str]:
        """Return the gesture currently accumulating hold time."""
        return self._candidate_gesture

    def reset(self) -> None:
        """Forget the current candidate and all accumulated hold time."""
        self._reset_candidate()
        self._last_update_time = None

    def _reset_candidate(self) -> None:
        """Clear hold state while retaining the current frame timestamp."""
        self._candidate_gesture = None
        self._candidate_since = None

    def _state(
        self,
        *,
        hand_detected: bool,
        gesture_name: Optional[str],
        score: Optional[float],
        hold_time: float,
        stable: bool,
        supported: bool,
        status: str,
    ) -> GestureState:
        return GestureState(
            hand_detected=hand_detected,
            gesture_name=gesture_name,
            score=score,
            hold_time=hold_time,
            stable=stable,
            supported=supported,
            status=status,
            mapped_action=get_mapped_action(gesture_name),
        )

    def update(
        self,
        hand_detected: bool,
        gesture_name: Optional[str] = None,
        score: Optional[float] = None,
        now: Optional[float] = None,
    ) -> GestureState:
        """Update state for one frame.

        Hold time accumulates only while the same supported gesture meets the
        score threshold continuously. A missing hand, unknown or unsupported
        result, low score, or gesture change resets that timing interval.
        """
        current_time = time.monotonic() if now is None else float(now)
        if not math.isfinite(current_time):
            raise ValueError('now must be a finite monotonic timestamp')

        frame_gap_broken = (
            self._last_update_time is not None
            and (
                current_time < self._last_update_time
                or current_time - self._last_update_time
                > self.max_frame_gap_seconds
            )
        )
        self._last_update_time = current_time
        if frame_gap_broken:
            self._reset_candidate()

        if not hand_detected:
            self._reset_candidate()
            return self._state(
                hand_detected=False,
                gesture_name=None,
                score=None,
                hold_time=0.0,
                stable=False,
                supported=False,
                status=STATUS_NO_HAND,
            )

        normalized_name = gesture_name.strip() if gesture_name else None
        normalized_score = float(score) if score is not None else None
        if (
            normalized_score is not None
            and not math.isfinite(normalized_score)
        ):
            normalized_score = None

        if (
            normalized_name is None
            or normalized_name in _UNKNOWN_GESTURE_NAMES
        ):
            self._reset_candidate()
            return self._state(
                hand_detected=True,
                gesture_name=None,
                score=normalized_score,
                hold_time=0.0,
                stable=False,
                supported=False,
                status=STATUS_UNKNOWN,
            )

        if normalized_name not in GESTURE_ACTIONS:
            self._reset_candidate()
            return self._state(
                hand_detected=True,
                gesture_name=normalized_name,
                score=normalized_score,
                hold_time=0.0,
                stable=False,
                supported=False,
                status=STATUS_UNSUPPORTED,
            )

        if normalized_score is None or normalized_score < self.min_score:
            self._reset_candidate()
            return self._state(
                hand_detected=True,
                gesture_name=normalized_name,
                score=normalized_score,
                hold_time=0.0,
                stable=False,
                supported=True,
                status=STATUS_LOW_CONFIDENCE,
            )

        if self._candidate_gesture != normalized_name:
            self._candidate_gesture = normalized_name
            self._candidate_since = current_time

        candidate_since = (
            current_time
            if self._candidate_since is None
            else self._candidate_since
        )
        hold_time = max(0.0, current_time - candidate_since)
        stable = current_time >= candidate_since + self.hold_seconds
        return self._state(
            hand_detected=True,
            gesture_name=normalized_name,
            score=normalized_score,
            hold_time=hold_time,
            stable=stable,
            supported=True,
            status=STATUS_STABLE if stable else STATUS_HOLDING,
        )


class StableGestureCommandLatch:
    """Emit one command for each continuous stable-gesture interval.

    ``GestureStabilizer`` reports ``stable=True`` on every frame after the
    hold threshold is reached.  A command publisher must not therefore
    publish on every frame.  This latch emits the supported gesture name on
    the first stable frame, then waits until stability is lost before it can
    emit again.
    """

    def __init__(self) -> None:
        """Create an initially unlatched command gate."""
        self._latched_gesture: Optional[str] = None

    @property
    def latched_gesture(self) -> Optional[str]:
        """Return the gesture suppressed until the interval ends."""
        return self._latched_gesture

    def reset(self) -> None:
        """Allow the next stable supported gesture to be emitted."""
        self._latched_gesture = None

    def update(self, state: GestureState) -> Optional[str]:
        """Return a newly stable gesture name, or ``None`` otherwise."""
        if (
            not state.stable
            or not state.supported
            or state.gesture_name is None
        ):
            self.reset()
            return None

        if state.gesture_name == self._latched_gesture:
            return None

        self._latched_gesture = state.gesture_name
        return state.gesture_name
