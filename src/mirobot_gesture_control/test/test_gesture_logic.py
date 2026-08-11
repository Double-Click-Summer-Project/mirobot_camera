"""Pure tests for gesture decisions; no MediaPipe or camera is required."""

from pathlib import Path

from mirobot_gesture_control.gesture_logic import (
    DEFAULT_HOLD_SECONDS,
    DEFAULT_MAX_FRAME_GAP_SECONDS,
    DEFAULT_MIN_SCORE,
    GESTURE_ACTIONS,
    GestureStabilizer,
    ModelPathError,
    resolve_model_path,
    StableGestureCommandLatch,
)

import pytest


def make_stabilizer() -> GestureStabilizer:
    """Create a stabilizer with the package defaults."""
    return GestureStabilizer(
        min_score=DEFAULT_MIN_SCORE,
        hold_seconds=DEFAULT_HOLD_SECONDS,
    )


def test_default_thresholds_and_score_boundary() -> None:
    """A score equal to the threshold starts, rather than rejects, a hold."""
    assert DEFAULT_MIN_SCORE == pytest.approx(0.7)
    assert DEFAULT_HOLD_SECONDS == pytest.approx(0.7)
    assert DEFAULT_MAX_FRAME_GAP_SECONDS == pytest.approx(0.5)

    state = make_stabilizer().update(
        hand_detected=True,
        gesture_name='Thumb_Up',
        score=DEFAULT_MIN_SCORE,
        now=10.0,
    )

    assert state.gesture_name == 'Thumb_Up'
    assert state.score == pytest.approx(DEFAULT_MIN_SCORE)
    assert state.hold_time == pytest.approx(0.0)
    assert state.supported is True
    assert state.stable is False
    assert state.status == 'holding'


def test_score_below_threshold_is_low_confidence() -> None:
    """A recognized supported gesture below the threshold cannot stabilize."""
    state = make_stabilizer().update(
        hand_detected=True,
        gesture_name='Victory',
        score=DEFAULT_MIN_SCORE - 0.01,
        now=20.0,
    )

    assert state.gesture_name == 'Victory'
    assert state.supported is True
    assert state.stable is False
    assert state.hold_time == pytest.approx(0.0)
    assert state.status == 'low_confidence'


def test_low_score_breaks_an_existing_hold_interval() -> None:
    """Confidence must remain above the threshold for the full hold time."""
    stabilizer = make_stabilizer()
    stabilizer.update(True, 'Victory', 0.9, now=20.0)
    progress = stabilizer.update(True, 'Victory', 0.9, now=20.4)
    low = stabilizer.update(True, 'Victory', 0.6, now=20.5)
    restarted = stabilizer.update(True, 'Victory', 0.9, now=20.6)

    assert progress.hold_time == pytest.approx(0.4)
    assert low.status == 'low_confidence'
    assert low.hold_time == pytest.approx(0.0)
    assert restarted.hold_time == pytest.approx(0.0)


def test_hold_time_uses_elapsed_seconds() -> None:
    """Stability is based on elapsed time and becomes true at the boundary."""
    stabilizer = make_stabilizer()

    first = stabilizer.update(
        hand_detected=True,
        gesture_name='Thumb_Up',
        score=0.95,
        now=0.0,
    )
    holding = stabilizer.update(
        hand_detected=True,
        gesture_name='Thumb_Up',
        score=0.95,
        now=0.35,
    )
    stable = stabilizer.update(
        hand_detected=True,
        gesture_name='Thumb_Up',
        score=0.95,
        now=DEFAULT_HOLD_SECONDS,
    )

    assert first.hold_time == pytest.approx(0.0)
    assert holding.hold_time == pytest.approx(0.35)
    assert holding.stable is False
    assert stable.hold_time == pytest.approx(DEFAULT_HOLD_SECONDS)
    assert stable.stable is True
    assert stable.status == 'stable'


def test_hold_boundary_is_stable_from_a_nonzero_time_origin() -> None:
    """Floating-point subtraction must not delay an exact hold boundary."""
    stabilizer = make_stabilizer()
    stabilizer.update(True, 'Thumb_Up', 0.95, now=10.0)
    stabilizer.update(True, 'Thumb_Up', 0.95, now=10.4)

    stable = stabilizer.update(True, 'Thumb_Up', 0.95, now=10.7)

    assert stable.hold_time == pytest.approx(DEFAULT_HOLD_SECONDS)
    assert stable.stable is True


def test_frame_stall_restarts_hold_timing() -> None:
    """A camera/processing stall cannot count as continuous observation."""
    stabilizer = GestureStabilizer(
        min_score=0.7,
        hold_seconds=0.7,
        max_frame_gap_seconds=0.5,
    )
    stabilizer.update(True, 'Thumb_Up', 0.9, now=1.0)
    progress = stabilizer.update(True, 'Thumb_Up', 0.9, now=1.4)

    after_stall = stabilizer.update(True, 'Thumb_Up', 0.9, now=2.0)
    resumed = stabilizer.update(True, 'Thumb_Up', 0.9, now=2.4)

    assert progress.hold_time == pytest.approx(0.4)
    assert after_stall.hold_time == pytest.approx(0.0)
    assert after_stall.stable is False
    assert resumed.hold_time == pytest.approx(0.4)
    assert resumed.stable is False


def test_no_hand_resets_candidate_and_hold_time() -> None:
    """Losing the hand clears the candidate before the next observation."""
    stabilizer = make_stabilizer()
    stabilizer.update(
        hand_detected=True,
        gesture_name='Open_Palm',
        score=0.9,
        now=1.0,
    )
    stabilizer.update(
        hand_detected=True,
        gesture_name='Open_Palm',
        score=0.9,
        now=1.5,
    )

    missing = stabilizer.update(hand_detected=False, now=1.6)
    restarted = stabilizer.update(
        hand_detected=True,
        gesture_name='Open_Palm',
        score=0.9,
        now=1.7,
    )

    assert missing.stable is False
    assert missing.hold_time == pytest.approx(0.0)
    assert missing.status == 'no_hand'
    assert restarted.gesture_name == 'Open_Palm'
    assert restarted.hold_time == pytest.approx(0.0)
    assert restarted.stable is False


def test_gesture_change_restarts_hold_time() -> None:
    """Switching gestures starts a new timer for the new candidate."""
    stabilizer = make_stabilizer()
    stabilizer.update(
        hand_detected=True,
        gesture_name='Thumb_Up',
        score=0.9,
        now=3.0,
    )
    before_switch = stabilizer.update(
        hand_detected=True,
        gesture_name='Thumb_Up',
        score=0.9,
        now=3.5,
    )
    switched = stabilizer.update(
        hand_detected=True,
        gesture_name='Thumb_Down',
        score=0.9,
        now=3.6,
    )
    after_switch = stabilizer.update(
        hand_detected=True,
        gesture_name='Thumb_Down',
        score=0.9,
        now=3.9,
    )

    assert before_switch.hold_time == pytest.approx(0.5)
    assert switched.gesture_name == 'Thumb_Down'
    assert switched.hold_time == pytest.approx(0.0)
    assert switched.stable is False
    assert after_switch.hold_time == pytest.approx(0.3)


def test_explicit_reset_clears_hold_time() -> None:
    """The public reset method also clears an in-progress candidate."""
    stabilizer = make_stabilizer()
    stabilizer.update(
        hand_detected=True,
        gesture_name='Victory',
        score=0.9,
        now=4.0,
    )
    stabilizer.update(
        hand_detected=True,
        gesture_name='Victory',
        score=0.9,
        now=4.5,
    )

    stabilizer.reset()
    restarted = stabilizer.update(
        hand_detected=True,
        gesture_name='Victory',
        score=0.9,
        now=4.6,
    )

    assert restarted.hold_time == pytest.approx(0.0)
    assert restarted.stable is False


def test_all_supported_gestures_have_the_expected_action() -> None:
    """The display-only action mapping covers exactly the four controls."""
    assert GESTURE_ACTIONS == {
        'Thumb_Up': 'PUMP_ON',
        'Thumb_Down': 'PUMP_OFF',
        'Victory': 'RETURN_TO_START',
        'Open_Palm': 'KEYBOARD_CONTROL',
    }


@pytest.mark.parametrize('gesture_name', ['Closed_Fist', 'Pointing_Up'])
def test_unsupported_gesture_is_reported_without_stabilizing(
    gesture_name: str,
) -> None:
    """Removed and unrelated MediaPipe gestures both stay harmless."""
    state = make_stabilizer().update(
        hand_detected=True,
        gesture_name=gesture_name,
        score=0.99,
        now=5.0,
    )

    assert state.gesture_name == gesture_name
    assert state.score == pytest.approx(0.99)
    assert state.supported is False
    assert state.stable is False
    assert state.hold_time == pytest.approx(0.0)
    assert state.status == 'unsupported'
    assert state.mapped_action == 'N/A'


def test_unrecognized_hand_is_unknown_and_resets_hold() -> None:
    """The MediaPipe None category is shown as Unknown and clears timing."""
    stabilizer = make_stabilizer()
    stabilizer.update(True, 'Thumb_Up', 0.9, now=6.0)
    stabilizer.update(True, 'Thumb_Up', 0.9, now=6.4)

    unknown = stabilizer.update(True, 'None', 0.8, now=6.5)
    restarted = stabilizer.update(True, 'Thumb_Up', 0.9, now=6.6)

    assert unknown.gesture_name is None
    assert unknown.status == 'unknown'
    assert unknown.hold_time == pytest.approx(0.0)
    assert restarted.hold_time == pytest.approx(0.0)


def test_missing_model_error_names_path_and_download_method(
    tmp_path: Path,
) -> None:
    """A missing model fails with an actionable diagnostic."""
    missing = tmp_path / 'models' / 'gesture_recognizer.task'

    with pytest.raises(ModelPathError) as error:
        resolve_model_path(explicit_path=missing)

    message = str(error.value)
    assert str(missing) in message
    assert 'download' in message.lower()
    assert 'gesture_recognizer.task' in message


def test_empty_model_is_rejected_with_an_actionable_diagnostic(
    tmp_path: Path,
) -> None:
    """An empty placeholder must not be accepted as a model bundle."""
    empty = tmp_path / 'gesture_recognizer.task'
    empty.touch()

    with pytest.raises(ModelPathError) as error:
        resolve_model_path(explicit_path=empty)

    message = str(error.value)
    assert str(empty) in message
    assert 'empty' in message.lower() or '0 byte' in message.lower()
    assert 'download' in message.lower()


def test_unresolvable_model_path_uses_the_same_actionable_error() -> None:
    """Invalid user expansion must not leak a raw pathlib exception."""
    invalid = '~mirobot_gesture_test_missing_user/model.task'

    with pytest.raises(ModelPathError) as error:
        resolve_model_path(explicit_path=invalid)

    message = str(error.value)
    assert invalid in message
    assert 'path error' in message.lower()
    assert 'download' in message.lower()


def test_valid_explicit_model_path_is_returned(tmp_path: Path) -> None:
    """An explicit non-empty model takes precedence over package discovery."""
    model = tmp_path / 'custom.task'
    model.write_bytes(b'valid-model-bundle')

    resolved = resolve_model_path(
        explicit_path=model,
        package_share=tmp_path / 'unused-package-share',
    )

    assert Path(resolved) == model.resolve()


def test_package_share_model_path_is_used_when_no_override(
    tmp_path: Path,
) -> None:
    """Default discovery reads the model from the installed share directory."""
    model = tmp_path / 'models' / 'gesture_recognizer.task'
    model.parent.mkdir()
    model.write_bytes(b'valid-model-bundle')

    resolved = resolve_model_path(package_share=tmp_path)

    assert Path(resolved) == model.resolve()


def test_stable_command_latch_emits_once_per_continuous_gesture() -> None:
    """A held stable gesture must not produce a command every frame."""
    stabilizer = GestureStabilizer(min_score=0.7, hold_seconds=0.0)
    latch = StableGestureCommandLatch()

    first = stabilizer.update(True, 'Thumb_Up', 0.9, now=1.0)
    held = stabilizer.update(True, 'Thumb_Up', 0.9, now=1.1)

    assert latch.update(first) == 'Thumb_Up'
    assert latch.update(held) is None
    assert latch.latched_gesture == 'Thumb_Up'


def test_stable_command_latch_rearms_after_stability_is_lost() -> None:
    """The same command may be emitted again only after a release interval."""
    stabilizer = GestureStabilizer(min_score=0.7, hold_seconds=0.0)
    latch = StableGestureCommandLatch()

    assert latch.update(
        stabilizer.update(True, 'Victory', 0.9, now=2.0)
    ) == 'Victory'
    assert latch.update(
        stabilizer.update(False, now=2.1)
    ) is None
    assert latch.update(
        stabilizer.update(True, 'Victory', 0.9, now=2.2)
    ) == 'Victory'


@pytest.mark.parametrize(
    ('gesture_name', 'score'),
    [
        ('Thumb_Up', 0.6),
        ('None', 0.9),
        ('Pointing_Up', 0.9),
    ],
)
def test_latch_rearms_after_low_unknown_or_unsupported_frame(
    gesture_name: str,
    score: float,
) -> None:
    """Every non-stable classification interval releases the command latch."""
    stabilizer = GestureStabilizer(min_score=0.7, hold_seconds=0.0)
    latch = StableGestureCommandLatch()

    assert latch.update(
        stabilizer.update(True, 'Thumb_Up', 0.9, now=3.0)
    ) == 'Thumb_Up'
    assert latch.update(
        stabilizer.update(True, gesture_name, score, now=3.1)
    ) is None
    assert latch.update(
        stabilizer.update(True, 'Thumb_Up', 0.9, now=3.2)
    ) == 'Thumb_Up'


def test_latch_emits_a_direct_switch_to_a_different_stable_gesture() -> None:
    """A different stable interval is not suppressed by the previous name."""
    stabilizer = GestureStabilizer(min_score=0.7, hold_seconds=0.0)
    latch = StableGestureCommandLatch()

    first = stabilizer.update(True, 'Thumb_Up', 0.9, now=4.0)
    switched = stabilizer.update(True, 'Victory', 0.9, now=4.1)
    held = stabilizer.update(True, 'Victory', 0.9, now=4.2)

    assert latch.update(first) == 'Thumb_Up'
    assert latch.update(switched) == 'Victory'
    assert latch.update(held) is None


@pytest.mark.parametrize('gap', [0.0, -0.1, float('inf')])
def test_max_frame_gap_must_be_positive_and_finite(gap: float) -> None:
    with pytest.raises(ValueError, match='max_frame_gap_seconds'):
        GestureStabilizer(max_frame_gap_seconds=gap)
