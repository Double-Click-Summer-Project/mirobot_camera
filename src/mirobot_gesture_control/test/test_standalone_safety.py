"""Static guardrails for the camera-only MediaPipe test entry point."""

import ast
from pathlib import Path


FORBIDDEN_IMPORT_ROOTS = {
    'geometry_msgs',
    'mirobot_driver',
    'rclpy',
    'sensor_msgs',
    'serial',
    'std_msgs',
    'std_srvs',
}


def _import_roots(source_path: Path) -> set[str]:
    tree = ast.parse(source_path.read_text(encoding='utf-8'))
    roots = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            roots.update(alias.name.split('.')[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            roots.add(node.module.split('.')[0])
    return roots


def test_mediapipe_standalone_has_no_ros_serial_or_driver_imports() -> None:
    """The standalone executable cannot accidentally acquire robot access."""
    package_dir = Path(__file__).resolve().parents[1]
    source = (
        package_dir
        / 'mirobot_gesture_control'
        / 'mediapipe_gesture_test.py'
    )

    assert _import_roots(source).isdisjoint(FORBIDDEN_IMPORT_ROOTS)
