"""Static safety-contract tests for the full-system launch file."""

from __future__ import annotations

import ast
from pathlib import Path


def _parse(path: Path) -> ast.Module:
    return ast.parse(path.read_text(encoding='utf-8'))


def _call_name(call: ast.Call) -> str | None:
    if isinstance(call.func, ast.Name):
        return call.func.id
    return None


def _keyword(call: ast.Call, name: str) -> ast.expr:
    for keyword in call.keywords:
        if keyword.arg == name:
            return keyword.value
    raise AssertionError(f'{_call_name(call)} has no {name!r} keyword')


def _constant_string(node: ast.expr) -> str | None:
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    return None


def _launch_argument(tree: ast.Module, name: str) -> ast.Call:
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        if _call_name(node) != 'DeclareLaunchArgument' or not node.args:
            continue
        if _constant_string(node.args[0]) == name:
            return node
    raise AssertionError(f'launch argument {name!r} was not declared')


def _node_action(
    tree: ast.Module,
    *,
    package: str,
    executable: str,
) -> ast.Call:
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call) or _call_name(node) != 'Node':
            continue
        package_name = _constant_string(_keyword(node, 'package'))
        executable_name = _constant_string(_keyword(node, 'executable'))
        if package_name == package and executable_name == executable:
            return node
    raise AssertionError(f'Node({package=}, {executable=}) was not found')


def _parameter_override(node: ast.Call, name: str) -> ast.expr:
    parameters = _keyword(node, 'parameters')
    assert isinstance(parameters, (ast.List, ast.Tuple))
    for entry in parameters.elts:
        if not isinstance(entry, ast.Dict):
            continue
        for key, value in zip(entry.keys, entry.values):
            if key is not None and _constant_string(key) == name:
                return value
    raise AssertionError(f'Node has no {name!r} parameter override')


def _assert_launch_argument_default(
    tree: ast.Module,
    name: str,
    expected: str,
) -> None:
    declaration = _launch_argument(tree, name)
    default = _keyword(declaration, 'default_value')
    assert _constant_string(default) == expected


def test_gesture_system_auto_homes_then_enables_motion() -> None:
    """Full-system startup arms motion only through auto-home completion."""
    package_dir = Path(__file__).resolve().parents[1]
    launch_path = package_dir / 'launch' / 'gesture_system.launch.py'
    tree = _parse(launch_path)

    _assert_launch_argument_default(tree, 'auto_home', 'true')

    driver = _node_action(
        tree,
        package='mirobot_driver',
        executable='driver',
    )
    auto_home = _parameter_override(driver, 'auto_home')
    assert isinstance(auto_home, ast.Call)
    assert _call_name(auto_home) == 'ParameterValue'
    assert len(auto_home.args) == 1
    assert isinstance(auto_home.args[0], ast.Name)
    assert auto_home.args[0].id == 'auto_home'
    value_type = _keyword(auto_home, 'value_type')
    assert isinstance(value_type, ast.Name)
    assert value_type.id == 'bool'

    enable_after_home = _parameter_override(
        driver,
        'enable_motion_after_auto_home',
    )
    assert isinstance(enable_after_home, ast.Constant)
    assert enable_after_home.value is True


def test_standalone_driver_launch_keeps_automatic_actions_disabled() -> None:
    """The generic driver launch retains its explicit safe defaults."""
    src_dir = Path(__file__).resolve().parents[2]
    launch_path = src_dir / 'mirobot_driver' / 'launch' / 'mirobot.launch.py'
    tree = _parse(launch_path)

    _assert_launch_argument_default(
        tree,
        'auto_home',
        'false',
    )
    _assert_launch_argument_default(
        tree,
        'enable_motion_after_auto_home',
        'false',
    )
