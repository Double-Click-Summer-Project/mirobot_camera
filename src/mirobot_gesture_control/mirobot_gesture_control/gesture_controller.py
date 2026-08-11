"""ROS 2 controller that routes deliberate gesture events to Mirobot APIs."""

from __future__ import annotations

from typing import Optional

from geometry_msgs.msg import Point

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from std_msgs.msg import Bool, String

from std_srvs.srv import SetBool

from .control_logic import (
    ACTION_READY,
    ActionDecision,
    DEFAULT_READY_TIMEOUT_S,
    GestureActionPlanner,
)


def _reliable_volatile_qos(depth: int = 10) -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


def _reliable_latched_qos() -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


class GestureController(Node):
    """Consume stable gesture events without owning the serial connection."""

    def __init__(self) -> None:
        """Create safe command subscriptions and downstream ROS interfaces."""
        super().__init__('gesture_controller')

        self.declare_parameter('gesture_topic', '/gesture_cmd')
        self.declare_parameter('xyz_topic', '/mirobot/xyz_command')
        self.declare_parameter('pump_service', '/mirobot/set_pump')
        self.declare_parameter('busy_topic', '/mirobot/is_busy')
        self.declare_parameter(
            'motion_enabled_topic',
            '/mirobot/motion_enabled',
        )
        self.declare_parameter('connected_topic', '/mirobot/connected')
        self.declare_parameter('driver_dry_run_topic', '/mirobot/dry_run')
        self.declare_parameter('dry_run', True)
        self.declare_parameter('driver_dry_run', False)
        self.declare_parameter('hardware_enabled', False)
        self.declare_parameter(
            'ready_timeout_s',
            DEFAULT_READY_TIMEOUT_S,
        )
        self.declare_parameter(
            'pick_position_m',
            [0.2, 0.0, 0.15],
        )
        self.declare_parameter(
            'start_position_m',
            [0.2, 0.0, 0.22],
        )
        self.declare_parameter('pick_position_configured', False)
        self.declare_parameter('start_position_configured', False)

        gesture_topic = str(self.get_parameter('gesture_topic').value)
        xyz_topic = str(self.get_parameter('xyz_topic').value)
        pump_service = str(self.get_parameter('pump_service').value)
        busy_topic = str(self.get_parameter('busy_topic').value)
        motion_enabled_topic = str(
            self.get_parameter('motion_enabled_topic').value
        )
        connected_topic = str(
            self.get_parameter('connected_topic').value
        )
        driver_dry_run_topic = str(
            self.get_parameter('driver_dry_run_topic').value
        )

        self._planner = GestureActionPlanner(
            controller_dry_run=bool(
                self.get_parameter('dry_run').value
            ),
            driver_dry_run=bool(
                self.get_parameter('driver_dry_run').value
            ),
            hardware_enabled=bool(
                self.get_parameter('hardware_enabled').value
            ),
            pick_position_m=list(
                self.get_parameter('pick_position_m').value
            ),
            start_position_m=list(
                self.get_parameter('start_position_m').value
            ),
            pick_position_configured=bool(
                self.get_parameter('pick_position_configured').value
            ),
            start_position_configured=bool(
                self.get_parameter('start_position_configured').value
            ),
            ready_timeout_s=float(
                self.get_parameter('ready_timeout_s').value
            ),
        )

        command_qos = _reliable_volatile_qos(depth=1)
        state_qos = _reliable_volatile_qos()
        self._xyz_publisher = self.create_publisher(
            Point,
            xyz_topic,
            command_qos,
        )
        self._pump_client = self.create_client(SetBool, pump_service)
        self._pump_futures: dict[
            int,
            tuple[object, str, bool],
        ] = {}
        self.create_subscription(
            String,
            gesture_topic,
            self._on_gesture,
            command_qos,
        )
        self.create_subscription(
            Bool,
            busy_topic,
            self._on_busy,
            state_qos,
        )
        self.create_subscription(
            Bool,
            motion_enabled_topic,
            self._on_motion_enabled,
            state_qos,
        )
        self.create_subscription(
            Bool,
            connected_topic,
            self._on_connected,
            state_qos,
        )
        self.create_subscription(
            Bool,
            driver_dry_run_topic,
            self._on_driver_dry_run,
            _reliable_latched_qos(),
        )

        if self._planner.controller_dry_run:
            self.get_logger().warning(
                'Controller dry-run is active: no pump service or XYZ topic '
                'command will be sent'
            )
        elif self._planner.driver_dry_run:
            self.get_logger().warning(
                'Commands are enabled only toward a declared dry-run driver; '
                'verify that the bundled driver also has dry_run=true'
            )
        elif self._planner.hardware_enabled:
            self.get_logger().warning(
                'REAL HARDWARE gesture actions are enabled; homing and motion '
                'enable still remain explicit operator steps'
            )
        else:
            self.get_logger().warning(
                'Real-driver actions are blocked until hardware_enabled=true; '
                'PUMP_OFF remains available'
            )

        self.get_logger().info(
            f'Gesture controller listening on {gesture_topic}; show '
            'Open_Palm to arm one PUMP_ON or motion command'
        )

    @property
    def planner(self) -> GestureActionPlanner:
        """Expose read-only planner access for diagnostics and tests."""
        return self._planner

    def _on_busy(self, message: Bool) -> None:
        self._planner.update_robot_state(busy=message.data)

    def _on_connected(self, message: Bool) -> None:
        self._planner.update_robot_state(connected=message.data)

    def _on_motion_enabled(self, message: Bool) -> None:
        self._planner.update_robot_state(
            motion_enabled=message.data,
        )

    def _on_driver_dry_run(self, message: Bool) -> None:
        self._planner.update_robot_state(
            driver_dry_run=message.data,
        )

    def _on_gesture(self, message: String) -> None:
        decision = self._planner.handle(message.data)
        if decision.action == ACTION_READY:
            if decision.reason == 'ready_armed':
                self.get_logger().info(
                    'READY armed temporarily: the next PUMP_ON or motion '
                    'attempt may be routed'
                )
            else:
                self.get_logger().warning(
                    'READY not armed: '
                    f'reason={decision.reason}'
                )
            return

        if not decision.dispatch:
            level = (
                self.get_logger().info
                if decision.reason == 'controller_dry_run'
                else self.get_logger().warning
            )
            level(
                f'Gesture command not sent: input={decision.command!r}, '
                f'action={decision.action}, reason={decision.reason}'
            )
            return

        if decision.pump_enabled is not None:
            self._send_pump(decision)
            return
        if decision.target_position_m is not None:
            self._send_position(decision)
            return

        self.get_logger().error(
            f'Internal error: action {decision.action} has no output'
        )

    def _send_position(self, decision: ActionDecision) -> None:
        target = decision.target_position_m
        if target is None:
            return
        message = Point()
        message.x, message.y, message.z = target
        self._xyz_publisher.publish(message)
        self.get_logger().info(
            f'Sent {decision.action}: '
            f'x={message.x:.3f}, y={message.y:.3f}, z={message.z:.3f} m'
        )

    def _send_pump(self, decision: ActionDecision) -> None:
        pending_pump_on = any(
            pump_enabled
            for _, _, pump_enabled in self._pump_futures.values()
        )
        if decision.pump_enabled and pending_pump_on:
            self.get_logger().warning(
                f'Ignored {decision.action}: a pump request is still pending'
            )
            return
        if not self._pump_client.service_is_ready():
            self.get_logger().error(
                f'Cannot send {decision.action}: pump service is unavailable'
            )
            return

        request = SetBool.Request()
        request.data = bool(decision.pump_enabled)
        try:
            future = self._pump_client.call_async(request)
        except Exception as exc:  # noqa: B902 - client failures vary.
            self.get_logger().error(
                f'Cannot send {decision.action}: pump service call failed: '
                f'{exc}'
            )
            return

        request_id = id(future)
        action = decision.action or 'PUMP'
        self._pump_futures[request_id] = (
            future,
            action,
            bool(decision.pump_enabled),
        )
        try:
            future.add_done_callback(
                lambda completed, key=request_id: self._on_pump_response(
                    key,
                    completed,
                )
            )
        except Exception as exc:  # noqa: B902 - future failures vary.
            self._pump_futures.pop(request_id, None)
            self.get_logger().error(
                f'Cannot track {action} service response: {exc}'
            )
            return
        self.get_logger().info(f'Sent {decision.action} request')

    def _on_pump_response(self, request_id: int, future: object) -> None:
        pending = self._pump_futures.pop(request_id, None)
        if pending is None:
            self.get_logger().warning(
                'Ignored an untracked pump service response'
            )
            return
        action = pending[1]
        try:
            result = future.result()  # type: ignore[attr-defined]
        except Exception as exc:  # noqa: B902 - rclpy future errors vary.
            self.get_logger().error(f'{action} service failed: {exc}')
            return
        if result is None:
            self.get_logger().error(f'{action} service returned no response')
        elif result.success:
            self.get_logger().info(f'{action} accepted: {result.message}')
        else:
            self.get_logger().error(f'{action} rejected: {result.message}')


def main(args: Optional[list[str]] = None) -> int:
    """Run the ROS gesture controller until shutdown."""
    rclpy.init(args=args)
    node = None
    try:
        node = GestureController()
        rclpy.spin(node)
    except KeyboardInterrupt:
        return 0
    except ExternalShutdownException:
        return 0
    except Exception as exc:  # noqa: B902 - ROS startup failures vary.
        print(f'Error: gesture controller failed: {exc}')
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
