"""Launch MediaPipe, gesture routing, and a safe-by-default Mirobot driver."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Declare the recognizer, controller, and bundled safe driver."""
    default_gesture_config = PathJoinSubstitution(
        [
            FindPackageShare('mirobot_gesture_control'),
            'config',
            'gesture_control.yaml',
        ]
    )
    default_driver_config = PathJoinSubstitution(
        [FindPackageShare('mirobot_driver'), 'config', 'mirobot.yaml']
    )

    gesture_config = LaunchConfiguration('gesture_config')
    driver_config = LaunchConfiguration('driver_config')
    camera_index = LaunchConfiguration('camera_index')
    model_path = LaunchConfiguration('model_path')
    show_window = LaunchConfiguration('show_window')
    port = LaunchConfiguration('port')
    baud_rate = LaunchConfiguration('baud_rate')
    driver_dry_run = LaunchConfiguration('driver_dry_run')
    hardware_enabled = LaunchConfiguration('hardware_enabled')
    auto_home = LaunchConfiguration('auto_home')

    recognizer = Node(
        package='mirobot_gesture_control',
        executable='gesture_recognizer_node',
        name='gesture_recognizer_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            gesture_config,
            {
                'camera_index': ParameterValue(
                    camera_index,
                    value_type=int,
                ),
                'model_path': ParameterValue(
                    model_path,
                    value_type=str,
                ),
                'show_window': ParameterValue(
                    show_window,
                    value_type=bool,
                ),
            },
        ],
    )
    controller = Node(
        package='mirobot_gesture_control',
        executable='gesture_controller',
        name='gesture_controller',
        output='screen',
        emulate_tty=True,
        parameters=[
            gesture_config,
            {
                # Route to the bundled driver.  That driver independently
                # defaults to dry-run, so it never opens Serial by default.
                'dry_run': False,
                'driver_dry_run': ParameterValue(
                    driver_dry_run,
                    value_type=bool,
                ),
                'hardware_enabled': ParameterValue(
                    hardware_enabled,
                    value_type=bool,
                ),
            },
        ],
    )
    driver = Node(
        package='mirobot_driver',
        executable='driver',
        namespace='mirobot',
        name='driver',
        output='screen',
        emulate_tty=True,
        parameters=[
            driver_config,
            {
                'port': port,
                'baud_rate': ParameterValue(
                    baud_rate,
                    value_type=int,
                ),
                'dry_run': ParameterValue(
                    driver_dry_run,
                    value_type=bool,
                ),
                'hardware_enabled': ParameterValue(
                    hardware_enabled,
                    value_type=bool,
                ),
                'auto_home': ParameterValue(
                    auto_home,
                    value_type=bool,
                ),
                # The full gesture workflow becomes ready for motion only
                # after the Driver has positively confirmed Home completion.
                'enable_motion_after_auto_home': True,
            },
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'gesture_config',
                default_value=default_gesture_config,
                description='Gesture recognizer/controller parameter YAML',
            ),
            DeclareLaunchArgument(
                'driver_config',
                default_value=default_driver_config,
                description='Mirobot driver parameter YAML',
            ),
            DeclareLaunchArgument(
                'camera_index',
                default_value='0',
                description='OpenCV camera index',
            ),
            DeclareLaunchArgument(
                'model_path',
                default_value='',
                description='Optional MediaPipe .task model override',
            ),
            DeclareLaunchArgument(
                'show_window',
                default_value='true',
                description='Show the annotated OpenCV window',
            ),
            DeclareLaunchArgument(
                'port',
                default_value='/dev/ttyUSB0',
                description='Mirobot serial port (unused in dry-run)',
            ),
            DeclareLaunchArgument(
                'baud_rate',
                default_value='115200',
                description='Mirobot serial baud rate',
            ),
            DeclareLaunchArgument(
                'driver_dry_run',
                default_value='true',
                description='Keep Serial closed and only log Mirobot G-code',
            ),
            DeclareLaunchArgument(
                'hardware_enabled',
                default_value='false',
                description=(
                    'Required together with driver_dry_run=false before real '
                    'gesture actions other than PUMP_OFF are allowed'
                ),
            ),
            DeclareLaunchArgument(
                'auto_home',
                default_value='true',
                description=(
                    'Start Home automatically after the dry-run or Serial '
                    'Driver becomes ready; enable motion only after Home is '
                    'confirmed complete'
                ),
            ),
            driver,
            controller,
            recognizer,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=recognizer,
                    on_exit=[
                        Shutdown(reason='gesture recognizer stopped'),
                    ],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=controller,
                    on_exit=[
                        Shutdown(reason='gesture controller stopped'),
                    ],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=driver,
                    on_exit=[
                        Shutdown(reason='Mirobot driver stopped'),
                    ],
                )
            ),
        ]
    )
