"""Launch only the ROS MediaPipe recognizer and /gesture_cmd publisher."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Declare configurable recognition-only launch actions."""
    default_config = PathJoinSubstitution(
        [
            FindPackageShare('mirobot_gesture_control'),
            'config',
            'gesture_control.yaml',
        ]
    )
    config = LaunchConfiguration('config')
    camera_index = LaunchConfiguration('camera_index')
    model_path = LaunchConfiguration('model_path')
    show_window = LaunchConfiguration('show_window')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'config',
                default_value=default_config,
                description='Gesture recognizer/controller parameter YAML',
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
            Node(
                package='mirobot_gesture_control',
                executable='gesture_recognizer_node',
                name='gesture_recognizer_node',
                output='screen',
                emulate_tty=True,
                parameters=[
                    config,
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
            ),
        ]
    )
