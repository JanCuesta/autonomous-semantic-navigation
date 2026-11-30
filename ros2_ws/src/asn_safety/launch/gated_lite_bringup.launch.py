"""Candidate replacement for the stock Lite launch in autonomous mode."""

from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
import yaml


def generate_launch_description():
    bringup = Path(get_package_share_directory('turtlebot4_bringup'))
    params = yaml.safe_load((bringup / 'config' / 'republisher.yaml').read_text())
    bridge = params['/**']['create3_repub']['ros__parameters']
    # Retain sensors and E-stop. The stamped velocity input is the sole bridged
    # motion interface in this mode. No joystick override or automatic fallback.
    bridge['robot_subscriptions'] = [
        'cmd_audio', 'irobot_create_msgs/msg/AudioNoteVector',
        'cmd_lightring', 'irobot_create_msgs/msg/LightringLeds',
        'cmd_vel_stamped', 'geometry_msgs/msg/TwistStamped',
    ]
    bridge['robot_actions'] = [
        'audio_note_sequence', 'irobot_create_msgs/action/AudioNoteSequence',
        'led_animation', 'irobot_create_msgs/action/LedAnimation',
    ]
    handle = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False)
    with handle:
        yaml.safe_dump(params, handle)
    bridge_file = Path(handle.name)

    def cleanup(event, context):
        bridge_file.unlink(missing_ok=True)
        return []

    # This profile is intentionally shadow-only by default.  The motor-facing
    # route is an explicit, reviewable invocation argument; it is never an
    # automatic fallback from a failed shadow session.
    command_topic = LaunchConfiguration('command_topic')
    gate_output_topic = LaunchConfiguration('gate_output_topic')

    return LaunchDescription([
        DeclareLaunchArgument(
            'command_topic', default_value='/nav2_validation_cmd_vel',
            description='Stamped output from collision_monitor.'),
        DeclareLaunchArgument(
            'gate_output_topic', default_value='/safety/shadow_cmd_vel',
            description='Shadow output by default; /cmd_vel only after acceptance.'),
        RegisterEventHandler(OnShutdown(on_shutdown=cleanup)),
        GroupAction([
            SetRemap(src='teleop_twist_joy_node:cmd_vel', dst='/safety/teleop_parked'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(bringup / 'launch' / 'lite.launch.py')),
                launch_arguments={'create3_param_file': str(bridge_file)}.items()),
        ]),
        Node(
            package='asn_safety', executable='nav2_heartbeat_node',
            name='nav2_heartbeat', output='screen',
            parameters=[{
                'heartbeat_topic': '/safety/heartbeat',
                'required_lifecycle_nodes': [
                    'controller_server', 'velocity_smoother', 'collision_monitor'],
            }]),
        Node(
            package='asn_safety', executable='safety_gate_node',
            name='safety_gate', output='screen',
            parameters=[{
                'command_topic': command_topic,
                'expected_command_publisher': 'collision_monitor',
                'output_topic': gate_output_topic,
                'heartbeat_topic': '/safety/heartbeat',
                'emergency_stop_topic': '/safety/emergency_stop',
                'scan_topic': '/scan',
                'odom_topic': '/odom',
                'command_timeout_s': 0.35,
                'heartbeat_timeout_s': 0.75,
                'sensor_timeout_s': 0.75,
                'publish_rate_hz': 30.0,
                'zero_epsilon': 0.0001,
                'require_scan': True,
                'require_odom': True,
            }]),
    ])
