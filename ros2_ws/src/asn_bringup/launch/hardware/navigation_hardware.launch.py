import fcntl
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, GroupAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC, PythonExpression
from launch_ros.actions import Node, SetRemap
from nav2_common.launch import RewrittenYaml

def include(package, filename, arguments):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share(package), 'launch', filename)), launch_arguments=arguments.items())

def check_map(context):
    navigation_only = IfCondition(LC('navigation_only')).evaluate(context)
    path = LC('map').perform(context)
    if not navigation_only and (not path or not os.path.isfile(os.path.expanduser(path))):
        raise RuntimeError('Supply map:=/absolute/path/to/your_saved_map.yaml; map file does not exist: ' + path)
    if navigation_only and IfCondition(LC('use_composition')).evaluate(context):
        raise RuntimeError('navigation_only requires use_composition:=false')
    # Unique container names do not isolate root-namespace lifecycle services.
    lock_dir = Path(os.environ.get('XDG_RUNTIME_DIR') or Path.home() / '.ros')
    lock_dir.mkdir(exist_ok=True)
    lock = (lock_dir / 'asn-hardware-navigation.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        domain = os.environ.get('ROS_DOMAIN_ID', '0').encode()
        for proc in Path('/proc').glob('[0-9]*/cmdline'):
            try:
                args = proc.read_bytes().split(b'\0')
                if not args or not (
                    any(a.startswith(b'__node:=asn_nav2_container') for a in args)
                    or b'__node:=lifecycle_manager_navigation' in args
                    or (not navigation_only
                        and b'__node:=lifecycle_manager_localization' in args)
                ):
                    continue
                env = (proc.parent / 'environ').read_bytes().split(b'\0')
            except OSError:
                continue
            process_domain = next(
                (item.split(b'=', 1)[1] for item in env if item.startswith(b'ROS_DOMAIN_ID=')),
                b'0')
            if process_domain != domain:
                continue
            executable = os.path.basename(args[0])
            if executable in (b'lifecycle_manager', b'component_container_isolated'):
                raise RuntimeError('A local Nav2 instance is already running in this ROS domain')
    except BlockingIOError as exc:
        lock.close()
        raise RuntimeError('A hardware navigation launch already holds the lock') from exc
    except Exception:
        lock.close()
        raise
    context.extend_globals({'asn_hardware_navigation_lock': lock})
    return []

def generate_launch_description():
    # Nav2's non-composed branch evaluates `not <value>` as Python, so pass
    # canonical True/False even when the CLI uses ROS-style lowercase values.
    composition = PythonExpression([
        "'", LC('use_composition'), "'.lower() in ('true', '1', 'yes')"])
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('container_name', default_value='asn_nav2_container_' + str(os.getpid())),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('navigation_autostart', default_value=LC('autostart')),
        DeclareLaunchArgument('navigation_only', default_value='false'),
        DeclareLaunchArgument('use_composition', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/nav2_validation_cmd_vel', description='Final monitored TwistStamped output; isolated by default'),
        OpaqueFunction(function=check_map),
        Node(package='rclcpp_components', executable='component_container_isolated', name=LC('container_name'), output='screen',
             condition=IfCondition(LC('use_composition')),
             parameters=[os.path.join(share('asn_navigation'), 'config', 'hardware', 'nav2_navigation.yaml')]),
        GroupAction(
            condition=UnlessCondition(LC('navigation_only')),
            actions=[include('asn_bringup', 'hardware/localization_hardware.launch.py', {
                'map': LC('map'), 'autostart': LC('autostart'),
                'use_composition': composition, 'container_name': LC('container_name'),
                'create_container': 'false'})]),
        GroupAction([
            SetRemap(src='docking_server:cmd_vel', dst='cmd_vel_nav'),
            include('nav2_bringup', 'navigation_launch.py', {
                'use_sim_time': 'false', 'autostart': LC('navigation_autostart'), 'use_composition': composition, 'container_name': LC('container_name'),
                'params_file': RewrittenYaml(
                    source_file=os.path.join(share('asn_navigation'), 'config', 'hardware', 'nav2_navigation.yaml'),
                    param_rewrites={'cmd_vel_out_topic': LC('cmd_vel_topic')},
                    convert_types=True)}),
        ]),
        Node(package='rviz2', executable='rviz2', name='navigation_rviz',
             condition=IfCondition(LC('use_rviz')),
             arguments=['-d', os.path.join(share('nav2_bringup'), 'rviz', 'nav2_default_view.rviz')],
             parameters=[{'use_sim_time': False}], output='screen'),
    ])
