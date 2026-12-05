"""Full robot bring-up: sensors, motion controller, Claude agent, motor driver.

    ros2 launch claude_ros robot.launch.py
    ros2 launch claude_ros robot.launch.py use_agent:=false   # sensors + controller only
    ros2 launch claude_ros robot.launch.py mission:="Find the red ball" model:=claude-haiku-5-5
    ros2 launch claude_ros robot.launch.py mission:=none     # then: ros2 run claude_ros mission
    ros2 launch claude_ros robot.launch.py surface:=carpet     # more motor power
    ros2 launch claude_ros robot.launch.py min_duty:=85 kick_s:=0.25
    ros2 launch claude_ros robot.launch.py use_cliff:=true          # IR edge sensors fitted
    ros2 launch claude_ros robot.launch.py use_map:=false           # no map for the dashboard

Watch and command it from a laptop with ROS 2: ros2 launch claude_ros dashboard.launch.py

Optional hardware packages (m1ct_d2 LiDAR driver, camera_ros) are skipped with a
warning when they are not installed, so the rest of the stack still starts.
"""
import os

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _has_package(name):
    try:
        get_package_share_directory(name)
        return True
    except PackageNotFoundError:
        return False


MOTOR_ARGS = ('min_duty', 'max_duty', 'kick_duty', 'kick_s')
# The LiDAR mounting is set once, for the motion controller; the mapper gets the same values.
LIDAR_PARAMS = ('lidar_yaw_offset_deg', 'lidar_reverse', 'lidar_self_filter_m',
                'lidar_self_mask')


def _lidar_mounting(params_file):
    """The motion controller's LiDAR mounting from the params file ({} if unreadable)."""
    try:
        with open(params_file) as f:
            section = (yaml.safe_load(f) or {}).get('motion_controller', {})
        values = section.get('ros__parameters', {})
    except (OSError, yaml.YAMLError, AttributeError):
        return {}
    return {k: values[k] for k in LIDAR_PARAMS if k in values}


def _truthy(value):
    return value.lower() in ('1', 'true', 'yes', 'on')


def _setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    params = arg('params_file')
    actions = []

    if _truthy(arg('use_lidar')):
        if _has_package('m1ct_d2'):
            actions.append(Node(
                package='m1ct_d2', executable='m1ct_d2', name='lidar', output='screen',
                parameters=[params, {'port': arg('lidar_port')}]))
        else:
            actions.append(LogInfo(msg='[robot.launch] m1ct_d2 not found: LiDAR skipped. '
                                       'Clone jjah0001/D05_lidar into ros2_ws/src.'))

    if _truthy(arg('use_camera')):
        if _has_package('camera_ros'):
            actions.append(Node(
                package='camera_ros', executable='camera_node', name='camera',
                output='screen', parameters=[params]))
            # A small JPEG copy for the laptop dashboard, made only while someone watches.
            actions.append(Node(
                package='claude_ros', executable='camera_preview', name='camera_preview',
                output='screen', parameters=[params]))
        else:
            actions.append(LogInfo(msg='[robot.launch] camera_ros not found: camera skipped.'))

    use_cliff = _truthy(arg('use_cliff'))
    if use_cliff:
        actions.append(Node(package='ultrasonic_control', executable='cliff_publisher',
                            name='cliff_publisher', output='screen', parameters=[params]))
    else:
        actions.append(LogInfo(msg='[robot.launch] use_cliff:=false: edges (stairs, table '
                                   'edges) are NOT detected. See the README, "Edge sensors".'))
    motor_overrides = {k: float(arg(k)) for k in MOTOR_ARGS if arg(k)}
    if arg('surface'):
        motor_overrides['surface'] = arg('surface')
    actions += [
        Node(package='ultrasonic_control', executable='ultrasonic_publisher',
             name='ultrasonic_publisher', output='screen', parameters=[params]),
        Node(package='motor_driver', executable='motor_driver_node',
             name='motor_driver', output='screen',
             parameters=[params, motor_overrides]),
        Node(package='claude_ros', executable='motion_controller_node',
             name='motion_controller', output='screen',
             parameters=[params, {'use_cliff_sensors': use_cliff}]),
    ]

    if _truthy(arg('use_map')) and _truthy(arg('use_lidar')):
        actions.append(Node(
            package='claude_ros', executable='mapper', name='mapper', output='screen',
            parameters=[params, _lidar_mounting(params)]))

    if _truthy(arg('use_agent')):
        overrides = {k: arg(k) for k in ('model', 'mission') if arg(k)}
        actions.append(Node(
            package='claude_ros', executable='claude_agent_node', name='claude_agent',
            output='screen', parameters=[params, overrides]))
    return actions


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('claude_ros'), 'config', 'robot.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('use_agent', default_value='true'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('use_map', default_value='true',
                              description='Build a map from the LiDAR for the dashboard'),
        DeclareLaunchArgument('use_cliff', default_value='false',
                              description='Start the IR edge sensors and require them to drive'),
        DeclareLaunchArgument('surface', default_value='',
                              description='Motor power preset: hard_floor or carpet'),
        DeclareLaunchArgument('min_duty', default_value='',
                              description='Fixed motor min_duty %, overriding the preset'),
        DeclareLaunchArgument('max_duty', default_value='',
                              description='Override motor max_duty %'),
        DeclareLaunchArgument('kick_duty', default_value='',
                              description='Override motor start-kick duty %'),
        DeclareLaunchArgument('kick_s', default_value='',
                              description='Motor start-kick length in s (0 = off)'),
        DeclareLaunchArgument('model', default_value='',
                              description='Override the Claude model ID from robot.yaml'),
        DeclareLaunchArgument('mission', default_value='',
                              description='Override the mission text from robot.yaml; "none" '
                                          '= wait for one (ros2 run claude_ros mission)'),
        OpaqueFunction(function=_setup),
    ])
