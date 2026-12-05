"""Ratangga's dashboard, for a laptop with ROS 2 Jazzy on the same Wi-Fi as the robot.

    # Start the robot (over SSH) and the dashboard, all from the laptop:
    ros2 launch claude_ros dashboard.launch.py robot:=robot@ratangga.local
    ros2 launch claude_ros dashboard.launch.py robot:=robot@ratangga.local \\
        robot_args:="surface:=carpet use_cliff:=true"

    ros2 launch claude_ros dashboard.launch.py              # robot already running: window only
    ros2 launch claude_ros dashboard.launch.py rviz:=true   # also RViz with the map and scan
    ros2 launch claude_ros dashboard.launch.py demo:=true   # try it with a pretend robot

ROS 2 launch files only start programs on the computer they run on, so robot:= starts the
robot by SSH-ing into the Pi and running tools/robot_up.sh there (which runs robot.launch.py).
That needs an SSH key, so no password is asked (README, "Dashboard"). Ctrl+C here, or closing
the dashboard window, ends the SSH connection, and robot_up.sh then stops the robot cleanly.

demo:=true starts a pretend robot and a mapper on this computer instead; use it with the real
robot switched off, or on a different ROS_DOMAIN_ID.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction,
                            Shutdown)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _robot(context):
    """Start robot.launch.py on the Pi over SSH, if robot:= names it."""
    target = LaunchConfiguration('robot').perform(context).strip()
    if not target:
        return [LogInfo(msg='[dashboard] Not starting the robot (no robot:=user@host): '
                            'showing it if it is already running.')]
    script = LaunchConfiguration('robot_repo').perform(context).rstrip('/') + '/tools/robot_up.sh'
    args = LaunchConfiguration('robot_args').perform(context)
    return [
        LogInfo(msg=f'[dashboard] Starting Ratangga on {target} over SSH: {script} {args}'),
        ExecuteProcess(
            name='robot', output='screen',
            cmd=['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=10',
                 '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=3',
                 target, f'{script} {args}'],
            # Ctrl+C ends the SSH connection; robot_up.sh on the Pi then stops the robot.
            sigterm_timeout='5', sigkill_timeout='5'),
    ]


def generate_launch_description():
    share = get_package_share_directory('claude_ros')
    demo = LaunchConfiguration('demo')
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='',
                              description='user@host of the robot to start over SSH, e.g. '
                                          'robot@ratangga.local ("" = it is already running)'),
        DeclareLaunchArgument('robot_args', default_value='mission:=none',
                              description='Arguments for robot.launch.py on the robot'),
        DeclareLaunchArgument('robot_repo', default_value='~/LLM-Controlled-Robot',
                              description='Where this repository is on the robot'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Also open RViz with the map, route and LiDAR'),
        DeclareLaunchArgument('demo', default_value='false',
                              description='Start a pretend robot on this computer to try it'),
        DeclareLaunchArgument('demo_mission', default_value='',
                              description='With demo:=true, start on this mission'),
        # Closing the window ends everything here, and so stops a robot started with robot:=.
        Node(package='claude_ros', executable='dashboard', name='dashboard', output='screen',
             on_exit=Shutdown(reason='dashboard closed')),
        OpaqueFunction(function=_robot),
        Node(package='rviz2', executable='rviz2', name='rviz', output='log',
             arguments=['-d', os.path.join(share, 'rviz', 'ratangga.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='claude_ros', executable='fake_robot', name='fake_robot', output='screen',
             parameters=[{'mission': LaunchConfiguration('demo_mission')}],
             condition=IfCondition(demo)),
        Node(package='claude_ros', executable='mapper', name='mapper', output='screen',
             condition=IfCondition(demo)),
    ])
