"""Base station: /cmd_vel + e-stop heartbeat -> the rover's two drive ESP32s over the radio.

base_station.launch.py includes this; launch it alone to restart the drive node without the joystick side.

    ros2 launch rover_pilot_remastered drive.launch.py [wheels:=wheel_28cm] [left:=192.168.1.71] [right:=192.168.1.72]
                                                       [interface:=<the base station's port to the radio>]
"""
import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

from rover_pilot_remastered.dds_check import multicast_problem


def generate_launch_description():
    share = Path(get_package_share_directory('rover_pilot_remastered'))
    wheels = PathJoinSubstitution([str(share / 'config' / 'wheels'), [LaunchConfiguration('wheels'), '.yaml']])
    problem = multicast_problem(os.environ)
    return LaunchDescription([LogInfo(msg=f'WARNING: {problem}')] * bool(problem) + [
        DeclareLaunchArgument('wheels', default_value='wheel_28cm', description='wheel profile in config/wheels'),
        DeclareLaunchArgument('left', default_value='192.168.1.71', description="left drive ESP32's address (LINK.md)"),
        DeclareLaunchArgument('right', default_value='192.168.1.72', description="right drive ESP32's address (LINK.md)"),
        DeclareLaunchArgument('encoder', default_value='true', description='print all four encoder rates in ticks/s over TCP'),
        DeclareLaunchArgument('interface', default_value='',
                              description="the base station's port to the radio: send only through it (Linux)"),
        *[ExecuteProcess(
            cmd=[sys.executable, '-m', 'rover_pilot_remastered.encoder_monitor', side, LaunchConfiguration(side),
                 ['--interface=', LaunchConfiguration('interface')]],
            name=f'{side}_encoders', output='screen', condition=IfCondition(LaunchConfiguration('encoder')))
          for side in ('left', 'right')],
        Node(package='rover_pilot_remastered', executable='drive_node', name='drive_node', output='screen',
             parameters=[str(share / 'config' / 'drive.yaml'), wheels,
                         {'left_host': LaunchConfiguration('left'), 'right_host': LaunchConfiguration('right'),
                          'interface': LaunchConfiguration('interface')}]),
    ])
