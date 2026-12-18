"""Base station: PS5 controller -> /cmd_vel + e-stop heartbeat, and (drive:=true) the drive node that sends them to
the rover's two drive ESP32s over the radio (drive.launch.py).

    ros2 launch rover_pilot_remastered base_station.launch.py [wheels:=wheel_28cm] [device_id:=0]
        [drive:=true] [left:=192.168.1.71] [right:=192.168.1.72] [interface:=<port to the radio>]
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

from rover_pilot_remastered.dds_check import multicast_problem


def generate_launch_description():
    share = Path(get_package_share_directory('rover_pilot_remastered'))
    wheels = PathJoinSubstitution([str(share / 'config' / 'wheels'), [LaunchConfiguration('wheels'), '.yaml']])
    problem = multicast_problem(os.environ)
    return LaunchDescription([LogInfo(msg=f'WARNING: {problem}')] * bool(problem) + [
        DeclareLaunchArgument('wheels', default_value='wheel_28cm', description='wheel profile in config/wheels'),
        DeclareLaunchArgument('device_id', default_value='0', description='joystick index for SDL'),
        DeclareLaunchArgument('drive', default_value='true',
                              description='also run the drive node (false: run drive.launch.py on its own)'),
        DeclareLaunchArgument('left', default_value='192.168.1.71', description="left drive ESP32's address (LINK.md)"),
        DeclareLaunchArgument('right', default_value='192.168.1.72', description="right drive ESP32's address (LINK.md)"),
        DeclareLaunchArgument('encoder', default_value='true', description='print all four encoder rates in ticks/s over TCP'),
        DeclareLaunchArgument('interface', default_value='',
                              description="the base station's port to the radio: send only through it (Linux)"),
        # joy_node (the raw SDL joystick) reads this PS5's axes reliably; game_controller_node did not. deadzone 0 keeps
        # /joy flowing while the sticks rest (joy only autorepeats when no event arrives, and stick jitter never stops).
        Node(package='joy', executable='joy_node', name='joy', output='screen',
             parameters=[{'device_id': LaunchConfiguration('device_id'), 'deadzone': 0.0, 'autorepeat_rate': 20.0}]),
        Node(package='rover_pilot_remastered', executable='base_teleop', name='base_teleop', output='screen',
             parameters=[str(share / 'config' / 'drive.yaml'), wheels]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'drive.launch.py')),
            launch_arguments={'wheels': LaunchConfiguration('wheels'), 'left': LaunchConfiguration('left'),
                              'encoder': LaunchConfiguration('encoder'),
                              'right': LaunchConfiguration('right'),
                              'interface': LaunchConfiguration('interface')}.items(),
            condition=IfCondition(LaunchConfiguration('drive'))),
    ])
