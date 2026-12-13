"""Everything for the arm on one laptop: ros2_control + MoveIt + RViz + joystick, manual and autonomous modes.

    ros2 launch arm_pilot_redemption arm_moveit.launch.py port:=/dev/ttyUSB0       # the real arm
    ros2 launch arm_pilot_redemption arm_moveit.launch.py sim:=true                 # simulated master + slaves
    ros2 launch arm_pilot_redemption arm_moveit.launch.py mock:=true                # planning only, no arm protocol

  robot_state_publisher  URDF -> TF, so RViz shows the real arm from the encoders (/joint_states)
  ros2_control_node      arm_pilot_redemption/ArmSystem hardware plugin, talking to the master on `port`
  controllers            joint_state_broadcaster, arm_velocity_controller (manual), arm_controller (MoveIt), hand_controller
  move_group + RViz      plan and execute on arm_controller
  joy_node + arm_teleop  the controller: sticks (manual mode), B e-stop, Start release (both modes)
  arm_mode_manager       hold X to switch manual / autonomous, hold Y (manual) to set the home zero

Do not run arm.launch.py (arm_driver) at the same time: only one program can own the master's serial port.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

SIM_LINK = '/tmp/arm-master-sim'


def launch_setup(context, *args, **kwargs):
    share = get_package_share_directory('arm_pilot_redemption')
    sim = LaunchConfiguration('sim').perform(context).lower() == 'true'
    mock = LaunchConfiguration('mock').perform(context).lower() == 'true'
    port = SIM_LINK if sim else LaunchConfiguration('port').perform(context)

    moveit_config = (
        MoveItConfigsBuilder('urdf_version_2', package_name='arm_pilot_redemption')
        .robot_description(file_path='config/arm.urdf.xacro',
                           mappings={'use_mock_hardware': 'true' if mock else 'false', 'serial_port': port})
        .robot_description_semantic(file_path='moveit/urdf_version_2.srdf')
        .robot_description_kinematics(file_path='moveit/kinematics.yaml')
        .joint_limits(file_path='moveit/joint_limits.yaml')
        .trajectory_execution(file_path='moveit/moveit_controllers.yaml')
        .pilz_cartesian_limits(file_path='moveit/pilz_cartesian_limits.yaml')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )
    controllers = os.path.join(share, 'config', 'arm_controllers.yaml')
    arm_yaml = os.path.join(share, 'config', 'arm.yaml')

    def spawner(name, *extra):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=[name, '--controller-manager', '/controller_manager', *extra])

    nodes = []
    if sim:
        nodes.append(ExecuteProcess(cmd=['ros2', 'run', 'arm_pilot_redemption', 'fake_arm', '--link', SIM_LINK, '--real-motors'],
                                    output='screen'))
    nodes += [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[moveit_config.robot_description]),
        Node(package='controller_manager', executable='ros2_control_node', output='screen',
             parameters=[moveit_config.robot_description, controllers]),
        # Two spawner processes, not four: without multicast every ROS process takes a DDS participant slot.
        TimerAction(period=2.0, actions=[
            Node(package='controller_manager', executable='spawner', output='screen',
                 arguments=['joint_state_broadcaster', 'arm_velocity_controller', 'hand_controller',  # manual at start
                            '--controller-manager', '/controller_manager']),
            spawner('arm_controller', '--inactive'),  # activated by arm_mode_manager in autonomous mode
        ]),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[moveit_config.to_dict(), {'publish_robot_description_semantic': True}]),
        Node(package='rviz2', executable='rviz2', output='log', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', os.path.join(share, 'moveit', 'moveit.rviz')],
             parameters=[moveit_config.robot_description, moveit_config.robot_description_semantic,
                         moveit_config.robot_description_kinematics, moveit_config.planning_pipelines,
                         moveit_config.joint_limits]),
        # The controller and the operator's e-stop: needed in both modes (the hardware stops without its heartbeat).
        Node(package='joy', executable='joy_node', name='joy', output='screen',
             condition=IfCondition(LaunchConfiguration('joystick')),
             parameters=[{'device_id': LaunchConfiguration('device_id'), 'deadzone': 0.0, 'autorepeat_rate': 20.0}]),
        Node(package='arm_pilot_redemption', executable='arm_teleop', name='arm_teleop', output='screen',
             condition=IfCondition(LaunchConfiguration('teleop')),
             parameters=[arm_yaml, {'velocity_command_topic': '/arm_velocity_controller/commands'}]),
        Node(package='arm_pilot_redemption', executable='arm_mode_manager', name='arm_mode_manager', output='screen',
             parameters=[arm_yaml]),
    ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/arm-master', description='arm master ESP32 serial port'),
        DeclareLaunchArgument('sim', default_value='false', description='simulated master + slaves (fake_arm) instead of the arm'),
        DeclareLaunchArgument('mock', default_value='false', description='ros2_control mock hardware (no arm protocol at all)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('joystick', default_value='true', description='start joy_node'),
        DeclareLaunchArgument('device_id', default_value='0', description='joystick index for SDL'),
        DeclareLaunchArgument('teleop', default_value='true',
                              description='arm_teleop (sticks + the e-stop heartbeat the hardware needs to move)'),
        OpaqueFunction(function=launch_setup),
    ])
