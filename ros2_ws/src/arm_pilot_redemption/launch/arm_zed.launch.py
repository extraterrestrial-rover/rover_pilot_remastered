"""Arm stack with ZED2i 3D perception: ros2_control + MoveIt (OctoMap) + RViz + joystick + ZED2i.

    ros2 launch arm_pilot_redemption arm_zed.launch.py port:=/dev/ttyUSB0       # real arm + ZED2i
    ros2 launch arm_pilot_redemption arm_zed.launch.py sim:=true                 # simulated arm + ZED2i
    ros2 launch arm_pilot_redemption arm_zed.launch.py sim:=true zed:=false      # simulated arm, launch ZED separately

Requires ros-humble-moveit-ros-perception and ~/zed_ws/install/local_setup.bash sourced when zed:=true.
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

SIM_LINK = '/tmp/arm-master-sim'


def launch_setup(context, *args, **kwargs):
    share = get_package_share_directory('arm_pilot_redemption')
    sim = LaunchConfiguration('sim').perform(context).lower() == 'true'
    mock = LaunchConfiguration('mock').perform(context).lower() == 'true'
    launch_zed = LaunchConfiguration('zed').perform(context).lower() == 'true'
    port = SIM_LINK if sim else LaunchConfiguration('port').perform(context)
    zed_xyz = LaunchConfiguration('zed_xyz').perform(context)
    zed_rpy = LaunchConfiguration('zed_rpy').perform(context)

    moveit_config = (
        MoveItConfigsBuilder('urdf_version_2', package_name='arm_pilot_redemption')
        .robot_description(
            file_path='config/arm.urdf.xacro',
            mappings={
                'use_mock_hardware': 'true' if mock else 'false',
                'serial_port': port,
                'use_zed': 'true',
                'zed_xyz': zed_xyz,
                'zed_rpy': zed_rpy,
            },
        )
        .robot_description_semantic(file_path='moveit/arm_zed.srdf')
        .robot_description_kinematics(file_path='moveit/kinematics.yaml')
        .joint_limits(file_path='moveit/joint_limits.yaml')
        .trajectory_execution(file_path='moveit/moveit_controllers.yaml')
        .pilz_cartesian_limits(file_path='moveit/pilz_cartesian_limits.yaml')
        .planning_pipelines(pipelines=['ompl'])
        .sensors_3d(file_path='moveit/sensors_3d.yaml')
        .to_moveit_configs()
    )
    controllers = os.path.join(share, 'config', 'arm_controllers.yaml')
    arm_yaml = os.path.join(share, 'config', 'arm.yaml')

    def spawner(name, *extra):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=[name, '--controller-manager', '/controller_manager', *extra])

    nodes = []
    if launch_zed:
        try:
            zed_share = get_package_share_directory('zed_wrapper')
        except PackageNotFoundError as exc:
            raise RuntimeError(
                'zed_wrapper package not found. Source ~/zed_ws/install/local_setup.bash or pass zed:=false.'
            ) from exc
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(zed_share, 'launch', 'zed_camera.launch.py')),
                launch_arguments={
                    'camera_model': 'zed2i',
                    'camera_name': 'zed',
                    # arm.urdf.xacro + robot_state_publisher already publish base_link -> zed_* static frames.
                    'publish_urdf': 'false',
                    # Disable ZED odom -> zed_camera_link TF so the camera stays fixed to base_link.
                    'publish_tf': 'false',
                    'publish_map_tf': 'false',
                }.items(),
            )
        )

    if sim:
        nodes.append(ExecuteProcess(cmd=['ros2', 'run', 'arm_pilot_redemption', 'fake_arm', '--link', SIM_LINK, '--real-motors'],
                                    output='screen'))

    nodes += [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[moveit_config.robot_description]),
        Node(package='controller_manager', executable='ros2_control_node', output='screen',
             parameters=[moveit_config.robot_description, controllers]),
        TimerAction(period=2.0, actions=[
            Node(package='controller_manager', executable='spawner', output='screen',
                 arguments=['joint_state_broadcaster', 'arm_velocity_controller', 'hand_controller',
                            '--controller-manager', '/controller_manager']),
            spawner('arm_controller', '--inactive'),
        ]),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[
                 moveit_config.to_dict(),
                 {
                     'publish_robot_description_semantic': True,
                     'octomap_frame': 'base_link',
                     'octomap_resolution': 0.03,
                 },
             ]),
        Node(package='rviz2', executable='rviz2', output='log', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', os.path.join(share, 'moveit', 'moveit_zed.rviz')],
             parameters=[moveit_config.robot_description, moveit_config.robot_description_semantic,
                         moveit_config.robot_description_kinematics, moveit_config.planning_pipelines,
                         moveit_config.joint_limits]),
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
        DeclareLaunchArgument('zed', default_value='true', description='launch zed_wrapper for ZED2i'),
        DeclareLaunchArgument('zed_xyz', default_value='-0.20 0.095 0.005',
                              description='ZED2i mount translation (x y z in meters) on base_link'),
        DeclareLaunchArgument('zed_rpy', default_value='0 -0.15 1.5708',
                              description='ZED2i mount rotation (r p y in radians) on base_link'),
        OpaqueFunction(function=launch_setup),
    ])

