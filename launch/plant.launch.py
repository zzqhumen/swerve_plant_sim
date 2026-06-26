"""JointState echo plant: mirror joint_commands to joint_states."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('swerve_plant')
    params = PathJoinSubstitution([pkg, 'config', 'swerve_plant.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_web', default_value='true'),
        DeclareLaunchArgument('web_port', default_value='8765'),

        Node(
            package='swerve_plant',
            executable='joint_plant_node',
            name='swerve_joint_plant',
            output='screen',
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}, params],
        ),
        Node(
            package='swerve_plant',
            executable='plant_web_server',
            name='swerve_plant_web',
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_web')),
            parameters=[
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
                params,
                {'web_port': LaunchConfiguration('web_port')},
            ],
        ),
    ])
