"""robot_state_publisher on /tron1/joint_states, optionally RViz.

The URDF is the expansion of urdf/tron1.urdf.xacro (meshes from the upstream package robot_description).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('tron1_description')
    description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([pkg, 'urdf', 'tron1.urdf.xacro'])]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}],
             remappings=[('/joint_states', '/tron1/joint_states')]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'tron1.rviz'])],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
