"""robot_state_publisher on /tron1/joint_states, optionally RViz.

The URDF and meshes come from the upstream package `robot_description`
(src/third_party/tron1-robot-description), whose mesh paths use package://robot_description.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    robot_type = LaunchConfiguration('robot_type').perform(context)
    urdf = os.path.join(get_package_share_directory('robot_description'), 'pointfoot', robot_type, 'urdf', 'robot.urdf')
    with open(urdf) as f:
        description = f.read()
    rviz_cfg = os.path.join(get_package_share_directory('tron1_description'), 'rviz', 'tron1.rviz')
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}],
             remappings=[('/joint_states', '/tron1/joint_states')]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_type', default_value='WF_TRON1A'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=nodes),
    ])
