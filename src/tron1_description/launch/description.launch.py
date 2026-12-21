"""robot_state_publisher on /tron1/joint_states, optionally RViz.

The URDF is urdf/tron1.urdf, the committed expansion of urdf/tron1.urdf.xacro (meshes from the package robot_description).
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('tron1_description')
    with open(get_package_share_directory('tron1_description') + '/urdf/tron1.urdf') as f:
        description = f.read()
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}],
             remappings=[('/joint_states', '/tron1/joint_states')]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'tron1.rviz'])],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
