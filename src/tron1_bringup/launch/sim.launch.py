"""MuJoCo simulation: tron1_sim + bridge (sim backend) + controller, optional RViz and teleop.

ros2 launch tron1_bringup sim.launch.py controller:=rl_policy teleop:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('tron1_bringup')
    include = lambda pkg, f, args: IncludeLaunchDescription(  # noqa: E731
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(pkg), 'launch', f)),
        launch_arguments=args.items())
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='rl_policy'),
        DeclareLaunchArgument('composed', default_value='false'),
        DeclareLaunchArgument('model_path', default_value='',
                              description='MJCF to simulate; empty = tron1_sim/models/tron1.xml'),
        DeclareLaunchArgument('viewer', default_value='true', description='MuJoCo viewer'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('teleop', default_value='false', description='USB gamepad on /joy'),

        Node(package='tron1_sim', executable='sim_node', name='tron1_sim', output='screen',
             parameters=[{'viewer': LC('viewer'), 'model_path': LC('model_path')}]),
        include('tron1_bringup', 'stack.launch.py', {
            'controller': LC('controller'), 'backend': 'sim', 'autostart': 'true', 'composed': LC('composed')}),
        include('tron1_description', 'description.launch.py', {'rviz': LC('rviz')}),
        Node(package='joy', executable='joy_node', condition=IfCondition(LC('teleop'))),
        Node(package='tron1_planning', executable='teleop', name='tron1_teleop', condition=IfCondition(LC('teleop')),
             parameters=[os.path.join(share, 'config', 'teleop.yaml')]),
    ])
