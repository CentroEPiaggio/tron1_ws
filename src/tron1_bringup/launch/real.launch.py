"""Real robot: bridge (real backend) + controller + gamepad teleop.

Control starts disabled: enable it with the gamepad combo (L1+Y in config/teleop.yaml) or
  ros2 service call /tron1/control/enable std_srvs/srv/SetBool "{data: true}"
E-stop: gamepad combo, robot remote L1+X, or `ros2 topic pub --once /tron1/estop std_msgs/msg/Empty`.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('tron1_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='pd_stand'),
        DeclareLaunchArgument('robot_ip', default_value='10.192.1.2'),
        DeclareLaunchArgument('composed', default_value='false'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'stack.launch.py')),
            launch_arguments={'controller': LC('controller'), 'backend': 'real', 'robot_ip': LC('robot_ip'),
                              'autostart': 'false', 'composed': LC('composed')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('tron1_description'),
                                                       'launch', 'description.launch.py')),
            launch_arguments={'rviz': 'false'}.items()),
        Node(package='joy', executable='joy_node'),
        Node(package='tron1_planning', executable='teleop', name='tron1_teleop',
             parameters=[os.path.join(share, 'config', 'teleop.yaml')]),
    ])
