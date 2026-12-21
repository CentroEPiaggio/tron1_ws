"""Run the evaluation scenarios for one controller in MuJoCo, then exit.

ros2 launch tron1_bringup eval.launch.py controller:=lqr_wip
Results in <output_dir>/<controller>/ (default: eval_results/ in the workspace); make the
comparison with `ros2 run tron1_eval report eval_results`.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('tron1_bringup')
    runner = Node(package='tron1_eval', executable='scenario_runner', output='screen',
                  parameters=[{'controller': LC('controller'), 'output_dir': LC('output_dir'), 'only': LC('only'),
                               'scenarios_file': LC('scenarios_file')}])
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='rl_policy'),
        DeclareLaunchArgument('output_dir', default_value=os.path.join(
            os.environ.get('WORKSPACE', os.path.expanduser('~')), 'eval_results')),
        DeclareLaunchArgument('only', default_value='', description='run only this scenario'),
        DeclareLaunchArgument('scenarios_file', default_value=os.path.join(
            get_package_share_directory('tron1_eval'), 'config', 'scenarios.yaml')),
        DeclareLaunchArgument('model_path', default_value='',
                              description='MJCF to simulate; empty = tron1_sim/models/tron1.xml'),
        DeclareLaunchArgument('viewer', default_value='false'),
        DeclareLaunchArgument('composed', default_value='false'),

        Node(package='tron1_sim', executable='sim_node', name='tron1_sim', output='screen',
             parameters=[{'viewer': LC('viewer'), 'model_path': LC('model_path')}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'stack.launch.py')),
            launch_arguments={'controller': LC('controller'), 'backend': 'sim', 'autostart': 'false',
                              'composed': LC('composed')}.items()),
        runner,
        RegisterEventHandler(OnProcessExit(target_action=runner, on_exit=[EmitEvent(event=Shutdown())])),
    ])
