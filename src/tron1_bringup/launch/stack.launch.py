"""Bridge + controller host, shared by sim, real and eval.

composed:=false  two processes, joint commands over DDS.
composed:=true   one process (component container) with intra-process communication, for when
                 DDS latency matters. Same nodes, same plugin interface, same topics.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def nodes(context):
    arg = lambda name: context.launch_configurations[name]  # noqa: E731
    config = os.path.join(get_package_share_directory('tron1_bringup'), 'config')
    backend = arg('backend')

    bridge_params = [os.path.join(config, 'bridge.yaml')]
    if backend == 'real':
        bridge_params.append(os.path.join(config, 'bridge_real.yaml'))
    overrides = {'backend': backend}
    if arg('robot_ip'):  # empty = the bridge picks the default IP of the backend
        overrides['robot_ip'] = arg('robot_ip')
    bridge_params.append(overrides)
    control_params = [os.path.join(config, 'controllers', arg('controller') + '.yaml'),
                      {'autostart': arg('autostart') == 'true'}]

    if arg('composed') == 'true':
        intra = [{'use_intra_process_comms': True}]
        return [ComposableNodeContainer(
            name='tron1_container', namespace='', package='rclcpp_components',
            executable='component_container', output='screen',
            composable_node_descriptions=[
                ComposableNode(package='tron1_bridge', plugin='tron1_bridge::Bridge', name='tron1_bridge',
                               parameters=bridge_params, extra_arguments=intra),
                ComposableNode(package='tron1_control', plugin='tron1_control::ControllerHost',
                               name='tron1_control', parameters=control_params, extra_arguments=intra),
            ])]
    return [
        Node(package='tron1_bridge', executable='bridge_node', name='tron1_bridge',
             parameters=bridge_params, output='screen'),
        Node(package='tron1_control', executable='controller_host_node', name='tron1_control',
             parameters=control_params, output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='pd_stand',
                              description='config/controllers/<controller>.yaml'),
        DeclareLaunchArgument('backend', default_value='sim', description='sim | real'),
        DeclareLaunchArgument('robot_ip', default_value='', description='empty = backend default'),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('composed', default_value='false'),
        OpaqueFunction(function=nodes),
    ])
