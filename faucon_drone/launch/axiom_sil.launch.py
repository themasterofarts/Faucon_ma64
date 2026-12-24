import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('faucon_drone')
    bridge_config = os.path.join(package_share, 'config', 'axiom_bridge.yaml')
    enable_axiom_controller = LaunchConfiguration('enable_axiom_controller')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'enable_axiom_controller',
                default_value='false',
                description=(
                    'Enable the open-loop Axiom motor demo, which makes the drone take off.'
                ),
            ),
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                parameters=[
                    {
                        'config_file': bridge_config,
                        'use_sim_time': True,
                    }
                ],
                output='screen',
            ),
            Node(
                package='axiom_ros_bridge',
                executable='axm_bridge_node',
                parameters=[{'use_sim_time': True}],
                output='screen',
                condition=IfCondition(enable_axiom_controller),
            ),
        ]
    )
