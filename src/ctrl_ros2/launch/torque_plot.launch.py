from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('ctrl_ros2')
    param_file = os.path.join(pkg_share, 'config', 'trajectory_params.yaml')

    return LaunchDescription([
        Node(
            package='ctrl_ros2',
            executable='sim_node',
            name='mujoco_ros2_node',
            output='screen',
            parameters=[param_file]
        ),
        Node(
            package='ctrl_ros2',
            executable='torque_plotter.py',
            name='torque_plotter',
            output='screen',
            prefix='python3 -u'
        )
    ])
