import os
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params_file = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        'slam_toolbox_params.yaml',
    )

    return LaunchDescription([
        Node(
            package='f1tenth_global_planner',
            executable='sim_tf_broadcaster_node',
            name='sim_tf_broadcaster',
            output='screen',
        ),
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[params_file, {'use_sim_time': False}],
        ),
    ])
