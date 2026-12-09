import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    ws_dir = '/home/dev_ws'

    slam_launch_file = os.path.join(ws_dir, 'sim_slam.launch.py')
    goal_bridge_script = os.path.join(ws_dir, 'explore_goal_bridge.py')
    explore_params = os.path.join(ws_dir, 'explore_params.yaml')

    rviz_config = '/home/dev_ws/sim_view.rviz'

    # RTAB-Map SLAM (starts with a fresh map via '-d' in sim_slam.launch.py)
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_launch_file)
    )

    # RViz2 Visualization
    rviz_args = ['-d', rviz_config] if rviz_config else []
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=rviz_args,
        parameters=[{'use_sim_time': True}],
    )

    # Goal Bridge -> exposes /navigate_to_pose action server
    goal_bridge = ExecuteProcess(
        cmd=['python3', goal_bridge_script],
        output='screen',
    )

    # Frontier Exploration (delayed 3.0s so /map and /navigate_to_pose exist first)
    explore_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('explore_lite'),
                'launch',
                'explore.launch.py',
            )
        ),
        launch_arguments={
            'params_file': explore_params,
            'use_sim_time': 'true',
        }.items(),
    )

    return LaunchDescription([
        slam_launch,
        rviz_node,
        goal_bridge,
        TimerAction(
            period=3.0,
            actions=[explore_launch],
        ),
    ])