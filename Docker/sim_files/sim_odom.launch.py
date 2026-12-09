from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ros_tcp_endpoint',
            executable='default_server_endpoint',
            name='ros_tcp_endpoint',
            parameters=[{'ROS_IP': '0.0.0.0'}],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_static_tf',
            arguments=[
                '--x', '0.122', '--y', '0.0', '--z', '0.045',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', 'base_link',
                '--child-frame-id', 'imu_link',
            ],
            output='screen',
        ),
        ExecuteProcess(
            cmd=['python3', '/home/dev_ws/imu_bias_calibrator.py'],
            output='screen',
        ),
        ExecuteProcess(
            cmd=[
                'python3',
                '/home/dev_ws/wheel_slip_gate.py',
                '--ros-args',
                '-p', 'use_sim_time:=true',
            ],
            output='screen',
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            parameters=['/home/dev_ws/config/ekf.yaml'],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='zed_camera_tf',
            arguments=[
                '--x', '0.0781', '--y', '0.0', '--z', '0.0885',   # Replace with ROS_X, ROS_Y, ROS_Z
                '--roll', '0.0', '--pitch', '-0.4130', '--yaw', '0.0',  # Replace pitch with ROS_PITCH (rad)
                '--frame-id', 'base_link',
                '--child-frame-id', 'zed_camera_link',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='zed_left_optical_tf',
            arguments=[
                '--x', '0.0', '--y', '0.06', '--z', '0.0',
                '--qx', '-0.5', '--qy', '0.5', '--qz', '-0.5', '--qw', '0.5',
                '--frame-id', 'zed_camera_link',
                '--child-frame-id', 'zed_left_camera_optical_frame',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='zed_right_optical_tf',
            arguments=[
                '--x', '0.0', '--y', '-0.06', '--z', '0.0',
                '--qx', '-0.5', '--qy', '0.5', '--qz', '-0.5', '--qw', '0.5',
                '--frame-id', 'zed_camera_link',
                '--child-frame-id', 'zed_right_camera_optical_frame',
            ],
        ),
    ])
