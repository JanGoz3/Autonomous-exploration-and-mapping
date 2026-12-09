from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    parameters = [{
        'frame_id': 'base_link',
        'odom_frame_id': 'odom',
        'odom_tf_linear_variance': 0.02,
        'odom_tf_angular_variance': 0.02,  
        'map_frame_id': 'map',
        'use_sim_time': True,
        'subscribe_stereo': True,
        'subscribe_depth': False,
        'subscribe_rgb': False,
        'approx_sync': False,
        'topic_queue_size': 30,
        'sync_queue_size': 30,
        # RTAB-Map core parameters (must be strings)
        'Reg/Force3DoF': 'true',
        'Reg/Strategy': '0',
        'Rtabmap/DetectionRate': '3.0',
        'Rtabmap/LoopThr': '0.15',           # Higher visual similarity bar for repetitive hallways
        'RGBD/LinearUpdate': '0.1',
        'RGBD/AngularUpdate': '0.08',
        'RGBD/OptimizeMaxError': '1.5',      # Reject loop closures that deform the graph
        'RGBD/NeighborLinkRefining': 'true',
        'Mem/ImagePreDecimation': '1',
        'Kp/MaxFeatures': '300',
        'Vis/MaxFeatures': '400',
        'Vis/MaxDepth': '5.0',
        'Vis/MinInliers': '25',              # Require strong geometric match before closing loops
        'Stereo/MaxDisparity': '128.0',
        'Stereo/MaxLevel': '5',
        'Grid/Sensor': '1',
        'Grid/3D': 'true',
        'Grid/DepthDecimation': '3',
        'Grid/NormalsSegmentation': 'false',
        'Grid/MaxGroundHeight': '0.05',
        'Grid/MaxObstacleHeight': '0.8',
        'Grid/NoiseFilteringRadius': '0.15',
        'Grid/NoiseFilteringMinNeighbors': '5',
        'Grid/RangeMax': '4.5',
        'Grid/RayTracing': 'true',
        'GridGlobal/ProbHit': '0.7',
        'GridGlobal/ProbMiss': '0.3',
        'GridGlobal/FootprintRadius': '0.2'
    }]

    remappings = [
        ('left/image_rect', '/zed/zed_node/left/image_rect_color'),
        ('left/camera_info', '/zed/zed_node/left/camera_info'),
        ('right/image_rect', '/zed/zed_node/right/image_rect_color'),
        ('right/camera_info', '/zed/zed_node/right/camera_info'),
    ]

    return LaunchDescription([
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=parameters,
            remappings=remappings,
            arguments=['-d'],
        ),
    ])