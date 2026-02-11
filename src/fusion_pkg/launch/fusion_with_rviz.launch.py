from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Tunables
    roi_half    = LaunchConfiguration('roi_half', default='24')
    min_pixels  = LaunchConfiguration('min_pixels', default='30')

    # RViz config with Fixed Frame = Cam_F and displays added
    rviz_cfg = os.path.join(
        get_package_share_directory('fusion_pkg'),
        'rviz',
        'msc_cones_camf.rviz',
    )

    return LaunchDescription([
        # Optional: silence Fast-DDS SHM warnings for your shell
        SetEnvironmentVariable('RMW_FASTRTPS_TRANSPORT_SHARED_MEM', '0'),

        DeclareLaunchArgument('roi_half', default_value='24'),
        DeclareLaunchArgument('min_pixels', default_value='30'),

        # 1) Lidar detections → PoseArray
        Node(
            package='adapters_pkg',
            executable='cones_to_posearray',
            name='cones_to_posearray',
            output='screen',
            parameters=[{
                'input_topic': '/carmaker/Pandar40p/cone_detections',
                # frame is published by the node (Cam_F); no param needed here
            }],
        ),

        # 2) Colorize cones with camera
        Node(
            package='adapters_pkg',
            executable='colorize_cones',
            name='colorize_cones',
            output='screen',
            parameters=[{
                'roi_half': roi_half,
                'min_pixels': min_pixels,
                # node subscribes to /front_camera_rgb/image_raw and /front_camera_rgb/camera_info
            }],
        ),

        # 3) Fuse streams
        Node(
            package='fusion_pkg',
            executable='fusion_node',
            name='fusion_node',
            output='screen',
        ),

        # 4) Markers publisher → /viz/{poses,camera_cones,fused_cones}
        Node(
            package='adapters_pkg',
            executable='cones_markers',
            name='cones_markers',
            output='screen',
            parameters=[{
                'frame_id': 'Cam_F',          # RViz fixed frame we’ll use
                'sphere_scale': 0.35,         # blue/yellow/orange cone spheres
                'big_orange_scale': 0.55,     # large orange cones
                'pose_scale': 0.20,           # lidar pose arrows
                'transient_qos': True,        # latched so RViz sees last markers
            }],
        ),

        # 5) RViz pre-wired (no manual clicking needed)
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_cfg],
        ),
    ])