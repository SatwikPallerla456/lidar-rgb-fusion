#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node

def generate_launch_description():
    use_caminfo_fix = LaunchConfiguration('use_caminfo_fix')
    roi_half  = LaunchConfiguration('roi_half')
    min_pixels = LaunchConfiguration('min_pixels')
    s_min = LaunchConfiguration('s_min')
    v_min = LaunchConfiguration('v_min')
    ci_topic = LaunchConfiguration('ci_topic')

    return LaunchDescription([
        # ---- args ----
        DeclareLaunchArgument('use_caminfo_fix', default_value='false'),
        DeclareLaunchArgument('roi_half',        default_value='26'),
        DeclareLaunchArgument('min_pixels',      default_value='12'),
        DeclareLaunchArgument('s_min',           default_value='80'),
        DeclareLaunchArgument('v_min',           default_value='40'),
        DeclareLaunchArgument('ci_topic',        default_value='/front_camera_rgb/camera_info'),

        # ---- (optional) camera_info fixer ----
        Node(
            package='adapters_pkg',
            executable='camera_info_fix',
            name='camera_info_fix',
            output='screen',
            parameters=[{
                'in_topic': ci_topic,                          # your current CI
                'out_topic': '/front_camera_rgb/camera_info_fixed',
                'src_width': 1920,
                'src_height': 1080,
                'auto_swap_principal': True,
                'force_swap_principal': False,
            }],
            condition=IfCondition(use_caminfo_fix),            # <-- proper condition
        ),

        # ---- lidar → PoseArray ----
        Node(
            package='adapters_pkg',
            executable='cones_to_posearray',
            name='cones_to_posearray',
            output='screen',
            parameters=[{
                'input_topic': '/carmaker/Pandar40p/cone_detections',
                'output_topic': '/cones/poses',
                'frame_id': 'Cam_F',
            }],
        ),

        # ---- colorizer ----
        # NOTE: If you enable use_caminfo_fix, also launch with:
        #       ci_topic:=/front_camera_rgb/camera_info_fixed
        Node(
            package='adapters_pkg',
            executable='colorize_cones',
            name='colorize_cones',
            output='screen',
            parameters=[{
                'img': '/front_camera_rgb/image_raw',
                'ci':  ci_topic,
                'cones': '/cones/poses',
                'pub_topic': '/camera_cones_coloured',
                'roi_half': roi_half,
                'min_pixels': min_pixels,
                's_min': s_min,
                'v_min': v_min,
                # HSV bands (OpenCV hue 0–179)
                'h_blue_min': 100, 'h_blue_max': 140,
                'h_yel_min':   18, 'h_yel_max':   38,
                'h_org_min':    5, 'h_org_max':   17,
                'pixel_v_offset': 0,
            }],
        ),

        # ---- fusion ----
        Node(
            package='fusion_pkg',
            executable='fusion_node',
            name='fusion_node',
            output='screen',
            parameters=[{
                'poses_topic': '/cones/poses',
                'camera_cones_topic': '/camera_cones_coloured',
                'output_topic': '/fused/cones',
                'queue_size': 20,
                'sync_slop': 0.15,
            }],
        ),
    ])
