from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    adapters_share = get_package_share_directory('adapters_pkg')
    fusion_share = get_package_share_directory('fusion_pkg')

    adapter_params = os.path.join(adapters_share, 'config', 'adapters.qos.yaml')
    fusion_params = os.path.join(fusion_share, 'config', 'fusion.yaml')

    lidar_adapter = Node(
        package='adapters_pkg',
        executable='cones_to_posearray',
        name='cones_to_posearray',
        parameters=[adapter_params]
    )
    colorizer = Node(
        package='adapters_pkg',
        executable='colorize_cones',
        name='colorize_cones',
        parameters=[os.path.join(adapters_share, 'config', 'colorizer.yaml')]
    )

    fusion = Node(
        package='fusion_pkg',
        executable='fusion_node',
        name='fusion_node',
        parameters=[fusion_params, {'prefer_param_centers': True}]
    )

    return LaunchDescription([lidar_adapter, colorizer, fusion])
