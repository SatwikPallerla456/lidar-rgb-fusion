from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from os.path import join

def generate_launch_description():
    pkg_share = get_package_share_directory('adapters_pkg')
    adapter_params = join(pkg_share, 'config', 'adapters.qos.yaml')
    color_params  = join(pkg_share, 'config', 'colorizer.yaml')

    env_disable_shm = {'RMW_FASTRTPS_TRANSPORT_SHARED_MEM': '0'}  # quiets SHM port warnings

    return LaunchDescription([
        Node(
            package='adapters_pkg',
            executable='cones_to_posearray',
            name='cones_to_posearray',
            parameters=[adapter_params],
            additional_env=env_disable_shm
        ),
        Node(
            package='adapters_pkg',
            executable='colorize_cones',
            name='colorize_cones',
            parameters=[color_params],
            additional_env=env_disable_shm
        ),
    ])
