"""
Launch file for map frame correction.

Two options (pick one):

Option A (recommended, simpler): map_frame_corrector node
  - Computes map->odom from glim's TF + EKF's odom->base_link
  - Lightweight, no extra EKF overhead

Option B: robot_localization map-level EKF
  - Full EKF that fuses GLIM pose (XY/yaw) + IMU (pitch/roll/Z)
  - Publishes map->odom directly
  - More filtering but adds latency
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('map_frame_corrector')

    use_ekf_arg = DeclareLaunchArgument(
        'use_ekf', default_value='false',
        description='Use robot_localization EKF for map->odom (true) or lightweight corrector node (false)'
    )

    # Option A: Lightweight corrector node
    corrector_node = Node(
        package='map_frame_corrector',
        executable='map_frame_corrector',
        name='map_frame_corrector',
        parameters=[{
            'glim_map_frame': 'glim_map',
            'corrected_map_frame': 'map',
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'rate': 50.0,
        }],
        output='screen',
    )

    # Option B: robot_localization map-level EKF
    ekf_map_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_map',
        parameters=[os.path.join(pkg_dir, 'config', 'ekf_map.yaml')],
        output='screen',
    )

    return LaunchDescription([
        use_ekf_arg,
        # Uncomment ONE of these:
        corrector_node,      # Option A: lightweight TF corrector
        # ekf_map_node,      # Option B: full EKF for map->odom
    ])
