"""Livox Mid-360 driver with every node parameter exposed as a launch argument.

    ros2 launch livox_mid360_driver driver_launch.py xfer_format:=0 \
        user_config_path:=/path/to/MID360_config.json

Used by the Docker image; the msg_/rviz_ launch files keep their fixed presets.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# name, type, default, description
ARGS = [
    ('user_config_path', str,
     os.path.join(get_package_share_directory('livox_mid360_driver'), 'config', 'MID360_config.json'),
     'LiDAR json config (network, per-lidar settings)'),
    ('xfer_format', int, '0', '0 - PointCloud2 (PointXYZRTLT), 1 - Livox CustomMsg'),
    ('multi_topic', int, '0', '0 - all LiDARs on one topic, 1 - one topic per LiDAR'),
    ('data_src', int, '0', '0 - raw lidar (only supported source)'),
    ('publish_freq', float, '10.0', 'point cloud publish frequency (Hz), max 100'),
    ('frame_id', str, 'livox_frame', 'frame id of the point clouds'),
    ('imu_frame_id', str, '', 'frame id of the IMU messages, empty - same as frame_id'),
    ('imu_acc_unit', str, 'm/s2', "'m/s2' (REP 103) or 'g' (raw sensor unit)"),
    ('enable_metrics', bool, 'true', 'publish performance metrics on livox/metrics'),
    ('metrics_period', float, '1.0', 'metrics window / publish period (s)'),
    ('min_range', float, '0.1', 'drop points closer than this (m), incl. no-returns; 0 keeps all'),
    ('noise_tag_mask', int, '15', 'drop points with (tag & mask) != 0; 15 = glue + rain/fog/dust, 0 keeps all'),
]


def generate_launch_description():
    declared = [DeclareLaunchArgument(name, default_value=default, description=desc)
                for name, _, default, desc in ARGS]
    params = {name: ParameterValue(LaunchConfiguration(name), value_type=value_type)
              for name, value_type, _, _ in ARGS}

    driver = Node(
        package='livox_mid360_driver',
        executable='livox_mid360_driver_node',
        name='livox_lidar_publisher',
        output='screen',
        parameters=[params],
    )
    return LaunchDescription(declared + [driver])
