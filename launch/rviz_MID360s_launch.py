import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import launch

################### user configure parameters for ros2 start ###################
xfer_format   = 0    # 0-Pointcloud2(PointXYZRTL), 1-customized pointcloud format
multi_topic   = 0    # 0-All LiDARs share the same topic, 1-One LiDAR one topic
data_src      = 0    # 0-lidar, others-Invalid data src
publish_freq  = 10.0 # freqency of publish, 5.0, 10.0, 20.0, 50.0, etc.
frame_id      = 'livox_frame'
imu_frame_id  = ''         # '' - same as frame_id
imu_acc_unit  = 'm/s2'     # 'm/s2' (REP 103) or 'g' (raw sensor unit)
enable_metrics = True     # publish driver performance metrics on livox/metrics
metrics_period = 1.0      # metrics window / publish period (s)
min_range     = 0.1        # drop points closer than this (m), incl. no-returns; 0 keeps all
noise_tag_mask = 0x0F      # drop points with (tag & mask) != 0 (0x0F glue + rain/fog/dust; 0 keeps all)

cur_path = os.path.split(os.path.realpath(__file__))[0] + '/'
cur_config_path = cur_path + '../config'
rviz_config_path = os.path.join(cur_config_path, 'display_point_cloud.rviz')
user_config_path = os.path.join(cur_config_path, 'MID360s_config.json')
################### user configure parameters for ros2 end #####################

livox_ros2_params = [
    {"xfer_format": xfer_format},
    {"multi_topic": multi_topic},
    {"data_src": data_src},
    {"publish_freq": publish_freq},
    {"frame_id": frame_id},
    {"imu_frame_id": imu_frame_id},
    {"imu_acc_unit": imu_acc_unit},
    {"enable_metrics": enable_metrics},
    {"metrics_period": metrics_period},
    {"min_range": min_range},
    {"noise_tag_mask": noise_tag_mask},
    {"user_config_path": user_config_path},
]


def generate_launch_description():
    livox_driver = Node(
        package='livox_mid360_driver',
        executable='livox_mid360_driver_node',
        name='livox_lidar_publisher',
        output='screen',
        parameters=livox_ros2_params
        )

    livox_rviz = Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['--display-config', rviz_config_path]
        )

    return LaunchDescription([
        livox_driver,
        livox_rviz,
        # launch.actions.RegisterEventHandler(
        #     event_handler=launch.event_handlers.OnProcessExit(
        #         target_action=livox_rviz,
        #         on_exit=[
        #             launch.actions.EmitEvent(event=launch.events.Shutdown()),
        #         ]
        #     )
        # )
    ])
