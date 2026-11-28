"""
Full R2 perception pipeline.

Brings up:
  1. r2_localization_node   reads map -> imu TF from LiDAR SLAM, publishes /r2/pose, /r2/map_pose
  2. lidar_preprocess_node  /livox/lidar -> /r2/lidar/preprocessed
  3. r1_localization_node   finds R1 in the preprocessed cloud
  4. kfs_camera_node        YOLO + tracker + authenticity vote -> /kfs/detections
  5. kfs_fusion_node        camera + LiDAR + pose -> forest grid / arena status

Needs the Livox driver and a SLAM node (publishing map -> imu) running separately.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_SHARE = get_package_share_directory('r2')


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('playing_as',    default_value='Red',     description="'Red' or 'Blue'"),
        DeclareLaunchArgument('starting_zone', default_value='Default', description="'Default' or 'Arena'"),
        DeclareLaunchArgument('robot_facing_spearhead', default_value='true'),
        DeclareLaunchArgument('in_arena',      default_value='false'),
        DeclareLaunchArgument('weights_dir',   default_value=os.path.join(_SHARE, 'weights')),
        DeclareLaunchArgument('calib_json',  default_value=os.path.join(_SHARE, 'config', 'calib.json'),
                              description='Camera-LiDAR extrinsics (direct_visual_lidar_calibration output)'),
        DeclareLaunchArgument('camera_yaml', default_value=os.path.join(_SHARE, 'config', 'camera_calibration.yaml'),
                              description='Camera intrinsics (ROS camera_calibration YAML)'),

        Node(
            package='r2', executable='r2_localization_node', name='r2_localization_node',
            output='screen',
            parameters=[{
                'starting_zone':          LaunchConfiguration('starting_zone'),
                'use_world_map':          True,
                'robot_facing_spearhead': LaunchConfiguration('robot_facing_spearhead'),
                'playing_as':             LaunchConfiguration('playing_as'),
            }],
        ),

        Node(
            package='r2', executable='lidar_preprocess_node', name='lidar_preprocess_node',
            output='screen',
            parameters=[{'input_topic': '/livox/lidar', 'output_topic': '/r2/lidar/preprocessed'}],
        ),

        Node(
            package='r2', executable='r1_localization_node', name='r1_localization_node',
            output='screen',
        ),

        Node(
            package='r2', executable='kfs_camera_node', name='kfs_camera_node',
            output='screen',
            parameters=[{
                'main_model': [LaunchConfiguration('weights_dir'), '/main.engine'],
                'auth_model': [LaunchConfiguration('weights_dir'), '/authenticity.engine'],
            }],
        ),

        Node(
            package='r2', executable='kfs_fusion_node', name='kfs_fusion_node',
            output='screen',
            parameters=[{
                'calib_json':      LaunchConfiguration('calib_json'),
                'camera_yaml':     LaunchConfiguration('camera_yaml'),
                'in_arena':        LaunchConfiguration('in_arena'),
                'tuning_on_arena': False,
                'debug_image':     True,
            }],
        ),
    ])
