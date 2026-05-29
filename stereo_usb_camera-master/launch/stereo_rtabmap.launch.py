import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    intrinsics_path = '/home/elf/binocular_camera_solution/save_img/20260524-115409/intrinsics.yml'
    extrinsics_path = '/home/elf/binocular_camera_solution/save_img/20260524-115409/extrinsics.yml'

    rtabmap_launch_path = os.path.join(
        get_package_share_directory('rtabmap_launch'),
        'launch', 'rtabmap.launch.py'
    )

    rtabmap_args = (
        '--Rtabmap/DetectionRate 0 '
        '--RGBD/LoopClosureReextractFeatures false '
        '--Mem/RehearsalSimilarity 1.0 '
        '--Stereo/DenseStrategy 1 '
        '--StereoSGBM/MinDisparity 0 '
        '--StereoSGBM/NumDisparities 64 '
        '--StereoSGBM/BlockSize 9 '
        '--StereoSGBM/P1 2000 '
        '--StereoSGBM/P2 8000 '
        '--StereoSGBM/Disp12MaxDiff 1 '
        '--StereoSGBM/PreFilterCap 63 '
        '--StereoSGBM/UniquenessRatio 12 '
        '--StereoSGBM/SpeckleWindowSize 150 '
        '--StereoSGBM/SpeckleRange 12 '
        '--Grid/RangeMin 0.3 '
        '--Grid/RangeMax 3.0 '
        '--Grid/NoiseFilteringRadius 0.15 '
        '--Grid/NoiseFilteringMinNeighbors 2 '
        '--Grid/MinGroundHeight -0.5 '
        '--Grid/MaxGroundHeight 0.5 '
    )

    return LaunchDescription([
        DeclareLaunchArgument('camera_device', default_value='/dev/video41'),
        DeclareLaunchArgument('fps', default_value='30.0'),
        DeclareLaunchArgument('exposure_auto', default_value='true'),
        DeclareLaunchArgument('exposure_absolute', default_value='400'),

        Node(
            package='stereo_usb_camera', executable='stereo_camera_publisher',
            name='stereo_camera_publisher',
            output='screen',
            parameters=[{
                'camera_device': LaunchConfiguration('camera_device'),
                'intrinsics_path': intrinsics_path,
                'extrinsics_path': extrinsics_path,
                'fps': LaunchConfiguration('fps'),
                'frame_id': 'camera_link',
                'exposure_auto': LaunchConfiguration('exposure_auto'),
                'exposure_absolute': LaunchConfiguration('exposure_absolute'),
            }],
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_camera_transform',
            output='screen',
            arguments=[
                '0', '0', '0',
                '-0.5', '0.5', '-0.5', '0.5',
                'base_link',
                'camera_link'
            ],
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([rtabmap_launch_path]),
            launch_arguments={
                'stereo': 'true',
                'rtabmap_viz': 'false',
                'rviz': 'true',
                'frame_id': 'base_link',
                'odom_frame_id': 'odom',
                'vo_frame_id': 'odom',
                'map_frame_id': 'map',
                'wait_imu_to_init': 'false',
                'approx_sync': 'false',
                'wait_for_transform': '1.0',
                'left_image_topic': '/stereo_camera/left/image_rect',
                'right_image_topic': '/stereo_camera/right/image_rect',
                'left_camera_info_topic': '/stereo_camera/left/camera_info',
                'right_camera_info_topic': '/stereo_camera/right/camera_info',
                'qos_image': '1',
                'qos_camera_info': '1',
                'args': rtabmap_args,
                'odom_args': '',
            }.items(),
        ),
    ])