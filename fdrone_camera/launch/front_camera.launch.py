from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    package_dir = Path(
        get_package_share_directory('fdrone_camera')
    )

    ipm_config = package_dir / 'config' / 'ipm.yaml'

    test_image = package_dir / 'test_data' / 'checkerboard_distorted.png'

    camera_calibration = package_dir / 'test_data' / 'camera_calibration.yaml'

    camera_node = Node(
        package='image_publisher',
        executable='image_publisher_node',
        name='camera_source',
        namespace='front_camera',
        output='screen',

        arguments=[str(test_image)],

        parameters=[{
            'publish_rate': 10.0,
            'camera_info_url': camera_calibration.as_uri()
        }]
    )

    rectify_node = Node(
        package='image_proc',
        executable='rectify_node',
        name='rectify_node',
        namespace='front_camera',
        output='screen',

        remappings=[
            ('image', 'image_raw')
        ]
    )

    ipm_node = Node(
        package='fdrone_camera',
        executable='ipm_node',
        name='ipm_node',
        namespace='front_camera',
        output='screen',

        parameters=[str(ipm_config)]
    )

    return LaunchDescription([
        camera_node,
        rectify_node,
        ipm_node
    ])