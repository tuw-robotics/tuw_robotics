from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='camera',
            description='Namespace of the camera; the node subscribes to '
                        '<namespace>/image and <namespace>/camera_info'),
        DeclareLaunchArgument(
            'checkerboard_columns', default_value='9',
            description='interior number of column corners'),
        DeclareLaunchArgument(
            'checkerboard_rows', default_value='6',
            description='interior number of row corners'),
        DeclareLaunchArgument(
            'checkerboard_square_size', default_value='0.025',
            description='checkerboard square size [m]'),
        DeclareLaunchArgument(
            'rotate_camera_image_180', default_value='false', choices=['true', 'false'],
            description='Rotate input camera image by 180 deg'),
        DeclareLaunchArgument(
            'show_camera_image', default_value='true', choices=['true', 'false'],
            description='Show the camera image with the detection in an OpenCV window'),
        DeclareLaunchArgument(
            'rviz', default_value='true', choices=['true', 'false'],
            description='Start rviz2 with config/demo.rviz'),

        Node(
            package='tuw_checkerboard',
            executable='checkerboard',
            name='checkerboard',
            namespace=namespace,
            output='screen',
            parameters=[{
                'checkerboard_columns': LaunchConfiguration('checkerboard_columns'),
                'checkerboard_rows': LaunchConfiguration('checkerboard_rows'),
                'checkerboard_square_size': LaunchConfiguration('checkerboard_square_size'),
                'rotate_camera_image_180': LaunchConfiguration('rotate_camera_image_180'),
                'show_camera_image': LaunchConfiguration('show_camera_image'),
                'publish_pose': True,  # shown in rviz
            }]),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', PathJoinSubstitution(
                [FindPackageShare('tuw_checkerboard'), 'config', 'demo.rviz'])],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
