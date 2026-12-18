"""Demo of the EKF self-localization on a recorded bag of the real robot p1a.

Plays config/rosbag/p1a_2026-12-11_16-12-37_jpeg90, includes ekf_and_map.launch.py (ekf2D with
config/selfloc/ekf2d.yml and the marker map server with config/marker_server/playground-180x300.yml) and starts rviz
(config/rviz/default.rviz), all in the namespace p1a and on the bag time (use_sim_time).

  ros2 launch tuw_selfloc_ekf2d demo.launch.py
  ros2 launch tuw_selfloc_ekf2d demo.launch.py rate:=0.5
  ros2 launch tuw_selfloc_ekf2d demo.launch.py bag:=/path/to/other_bag
  ros2 launch tuw_selfloc_ekf2d demo.launch.py params_file:=/path/to/ekf2d.yml initial_x:=0.5

The bag holds the detected markers (p1a/marker, played on p1a/marker/detection), odometry and the camera transform (p1a/tf, p1a/tf_static)
and the camera image as jpeg (p1a/camera/image_raw/compressed); no aruco tracker is needed.
tf and tf_static are relative topics in the namespace (p1a/tf, p1a/tf_static), as in the bag.
"""

import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = 'tuw_selfloc_ekf2d'
DEFAULT_BAG = 'p1a_2026-12-11_16-12-37_jpeg90'

# /tf and /tf_static into the namespace: <namespace>/tf, <namespace>/tf_static
TF_REMAPPINGS = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

SHARE = get_package_share_path(PACKAGE)

# launch arguments
namespace_arg = DeclareLaunchArgument(
    'namespace', default_value='p1a',
    description='namespace of ekf2D, rviz and the bag topics')
bag_arg = DeclareLaunchArgument(
    'bag', default_value=os.path.join(SHARE, 'config', 'rosbag', DEFAULT_BAG),
    description='bag to play (folder with metadata.yaml)')
rate_arg = DeclareLaunchArgument(
    'rate', default_value='1.0',
    description='playback speed of the bag')
delay_arg = DeclareLaunchArgument(
    'delay', default_value='2.0',
    description='[s] wait before the bag is played, so ekf2D and rviz are up')
markers_file_arg = DeclareLaunchArgument(
    'markers_file', default_value=os.path.join(SHARE, 'config', 'marker_server', 'playground-180x300.yml'),
    description='markers file published by marker_server on marker/map')
params_file_arg = DeclareLaunchArgument(
    'params_file', default_value=os.path.join(SHARE, 'config', 'selfloc', 'ekf2d.yml'),
    description='parameter file of ekf2D')
rviz_arg = DeclareLaunchArgument(
    'rviz', default_value='true', choices=['true', 'false'],
    description='start rviz')
rviz_config_arg = DeclareLaunchArgument(
    'rviz_config', default_value=os.path.join(SHARE, 'config', 'rviz', 'default.rviz'),
    description='rviz config file')
initial_x_arg = DeclareLaunchArgument(
    'initial_x', default_value='',
    description='[m] initial pose of the filter, empty = value of params_file')
initial_y_arg = DeclareLaunchArgument(
    'initial_y', default_value='',
    description='[m] initial pose of the filter, empty = value of params_file')
initial_yaw_arg = DeclareLaunchArgument(
    'initial_yaw', default_value='',
    description='[rad] initial pose of the filter, empty = value of params_file')


def launch_setup(context):
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    bag = LaunchConfiguration('bag').perform(context)
    rate = LaunchConfiguration('rate').perform(context)
    rviz_config = LaunchConfiguration('rviz_config').perform(context)

    if not os.path.isfile(os.path.join(bag, 'metadata.yaml')):
        raise RuntimeError(f'no bag (folder with metadata.yaml) at {bag}')

    # ekf2D and marker_server, the launch arguments are passed on unchanged
    ekf_and_map = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(SHARE, 'launch', 'ekf_and_map.launch.py')),
        launch_arguments={
            'namespace': namespace,
            'use_sim_time': 'true',
            'markers_file': LaunchConfiguration('markers_file'),
            'params_file': LaunchConfiguration('params_file'),
            'initial_x': LaunchConfiguration('initial_x'),
            'initial_y': LaunchConfiguration('initial_y'),
            'initial_yaw': LaunchConfiguration('initial_yaw'),
        }.items())

    # same remappings as imr_bringup rviz.launch.py, so the rviz tools (2D Pose Estimate, ...) stay in the namespace
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        namespace=namespace,
        arguments=['-d', rviz_config, '-t', '{NAMESPACE} - {CONFIG_PATH}/{CONFIG_FILENAME} - RViz2'],
        output='screen',
        remappings=TF_REMAPPINGS + [
            ('/camera_info', 'camera_info'),
            ('/camera/camera_info', 'camera/camera_info'),
            ('/goal_pose', 'goal_pose'),
            ('/clicked_point', 'clicked_point'),
            ('/initialpose', 'initialpose')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')))

    # The bag topics are recorded with the namespace p1a (/p1a/tf, /p1a/marker, ...). For another namespace
    # they are remapped. The detections were recorded on marker, ekf2D reads them on marker/detection.
    # The real robot publishes no /clock, so the player publishes it from the bag time.
    play = ['ros2', 'bag', 'play', bag, '--rate', rate, '--clock', '--remap', f'/p1a/marker:=/{namespace}/marker/detection']
    if namespace != 'p1a':
        play += [f'/p1a/{t}:=/{namespace}/{t}' for t in (
            'tf', 'tf_static', 'aruco_detections', 'robot_description',
            'camera/camera_info', 'camera/image_raw/compressed')]
    player = ExecuteProcess(cmd=play, output='screen')

    return [
        ekf_and_map,
        rviz,
        # give ekf2D and rviz time to subscribe, so the first markers and tf_static are not missed
        TimerAction(period=float(LaunchConfiguration('delay').perform(context)), actions=[player]),
    ]


def generate_launch_description():
    return LaunchDescription([
        namespace_arg,
        bag_arg,
        rate_arg,
        delay_arg,
        markers_file_arg,
        params_file_arg,
        rviz_arg,
        rviz_config_arg,
        initial_x_arg,
        initial_y_arg,
        initial_yaw_arg,
        OpaqueFunction(function=launch_setup),
    ])
