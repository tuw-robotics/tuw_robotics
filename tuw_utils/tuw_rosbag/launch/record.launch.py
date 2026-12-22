"""Record a rosbag into tuw_rosbag/rosbag.

  ros2 launch tuw_rosbag record.launch.py                       # topic set 'default' of /p1a
  ros2 launch tuw_rosbag record.launch.py topic_set:=camera     # TOPICS_CAMERA
  ros2 launch tuw_rosbag record.launch.py topic_set:=marker_camera   # TOPICS_MARKER_CAMERA
  ros2 launch tuw_rosbag record.launch.py topic_set:=top_cam    # TOPICS_TOP_CAM, no namespace
  ros2 launch tuw_rosbag record.launch.py topic_set:=top_cam_raw   # TOPICS_TOP_CAM_RAW, lossless
  ros2 launch tuw_rosbag record.launch.py topic_set:=robot_playground namespace:=p1y   # TOPICS_ROBOT_PLAYGROUND
  ros2 launch tuw_rosbag record.launch.py namespace:=p2a
  ros2 launch tuw_rosbag record.launch.py all:=true             # every topic

Topics without a leading '/' are taken relative to the namespace, '/clock' stays global.
"""

import os
import sys
from datetime import datetime

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from bag_dir import default_bag_dir  # noqa: E402

TOPICS_MARKER_CAMERA = [
    '/clock',
    'tf', 'tf_static',
    'robot_description',
    'camera/image_raw', 'camera/camera_info',
    'ground_truth/pose',
    'marker/detection',
]

TOPICS_CAMERA = [
    '/clock',
    'tf', 'tf_static',
    'robot_description',
    'camera/image_raw', 'camera/camera_info',
    'ground_truth/pose',
]

# real robot on the playground: raw camera image, odometry, commands, the marker map and
# the live detector and EKF output. No /clock, the real robot has none.
TOPICS_ROBOT_PLAYGROUND = [
    'tf', 'tf_static',
    'robot_description',
    'camera/image_raw',
    'camera/camera_info',
    'joint_states',
    'diff_drive_controller/odom',
    'cmd_vel',
    'marker/map',
    'marker/detection',
    'pose',
]

# top camera, runs without a namespace. 4K images: only the compressed image (jpeg, lossy), a raw mono8 one has about 8 MB
TOPICS_TOP_CAM = [
    '/camera/image/compressed', '/camera/camera_info',
]

# top camera with the raw image: lossless, but about 8 MB per image
TOPICS_TOP_CAM_RAW = [
    '/camera/image', '/camera/camera_info',
]

# values of the launch argument topic_set
TOPIC_SETS = {
    'default': TOPICS_MARKER_CAMERA,
    'marker_camera': TOPICS_MARKER_CAMERA,
    'camera': TOPICS_CAMERA,
    'top_cam': TOPICS_TOP_CAM,
    'top_cam_raw': TOPICS_TOP_CAM_RAW,
    'robot_playground': TOPICS_ROBOT_PLAYGROUND,
}

def launch_setup(context):
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    bag_dir = LaunchConfiguration('bag_dir').perform(context)
    bag_name = LaunchConfiguration('bag_name').perform(context)
    record_all = LaunchConfiguration('all').perform(context).lower() in ('true', '1')
    topics = TOPIC_SETS[LaunchConfiguration('topic_set').perform(context)]

    if not bag_name:
        prefix = namespace.replace('/', '_') or 'bag'
        bag_name = prefix + '_' + datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
    os.makedirs(bag_dir, exist_ok=True)
    output = os.path.join(bag_dir, bag_name)

    cmd = ['ros2', 'bag', 'record', '-o', output]
    if record_all:
        cmd.append('--all-topics')
    else:
        cmd.append('--topics')
        for t in topics:
            cmd.append(t if t.startswith('/') or not namespace else '/' + namespace + '/' + t)

    return [
        LogInfo(msg='recording into ' + output + ': ' + ' '.join(cmd[cmd.index('-o') + 2:])),
        ExecuteProcess(cmd=cmd, output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='p1a',
                              description='namespace of the relative topics'),
        DeclareLaunchArgument('bag_dir', default_value=default_bag_dir(),
                              description='folder the bag is written to'),
        DeclareLaunchArgument('bag_name', default_value='',
                              description='bag name, default <namespace>_<date>_<time>'),
        DeclareLaunchArgument('all', default_value='false',
                              description='record all topics'),
        DeclareLaunchArgument('topic_set', default_value='default',
                              choices=list(TOPIC_SETS),
                              description='topics to record: ' + ', '.join(TOPIC_SETS)),
        OpaqueFunction(function=launch_setup),
    ])
