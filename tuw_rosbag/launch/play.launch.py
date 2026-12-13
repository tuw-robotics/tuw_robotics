"""Play a rosbag from tuw_rosbag/rosbag.

  ros2 launch tuw_rosbag play.launch.py                            # newest bag
  ros2 launch tuw_rosbag play.launch.py bag:=p1a_2026-12-10_15-00-00
  ros2 launch tuw_rosbag play.launch.py rate:=0.5 loop:=true

Start the other nodes with use_sim_time:=true. Bags from the simulation contain /clock,
bags from a real robot do not: for those the player publishes /clock from the bag time
(clock:=auto, default; clock:=true / false forces it on / off).
"""

import os
import sys

import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from bag_dir import default_bag_dir, latest_bag  # noqa: E402


def bag_has_clock(bag):
    """True if the bag's metadata.yaml lists a /clock topic."""
    try:
        with open(os.path.join(bag, 'metadata.yaml')) as f:
            info = yaml.safe_load(f)['rosbag2_bagfile_information']
        return any(t['topic_metadata']['name'] == '/clock' for t in info['topics_with_message_count'])
    except (OSError, KeyError, TypeError, yaml.YAMLError):
        return False


def launch_setup(context):
    bag_dir = LaunchConfiguration('bag_dir').perform(context)
    bag = LaunchConfiguration('bag').perform(context)
    rate = LaunchConfiguration('rate').perform(context)
    loop = LaunchConfiguration('loop').perform(context).lower() in ('true', '1')
    clock = LaunchConfiguration('clock').perform(context).lower()

    if not bag:
        bag = latest_bag(bag_dir)
        if bag is None:
            raise RuntimeError('no bag found in ' + bag_dir)
    elif not os.path.isabs(bag):
        bag = os.path.join(bag_dir, bag)

    cmd = ['ros2', 'bag', 'play', bag, '--rate', rate]
    if loop:
        cmd.append('--loop')
    publish_clock = clock in ('true', '1') or (clock == 'auto' and not bag_has_clock(bag))
    if publish_clock:
        cmd.append('--clock')

    return [
        LogInfo(msg='playing ' + bag + (' (publishing /clock from the bag time)' if publish_clock else '')),
        ExecuteProcess(cmd=cmd, output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag_dir', default_value=default_bag_dir(),
                              description='folder with the bags'),
        DeclareLaunchArgument('bag', default_value='',
                              description='bag name in bag_dir or absolute path, default newest bag'),
        DeclareLaunchArgument('rate', default_value='1.0', description='playback rate'),
        DeclareLaunchArgument('loop', default_value='false', description='loop playback'),
        DeclareLaunchArgument('clock', default_value='auto', choices=['auto', 'true', 'false'],
                              description='publish /clock from the bag time, auto: only if the bag has no /clock'),
        OpaqueFunction(function=launch_setup),
    ])
