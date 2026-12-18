"""Helpers shared by record.launch.py and play.launch.py."""

import os


def default_bag_dir():
    """Folder rosbag/ of the tuw_rosbag source package.

    With colcon --symlink-install the installed launch file is a symlink into the
    source folder, so resolving it finds the source package. Without symlink-install
    this falls back to share/tuw_rosbag/rosbag in the install space.
    """
    package_dir = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    return os.path.join(package_dir, 'rosbag')


def latest_bag(bag_dir):
    """Newest bag (folder with a metadata.yaml) in bag_dir, or None."""
    if not os.path.isdir(bag_dir):
        return None
    bags = [os.path.join(bag_dir, d) for d in os.listdir(bag_dir)
            if os.path.isfile(os.path.join(bag_dir, d, 'metadata.yaml'))]
    return max(bags, key=os.path.getmtime) if bags else None
