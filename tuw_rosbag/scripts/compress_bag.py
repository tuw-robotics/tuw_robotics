#!/usr/bin/env python3
"""Compress rosbags with zstd (MCAP chunk compression), optionally images as jpeg or png.

The result is still a normal MCAP bag: ros2 bag play / info and play.launch.py read it
directly, nothing has to be unpacked. Bag names without a path are looked up in the
rosbag/ folder of tuw_rosbag.

  ros2 run tuw_rosbag compress_bag.py p1a_2026-12-11_16-12-37            # -> p1a_2026-12-11_16-12-37_zstd
  ros2 run tuw_rosbag compress_bag.py p1a_2026-12-11_16-12-37 --replace  # replaces the original
  ros2 run tuw_rosbag compress_bag.py --all --replace                     # every bag in rosbag/ not compressed yet
  ros2 run tuw_rosbag compress_bag.py <bag> --profile zstd_fast           # faster, slightly larger
  ros2 run tuw_rosbag compress_bag.py <bag> --images jpeg --quality 90    # -> <bag>_jpeg90, lossy
  ros2 run tuw_rosbag compress_bag.py <bag> --images png                  # -> <bag>_png, lossless

--images keep (default) leaves every message unchanged, the bag is lossless.
--images jpeg / png replace every sensor_msgs/Image topic <topic> by a sensor_msgs/CompressedImage
topic <topic>/compressed, as image_transport's compressed plugin publishes it (subscribe with
image_transport "compressed", e.g. aruco_tracker image_sub_compressed:=true). jpeg is lossy.

The new bag is checked (same topics and message counts) before --replace deletes the original.
"""

import argparse
import os
import shutil
import sys
import time

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CompressedImage, Image

# custom_data key in metadata.yaml that marks a bag compressed by this script
MARKER_KEY = 'tuw_rosbag.compression'
# keys of older versions (package imr_rosbag), still recognized as compressed
OLD_MARKER_KEYS = ['imr_rosbag.compression']
PROFILES = ['zstd_small', 'zstd_fast']
IMAGE_MODES = ['keep', 'jpeg', 'png']
IMAGE_TYPE = 'sensor_msgs/msg/Image'
COMPRESSED_TYPE = 'sensor_msgs/msg/CompressedImage'


def default_bag_dir():
    """rosbag/ of the tuw_rosbag source package (see launch/bag_dir.py)."""
    # with --symlink-install the installed script is a symlink into the source folder
    package_dir = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    return os.path.join(package_dir, 'rosbag')


def is_bag(path):
    return os.path.isfile(os.path.join(path, 'metadata.yaml'))


def read_metadata(path):
    return rosbag2_py.Info().read_metadata(path, '')


def compressed_profile(path):
    """Profile this script used on the bag, or None."""
    custom_data = read_metadata(path).custom_data
    for key in [MARKER_KEY] + OLD_MARKER_KEYS:
        if key in custom_data:
            return custom_data[key]
    return None


def dir_size(path):
    return sum(os.path.getsize(os.path.join(root, f)) for root, _, files in os.walk(path) for f in files)


def human(n):
    for unit in ('B', 'KB', 'MB', 'GB', 'TB'):
        if n < 1024 or unit == 'TB':
            return f'{n:.1f} {unit}' if unit != 'B' else f'{n} B'
        n /= 1024


def topic_counts(metadata):
    return {t.topic_metadata.name: t.message_count for t in metadata.topics_with_message_count}


def resolve(bag, bag_dir):
    """Path of a bag given by name (in bag_dir) or by path."""
    for path in (bag, os.path.join(bag_dir, bag)):
        if is_bag(path):
            return os.path.abspath(path.rstrip('/'))
    raise FileNotFoundError(f'no bag (folder with metadata.yaml) found for "{bag}" (also looked in {bag_dir})')


class Progress:
    """Status line: percent of the bag time processed, read data, elapsed and remaining time.

    On a terminal one line is updated in place, otherwise (e.g. piped into a file) a line every 10 %.
    """

    def __init__(self, name, start_ns, duration_ns):
        self.name, self.start_ns, self.duration_ns = name, start_ns, max(duration_ns, 1)
        self.tty = sys.stdout.isatty()
        self.t0 = time.time()
        self.last_print = 0.0
        self.last_step = -1
        self.bytes = 0

    def update(self, stamp_ns, size):
        self.bytes += size
        now = time.time()
        if self.tty and now - self.last_print < 0.2:
            return
        fraction = min(max((stamp_ns - self.start_ns) / self.duration_ns, 0.0), 1.0)
        if not self.tty:
            step = int(fraction * 10)
            if step == self.last_step:
                return
            self.last_step = step
        self.last_print = now
        self.show(fraction, now)

    def show(self, fraction, now, end=''):
        elapsed = now - self.t0
        eta = f', {elapsed / fraction - elapsed:4.0f} s left' if 0.01 < fraction < 1.0 else ''
        line = f'{self.name}: {fraction * 100:5.1f} %  {human(self.bytes):>9} read, {elapsed:4.0f} s{eta}'
        if self.tty:
            print(f'\r\033[K{line}', end=end, flush=True)
        else:
            print(line, flush=True)

    def done(self):
        if self.tty or self.last_step < 10:
            self.show(1.0, time.time(), end='\n')


def image_array(img, channels, dtype=np.uint8):
    """sensor_msgs/Image data as numpy array (h, w[, channels]), row padding (step) removed."""
    itemsize = np.dtype(dtype).itemsize
    a = np.frombuffer(img.data, dtype=np.uint8).reshape(img.height, img.step)
    a = a[:, :img.width * channels * itemsize]
    a = np.ascontiguousarray(a).view(dtype)
    if itemsize > 1 and img.is_bigendian != (sys.byteorder == 'big'):
        a = a.byteswap()
    return a.reshape(img.height, img.width, channels) if channels > 1 else a.reshape(img.height, img.width)


def encode_image(img, mode, quality):
    """sensor_msgs/Image -> sensor_msgs/CompressedImage like image_transport's compressed plugin.

    format is '<encoding>; <jpeg|png> compressed <encoding inside the jpeg/png>', the subscriber
    decodes the jpeg/png and converts it back to <encoding>.
    """
    enc = img.encoding
    if enc in ('mono8', '8UC1'):
        a, enc, target = image_array(img, 1), 'mono8', 'mono8'
    elif enc in ('mono16', '16UC1') and mode == 'png':
        a, enc, target = image_array(img, 1, np.uint16), 'mono16', 'mono16'
    elif enc in ('bgr8', '8UC3'):
        a, enc, target = image_array(img, 3), 'bgr8', 'bgr8'
    elif enc == 'rgb8':
        a, target = cv2.cvtColor(image_array(img, 3), cv2.COLOR_RGB2BGR), 'bgr8'
    elif enc in ('bgra8', 'rgba8'):
        code = {('bgra8', 'jpeg'): cv2.COLOR_BGRA2BGR, ('rgba8', 'jpeg'): cv2.COLOR_RGBA2BGR,
                ('rgba8', 'png'): cv2.COLOR_RGBA2BGRA}.get((enc, mode))
        a = image_array(img, 4)
        a = cv2.cvtColor(a, code) if code is not None else a
        target = 'bgr8' if mode == 'jpeg' else 'bgra8'
    elif enc in ('yuyv', 'yuv422_yuy2', 'uyvy', 'yuv422'):
        code = cv2.COLOR_YUV2BGR_YUYV if enc in ('yuyv', 'yuv422_yuy2') else cv2.COLOR_YUV2BGR_UYVY
        a, enc, target = cv2.cvtColor(image_array(img, 2), code), 'bgr8', 'bgr8'
    else:
        raise ValueError(f'image encoding "{img.encoding}" can not be compressed as {mode}')

    if mode == 'jpeg':
        ok, buf = cv2.imencode('.jpg', a, [cv2.IMWRITE_JPEG_QUALITY, quality])
    else:
        ok, buf = cv2.imencode('.png', a, [cv2.IMWRITE_PNG_COMPRESSION, 3])
    if not ok:
        raise RuntimeError(f'{mode} encoding failed')
    msg = CompressedImage()
    msg.header = img.header
    msg.format = f'{enc}; {mode} compressed {target}'
    msg.data = buf.tobytes()
    return msg


def compress(src, dst, profile, name, images='keep', quality=90):
    """Rewrite src into dst as MCAP with the zstd storage preset, message by message.

    images jpeg / png: every sensor_msgs/Image topic <t> is written as CompressedImage on <t>/compressed.
    Returns the renamed topics {old: new}.
    """
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=src), rosbag2_py.ConverterOptions('', ''))
    metadata = reader.get_metadata()

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=dst, storage_id='mcap', storage_preset_profile=profile,
                                  custom_data={MARKER_KEY: marker(profile, images, quality)}),
        rosbag2_py.ConverterOptions('', ''))
    renamed = {}
    for topic in reader.get_all_topics_and_types():
        if images != 'keep' and topic.type == IMAGE_TYPE:
            renamed[topic.name] = topic.name + '/compressed'
            topic = rosbag2_py.TopicMetadata(0, renamed[topic.name], COMPRESSED_TYPE, topic.serialization_format,
                                             topic.offered_qos_profiles)
        writer.create_topic(topic)

    progress = Progress(name, metadata.starting_time.nanoseconds, metadata.duration.nanoseconds)
    while reader.has_next():
        topic, data, recv_ns, send_ns = reader.read_next_ext()
        progress.update(recv_ns, len(data))
        if topic in renamed:
            compressed = encode_image(deserialize_message(data, Image), images, quality)
            topic, data = renamed[topic], serialize_message(compressed)
        writer.write(topic, data, recv_ns, send_ns)
    del writer  # closes the bag and writes metadata.yaml
    del reader
    progress.done()
    return renamed


def marker(profile, images, quality):
    """Value of MARKER_KEY and bag name suffix, e.g. zstd_small, zstd_small+jpeg90."""
    return profile + {'keep': '', 'jpeg': f'+jpeg{quality}', 'png': '+png'}[images]


def suffix(images, quality):
    return {'keep': '_zstd', 'jpeg': f'_jpeg{quality}', 'png': '_png'}[images]


def verify(src, dst, renamed):
    """Raise if dst does not hold the same topics (after renaming) and message counts as src."""
    a = {renamed.get(t, t): n for t, n in topic_counts(read_metadata(src)).items()}
    b = topic_counts(read_metadata(dst))
    if a != b:
        diff = {t: (a.get(t), b.get(t)) for t in set(a) | set(b) if a.get(t) != b.get(t)}
        raise RuntimeError(f'message counts differ (topic: (original, compressed)): {diff}')
    return sum(a.values())


def process(src, args):
    name = os.path.basename(src)
    profile = compressed_profile(src)
    if profile and not args.force:
        print(f'{name}: already compressed ({profile}), skipped (use --force to redo)')
        return True

    out_dir = os.path.abspath(args.output_dir) if args.output_dir else os.path.dirname(src)
    final = src if args.replace else os.path.join(out_dir, name + suffix(args.images, args.quality))
    if not args.replace and os.path.exists(final):
        print(f'{name}: {final} exists, skipped')
        return False
    # write into a hidden folder next to the target first, so an interrupted run never leaves a half bag
    # under the final name; the bag folder already has its final name, rosbag2 names the .mcap file after it
    tmp_parent = os.path.join(os.path.dirname(final), '.compressing')
    tmp = os.path.join(tmp_parent, os.path.basename(final))
    shutil.rmtree(tmp, ignore_errors=True)
    os.makedirs(tmp_parent, exist_ok=True)

    size_src = dir_size(src)
    print(f'{name}: compressing {human(size_src)} with {marker(args.profile, args.images, args.quality)} ...',
          flush=True)
    t0 = time.time()
    try:
        renamed = compress(src, tmp, args.profile, name, args.images, args.quality)
        n = verify(src, tmp, renamed)
    except Exception as e:  # noqa: BLE001  keep going with the next bag
        shutil.rmtree(tmp_parent, ignore_errors=True)
        print(f'{name}: FAILED, original kept: {e}', file=sys.stderr)
        return False

    size_dst = dir_size(tmp)
    if args.replace:
        mtime = os.path.getmtime(src)
        shutil.rmtree(src)
        os.rename(tmp, final)
        os.utime(final, (mtime, mtime))  # keep the age, play.launch.py picks the newest bag by mtime
    else:
        os.rename(tmp, final)
    shutil.rmtree(tmp_parent, ignore_errors=True)
    print(f'{name}: {human(size_src)} -> {human(size_dst)} ({size_dst / size_src * 100:.0f}%), '
          f'{n} messages checked, {time.time() - t0:.0f} s -> {final}')
    for old, new in renamed.items():
        print(f'  {old} -> {new} ({args.images})')
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bags', nargs='*', help='bag names in --bag-dir or paths to bags')
    parser.add_argument('--all', action='store_true', help='every bag in --bag-dir')
    parser.add_argument('--profile', choices=PROFILES, default='zstd_small',
                        help='zstd_small: smallest file (default), zstd_fast: faster compression')
    parser.add_argument('--images', choices=IMAGE_MODES, default='keep',
                        help='keep: images unchanged, lossless (default); jpeg: lossy, smallest; png: lossless. '
                             'jpeg/png write sensor_msgs/Image topics as CompressedImage on <topic>/compressed')
    parser.add_argument('--quality', type=int, default=90, help='jpeg quality 1..100 (default: %(default)s)')
    parser.add_argument('--replace', action='store_true',
                        help='replace the original after the check, instead of writing <bag>_zstd / _jpeg<q> / _png')
    parser.add_argument('--output-dir', help='folder for the new bag (default: next to the original), not with --replace')
    parser.add_argument('--force', action='store_true', help='also compress bags marked as compressed')
    parser.add_argument('--bag-dir', default=default_bag_dir(), help='folder with the bags (default: %(default)s)')
    args = parser.parse_args()

    if args.replace and args.output_dir:
        parser.error('--output-dir can not be used with --replace')
    if not args.bags and not args.all:
        parser.error('give bag names or --all')
    if not 1 <= args.quality <= 100:
        parser.error('--quality must be in 1..100')

    try:
        if args.all:
            bags = sorted(os.path.join(args.bag_dir, d) for d in os.listdir(args.bag_dir)
                          if is_bag(os.path.join(args.bag_dir, d)))
        else:
            bags = [resolve(b, args.bag_dir) for b in args.bags]
    except (FileNotFoundError, OSError) as e:
        parser.error(str(e))

    ok = all([process(b, args) for b in bags])
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
