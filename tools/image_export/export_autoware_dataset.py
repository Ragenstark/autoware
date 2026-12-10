#!/usr/bin/env python3
"""Export fixed-length six-camera clips from an Autoware ROS 2 MCAP bag."""

import argparse
import bisect
import heapq
import json
import shutil
import struct
import subprocess
import tempfile
import threading
from concurrent.futures import ThreadPoolExecutor
from itertools import groupby
from pathlib import Path
from queue import Empty, Full, Queue

import cv2
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import rosbag2_py
import yaml
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation

CAMERAS = {
    '/sensor/camera_fl/distorted/raw_bayer': 'camera_cross_left_120fov',
    '/sensor/camera_f/distorted/raw_bayer': 'camera_front_wide_120fov',
    '/sensor/camera_fr/distorted/raw_bayer': 'camera_cross_right_120fov',
    '/sensor/camera_bl/distorted/raw_bayer': 'camera_rear_left_120fov',
    '/sensor/camera_br/distorted/raw_bayer': 'camera_rear_right_120fov',
    '/sensor/camera_fz/distorted/raw_bayer': 'camera_front_tele_60fov',
}
BAYER_TO_BGR = {
    b'bayer_bggr8': cv2.COLOR_BayerBGGR2BGR,
    b'bayer_gbrg8': cv2.COLOR_BayerGBRG2BGR,
    b'bayer_grbg8': cv2.COLOR_BayerGRBG2BGR,
    b'bayer_rggb8': cv2.COLOR_BayerRGGB2BGR,
}
ODOMETRY_TOPIC = '/localization/kinematic_state'
NANOSECONDS = 1_000_000_000
MICROSECONDS = 1_000_000


def header_stamp(data):
    # Both supported message types begin with a std_msgs/Header in CDR.
    if len(data) < 12 or data[:2] != b'\x00\x01':
        raise ValueError(f'Expected little-endian ROS 2 CDR, got {data[:4].hex()}')
    seconds, nanos = struct.unpack_from('<iI', data, 4)
    if nanos >= NANOSECONDS:
        raise ValueError(f'Invalid ROS header nanoseconds: {nanos}')
    return seconds * NANOSECONDS + nanos


def read_bayer(data):
    # RawImage starts with sensor_msgs/Image. CDR strings include their terminator.
    frame_length = struct.unpack_from('<I', data, 12)[0]
    offset = (16 + frame_length + 3) & ~3
    height, width, encoding_length = struct.unpack_from('<III', data, offset)
    encoding_start = offset + 12
    encoding_end = encoding_start + encoding_length
    encoding = data[encoding_start:encoding_end - 1]
    if encoding not in BAYER_TO_BGR:
        raise ValueError(f'Expected an 8-bit Bayer image, got {encoding!r}')
    offset = (encoding_end + 1 + 3) & ~3  # Skip is_bigendian, a uint8.
    step, length = struct.unpack_from('<II', data, offset)
    offset += 8
    if not width or not height or width > step or length != height * step or offset + length > len(data):
        raise ValueError(f'Invalid Bayer buffer: {width=} {height=} {step=} {length=}')
    pixels = np.frombuffer(data, np.uint8, count=length, offset=offset).reshape(height, step)
    return pixels[:, :width], BAYER_TO_BGR[encoding]


def ordered_packets(reader, first_ns, last_ns, reorder_ns):
    """Stream the requested time range in sensor order with bounded look-ahead."""
    pending = []
    newest = first_ns
    last_emitted = first_ns
    serial = 0
    while reader.has_next():
        topic, data, bag_ns = reader.read_next()
        stamp = header_stamp(data)
        newest = max(newest, stamp)
        if first_ns <= stamp < last_ns:
            if stamp < last_emitted:
                raise ValueError(f'{topic}: late acquisition timestamp {stamp}. Try increasing --reorder-ms.')
            heapq.heappush(pending, (stamp, serial, topic, bag_ns, data))
            serial += 1
        watermark = newest - reorder_ns
        while pending and pending[0][0] <= watermark:
            last_emitted, _, name, received, payload = heapq.heappop(pending)
            yield last_emitted, name, received, payload
        if watermark >= last_ns:
            break
    while pending:
        stamp, _, name, received, payload = heapq.heappop(pending)
        yield stamp, name, received, payload


def ffmpeg_command(output, width, height, fps, use_nvenc):
    args = [
        'ffmpeg', '-hide_banner', '-loglevel', 'error', '-nostdin', '-n',
        '-f', 'rawvideo', '-pixel_format', 'yuv420p', '-video_size', f'{width}x{height}',
        '-framerate', str(fps), '-i', 'pipe:0', '-an', '-filter_threads', '1',
    ]
    if use_nvenc:
        args += ['-c:v', 'h264_nvenc', '-preset', 'p4', '-tune', 'hq', '-rc', 'vbr', '-cq', '19', '-b:v', '0']
    else:
        args += ['-c:v', 'libx264', '-preset', 'veryfast', '-crf', '19', '-threads', '2']
    return args + [
        '-maxrate', '24M', '-bufsize', '48M', '-g', str(2 * fps), '-bf', '0',
        '-pix_fmt', 'yuv420p', '-colorspace', 'smpte170m', '-color_range', 'tv',
        '-movflags', '+faststart', str(output),
    ]


def encode_camera(inbox, cancelled, output, fps, use_nvenc):
    stamps = []
    encoder = None
    try:
        while not cancelled.is_set():
            try:
                packet = inbox.get(timeout=0.25)
            except Empty:
                continue
            if packet is None:
                break
            stamp, bag_ns, data = packet
            if stamps and stamp <= stamps[-1][0]:
                raise ValueError(f'{output.stem}: non-increasing acquisition timestamps')
            pixels, conversion = read_bayer(data)
            if encoder is None:
                height, width = pixels.shape
                if height % 2 or width % 2:
                    raise ValueError(f'{output.stem}: YUV420 needs even image dimensions')
                bgr = np.empty((height, width, 3), np.uint8)
                yuv = np.empty((height * 3 // 2, width), np.uint8)
                encoder = subprocess.Popen(
                    ffmpeg_command(output, width, height, fps, use_nvenc), stdin=subprocess.PIPE,
                )
            if pixels.shape != (height, width):
                raise ValueError(f'{output.stem}: image dimensions changed during the clip')
            cv2.cvtColor(pixels, conversion, dst=bgr)
            cv2.cvtColor(bgr, cv2.COLOR_BGR2YUV_I420, dst=yuv)
            encoder.stdin.write(memoryview(yuv).cast('B'))
            stamps.append((stamp, bag_ns))
        if cancelled.is_set():
            return None
        if encoder is None:
            raise ValueError(f'{output.stem}: no images in the clip')
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError(f'{output.stem}: FFmpeg exited with {encoder.returncode}')
        return np.asarray(stamps, dtype=np.int64)
    finally:
        if encoder is not None and encoder.poll() is None:
            encoder.kill()
            encoder.wait()


def enqueue(inbox, worker, packet):
    while True:
        if worker.done():
            worker.result()
            raise RuntimeError('Video encoder exited before the clip ended')
        try:
            inbox.put(packet, timeout=0.25)
            return
        except Full:
            continue


def write_parquet(path, stamps, origin, topic, values, **metadata):
    relative = (stamps[:, 0] - origin) // 1_000
    if np.any(np.diff(relative) <= 0):
        raise ValueError(f'{path.name}: timestamps must increase at microsecond precision')
    table = pa.table({
        'timestamp': relative,
        'timestamp_ns': stamps[:, 0],
        'bag_timestamp_ns': stamps[:, 1],
        **values,
    }).replace_schema_metadata({
        'timestamp': 'Microseconds relative to clip_origin_timestamp_ns',
        'timestamp_ns': 'Original ROS message header nanoseconds',
        'bag_timestamp_ns': 'ROS bag receipt nanoseconds',
        'clip_origin_timestamp_ns': str(origin),
        'source_topic': topic,
        **metadata,
    })
    pq.write_table(table, path, compression='zstd')
    return relative


def read_odometry(data):
    odom = deserialize_message(data, Odometry)
    pos = odom.pose.pose.position
    quat = odom.pose.pose.orientation
    twist = odom.twist.twist
    return (
        (pos.x, pos.y, pos.z), (quat.x, quat.y, quat.z, quat.w),
        (twist.linear.x, twist.linear.y, twist.linear.z), twist.angular.z,
        odom.header.frame_id, odom.child_frame_id,
    )


def export_odometry(clip, origin, odometry):
    if len(odometry) < 2:
        raise ValueError(f'{clip.name}: two distinct odometry timestamps are required')
    position, attitude, linear_child, yaw_rate, frames, children = zip(*odometry.values())
    if len(set(frames)) != 1 or len(set(children)) != 1:
        raise ValueError(f'{clip.name}: odometry frame IDs changed during the clip')
    stamps = np.asarray(list(odometry), dtype=np.int64)
    t = (stamps[:, 0] - origin) / NANOSECONDS
    linear_child = np.asarray(linear_child)
    velocity = Rotation.from_quat(attitude).apply(linear_child)
    lo = np.maximum(t[0], t - 0.1)
    hi = np.minimum(t[-1], t + 0.1)
    before = np.column_stack([np.interp(lo, t, axis) for axis in velocity.T])
    after = np.column_stack([np.interp(hi, t, axis) for axis in velocity.T])
    acceleration = (after - before) / (hi - lo)[:, None]
    speed = linear_child[:, 0]
    curvature = np.divide(yaw_rate, speed, out=np.zeros_like(speed), where=np.abs(speed) >= 0.1)
    values = dict(zip(('x', 'y', 'z'), np.asarray(position).T))
    values.update(zip(('qx', 'qy', 'qz', 'qw'), np.asarray(attitude).T))
    values.update(zip(('vx', 'vy', 'vz'), velocity.T))
    values.update(zip(('ax', 'ay', 'az'), acceleration.T))
    values['curvature'] = curvature
    return write_parquet(
        clip / 'egomotion.parquet', stamps, origin, ODOMETRY_TOPIC, values,
        frame_id=frames[0], child_frame_id=children[0],
        velocity='Twist linear velocity rotated to the pose frame',
        acceleration='Finite difference of velocity over a centered 0.2 s window',
        curvature='Body yaw rate divided by forward speed. Zero at |speed| < 0.1 m/s.',
    )


def verify_video(path, frames, fps):
    output = subprocess.check_output([
        'ffprobe', '-v', 'error', '-select_streams', 'v:0', '-count_packets',
        '-show_entries', 'stream=codec_name,avg_frame_rate,nb_frames,nb_read_packets',
        '-of', 'json', str(path),
    ])
    stream = json.loads(output)['streams'][0]
    if (stream['codec_name'] != 'h264' or stream['avg_frame_rate'] != f'{fps}/1'
            or int(stream['nb_frames']) != frames or int(stream['nb_read_packets']) != frames):
        raise ValueError(f'{path.name}: unexpected encoded stream {stream}')


def inference_samples(clip_id, cameras, ego):
    history = 300_000
    first = max(max(times[0] for times in cameras) + history, ego[0] + 1_900_000)
    last = min(min(times[-1] for times in cameras), ego[-1] - 6_400_000)
    start = ((int(first) + MICROSECONDS - 1) // MICROSECONDS) * MICROSECONDS
    anchors = []
    for t0 in range(start, int(last) + 1, MICROSECONDS):
        for times in cameras:
            indices = [bisect.bisect_right(times, t0 - offset) - 1 for offset in range(history, -1, -100_000)]
            if indices[0] < 0 or len(set(indices)) != 4:
                break
        else:
            anchors.append({'clip_id': clip_id, 't0_us': t0})
    return anchors


def export_clip(clip, packets, origin, args):
    pending_odom = {}
    cancelled = threading.Event()
    queues = {topic: Queue(maxsize=6) for topic in CAMERAS}
    with ThreadPoolExecutor(max_workers=len(CAMERAS)) as workers:
        jobs = {
            topic: workers.submit(encode_camera, queues[topic], cancelled, clip / f'{name}.mp4',
                                  args.fps, index < args.nvenc_jobs)
            for index, (topic, name) in enumerate(CAMERAS.items())
        }
        try:
            for stamp, topic, bag_ns, data in packets:
                if topic == ODOMETRY_TOPIC:
                    pending_odom[stamp] = (bag_ns, read_odometry(data))
                else:
                    enqueue(queues[topic], jobs[topic], (stamp, bag_ns, data))
            for topic, job in jobs.items():
                enqueue(queues[topic], job, None)
            camera_stamps = {topic: job.result() for topic, job in jobs.items()}
        finally:
            cancelled.set()
    required_frames = args.fps * args.clip_seconds
    camera_times = []
    for topic, name in CAMERAS.items():
        stamps = camera_stamps[topic]
        if len(stamps) != required_frames:
            raise ValueError(f'{clip.name}/{name}: found {len(stamps)} frames, expected {required_frames} '
                             f'for {args.clip_seconds} seconds at {args.fps} FPS')
        verify_video(clip / f'{name}.mp4', required_frames, args.fps)
        camera_times.append(write_parquet(
            clip / f'{name}.timestamps.parquet', stamps, origin, topic,
            {'frame_index': np.arange(len(stamps), dtype=np.int64)},
            frame_index='Zero-based MP4 frame number',
        ))
    odometry = {(stamp, bag_ns): row for stamp, (bag_ns, row) in pending_odom.items()}
    ego_times = export_odometry(clip, origin, odometry)
    samples = inference_samples(clip.name, camera_times, ego_times)
    print(f'{clip.name}: {required_frames} frames per camera, {len(ego_times)} odometry rows, '
          f'{len(samples)} inference samples', flush=True)
    return samples


def export_dataset(args):
    bag = args.bag.resolve()
    destination = args.output.resolve()
    if args.output.is_symlink() or destination.exists():
        raise FileExistsError(f'Output already exists: {args.output}')
    if not destination.parent.is_dir():
        raise ValueError(f'Output parent directory does not exist: {destination.parent}')
    if bag in destination.parents:
        raise ValueError('Choose an output path outside the input bag directory')
    metadata = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if metadata['storage_identifier'] != 'mcap':
        raise ValueError('Input must be a ROS 2 MCAP bag directory')
    bag_start = metadata['starting_time']['nanoseconds_since_epoch']
    bag_duration = metadata['duration']['nanoseconds']
    clip_duration = args.clip_seconds * NANOSECONDS
    start = bag_start + args.trim_start * NANOSECONDS
    stop = start + args.num_clips * clip_duration
    if stop > bag_start + bag_duration:
        raise ValueError(f'Requested range exceeds the recording duration of {bag_duration / NANOSECONDS:.3f}s')
    print(f'Bag duration {bag_duration / NANOSECONDS:.3f}s. Exporting '
          f'{args.num_clips} clips from {args.trim_start}s to {(stop - bag_start) / NANOSECONDS:g}s.', flush=True)

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    try:
        types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
        required_types = dict.fromkeys(CAMERAS, 'safead_ros2_msgs/msg/RawImage')
        required_types[ODOMETRY_TOPIC] = 'nav_msgs/msg/Odometry'
        for name, message_type in required_types.items():
            if types.get(name) != message_type:
                raise ValueError(f'{name}: expected {message_type}, found {types.get(name)}')
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(required_types)))
        cv2.setNumThreads(1)
        with tempfile.TemporaryDirectory(prefix='.autoware-export-', dir=destination.parent) as temp:
            root = Path(temp) / 'dataset'
            clips = root / 'clips'
            clips.mkdir(parents=True)
            packets = ordered_packets(reader, start, stop, args.reorder_ms * 1_000_000)
            groups = groupby(packets, key=lambda packet: (packet[0] - start) // clip_duration)
            index = []
            completed = 0
            for clip_number, clip_packets in groups:
                if clip_number != completed:
                    raise ValueError(f'No input data for clip_{completed + 1:06d}')
                clip_path = clips / f'clip_{clip_number + 1:06d}'
                clip_path.mkdir()
                index.extend(export_clip(clip_path, clip_packets, start + clip_number * clip_duration, args))
                completed += 1
            if completed != args.num_clips:
                raise ValueError(f'Exported {completed} of {args.num_clips} requested clips')
            (root / 'inference_samples.json').write_text(json.dumps(index, indent=2) + '\n')
            if destination.exists() or destination.is_symlink():
                raise FileExistsError(f'Output appeared during export: {destination}')
            root.rename(destination)
    finally:
        reader.close()
    print(f'Exported {destination}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path, help='ROS 2 MCAP bag directory containing metadata.yaml')
    parser.add_argument('output', type=Path, help='new dataset directory with an existing parent directory')
    parser.add_argument('--trim-start', type=int, default=6, help='seconds to skip from the bag start (default: 6)')
    parser.add_argument('--clip-seconds', type=int, default=20, help='length of each clip in seconds (default: 20)')
    parser.add_argument('--num-clips', type=int, default=6, help='number of successive clips (default: 6)')
    parser.add_argument('--fps', type=int, default=20, help='recorded camera frame rate (default: 20)')
    parser.add_argument('--nvenc-jobs', type=int, choices=range(len(CAMERAS) + 1), default=0,
                        help='camera encoders using NVIDIA NVENC. Remaining cameras use libx264 (default: 0)')
    parser.add_argument('--reorder-ms', type=int, default=250,
                        help='sensor timestamp reordering window in milliseconds (default: 250)')
    args = parser.parse_args()
    if min(args.clip_seconds, args.num_clips, args.fps) <= 0 or min(args.trim_start, args.reorder_ms) < 0:
        parser.error('clip length, clip count and FPS must be positive. Trim and reorder window must be nonnegative.')
    for tool in ('ffmpeg', 'ffprobe'):
        if not shutil.which(tool):
            parser.error(f'{tool} is required on PATH')
    try:
        export_dataset(args)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        parser.exit(1, f'Export failed: {error}\n')


if __name__ == '__main__':
    main()
