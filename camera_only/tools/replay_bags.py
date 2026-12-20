"""Extract synchronized camera and motor commands from two ROS1 bag ZIP members."""
import argparse
import bz2
from collections import Counter
import csv
import io
import json
from pathlib import Path
import struct
import zipfile

import cv2
import numpy as np


def uint32(data, offset=0):
    return struct.unpack_from('<I', data, offset)[0]


def bag_time(data):
    sec, nsec = struct.unpack('<II', data)
    return sec * 1000000000 + nsec


def fields(payload):
    fields_out, offset = {}, 0
    while offset < len(payload):
        size = uint32(payload, offset)
        offset += 4
        key, value = payload[offset:offset + size].split(b'=', 1)
        fields_out[key] = value
        offset += size
    return fields_out


def records(stream):
    while True:
        size = stream.read(4)
        if not size:
            break
        header = fields(stream.read(uint32(size)))
        size = uint32(stream.read(4))
        data = stream.read(size)
        if len(data) != size:
            raise EOFError('Truncated bag record')
        yield header, data


def image(payload):
    offset = 16 + uint32(payload, 12)
    height, width, enc_size = struct.unpack_from('<III', payload, offset)
    encoding = payload[offset + 12:offset + 12 + enc_size].decode('ascii')
    offset += 13 + enc_size
    step, size = struct.unpack_from('<II', payload, offset)
    if encoding not in ('bgr8', 'rgb8') or size != height * step:
        raise ValueError('Unsupported raw image {}'.format(encoding))
    pixels = np.frombuffer(payload, dtype=np.uint8, offset=offset + 8, count=size)
    frame = pixels.reshape(height, step)[:, :width * 3].reshape(height, width, 3)
    return frame if encoding == 'bgr8' else cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)


def session(stream, root, period):
    if stream.readline() != b'#ROSBAG V2.0\n':
        raise ValueError('Expected ROS1 bag v2')
    images, commands, odom = [], [], []
    counts = Counter()
    connections = {}
    first = None
    due = 0
    root.mkdir(parents=True, exist_ok=True)
    for outer, chunk in records(stream):
        if outer[b'op'] != b'\x05':
            continue
        compression = outer[b'compression']
        if compression == b'bz2':
            chunk = bz2.decompress(chunk)
        elif compression != b'none':
            raise ValueError('Unsupported compression {}'.format(compression))
        for hdr, data in records(io.BytesIO(chunk)):
            op = hdr[b'op']
            if op == b'\x07':
                connections[uint32(hdr[b'conn'])] = hdr[b'topic'].decode()
                continue
            if op != b'\x02':
                continue
            topic = connections[uint32(hdr[b'conn'])]
            t = bag_time(hdr[b'time'])
            counts[topic] += 1
            if topic == '/cmd_vel':
                values = struct.unpack('<6d', data)
                commands.append((t, values[0], values[5]))
            elif topic == '/csi_cam_0/image_raw':
                if first is None:
                    first = due = t
                if t >= due:
                    name = '{:05}.jpg'.format(len(images))
                    if not cv2.imwrite(str(root / name), image(data), [cv2.IMWRITE_JPEG_QUALITY, 94]):
                        raise IOError(name)
                    images.append((t, (t - first) / 1e9, name))
                    due = first + (((t - first) // period) + 1) * period
            elif topic == '/odom_raw':
                offset = 16 + uint32(data, 12)
                offset += 4 + uint32(data, offset)
                x, y, z, qx, qy, qz, qw = struct.unpack_from('<7d', data, offset)
                odom.append((t, x, y, qz, qw))
    for name, names, rows in (
        ('frames.csv', ('t_ns','t_s','image'), images),
        ('cmd_vel.csv', ('t_ns','linear','angular'), commands),
        ('odom.csv', ('t_ns','x','y','qz','qw'), odom),
    ):
        with (root / name).open('w', newline='') as output:
            writer = csv.writer(output)
            writer.writerow(names)
            writer.writerows(sorted(rows))
    result = dict(topic_counts=counts, sampled_frames=len(images))
    if not images or not commands:
        raise RuntimeError(str(result))
    (root / 'summary.json').write_text(json.dumps(result, indent=2))
    print(root.name, result, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive', type=Path)
    parser.add_argument('root', type=Path)
    parser.add_argument('--hz', type=float, default=5.)
    args = parser.parse_args()
    with zipfile.ZipFile(args.archive) as package:
        for member in sorted(package.namelist()):
            if not member.endswith('/capture.bag'):
                continue
            destination = args.root / Path(member).parent.name
            if (destination / 'summary.json').is_file():
                continue
            print('Reading ' + member, flush=True)
            with package.open(member) as bag:
                session(bag, destination, round(1e9 / args.hz))
