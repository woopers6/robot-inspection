"""Read and write a recorded cloud session, with no ROS and no SDK.

A session is what the robot saw, on disk, in a form anything can open:

    session/
      meta.json        what produced it, and with what settings
      index.jsonl      one line per frame: time, robot pose, byte range
      points.f32       every frame's points, appended, raw float32
      accumulated.ply  written at the end - open this in CloudCompare
      test change

Two files rather than one per frame because a mission is thousands of
frames, and because both are append-only: a session killed with Ctrl-C
loses at most the frame being written, and everything before it still
opens. The PLY is a convenience built from the same data, so deleting it
costs nothing.

Points are stored as five float32 columns - x, y, z, camera, ray - which
is exactly what the depth publisher puts on the wire. Keeping ``ray``
means a replay can show the difference between something the cameras saw
and a direction they merely proved was empty, which is most of what makes
open ground work and is invisible in a plain xyz cloud.
"""
import json
import struct

import numpy as np

COLUMNS = ('x', 'y', 'z', 'camera', 'ray')
POINT_BYTES = 4 * len(COLUMNS)


def voxel_downsample(points, voxel_size):
    """One point per occupied voxel, keeping the first seen in each.

    This is what makes a session sparse enough to keep. A mission is
    thousands of frames of tens of thousands of points; almost all of it
    is the same surfaces seen again from a step further on. Hashing to an
    integer voxel key and taking uniques collapses that without changing
    the shape of anything.
    """
    points = np.asarray(points, dtype=np.float32)
    if points.size == 0 or voxel_size <= 0.0:
        return points
    keys = np.floor(points[:, :3] / float(voxel_size)).astype(np.int64)
    # One int64 per voxel instead of a 3-column unique: same result, and it
    # keeps the sort on a flat array. The offset avoids negative-coordinate
    # keys colliding with positive ones.
    packed = (
        (keys[:, 0] + (1 << 20)) * (1 << 42)
        + (keys[:, 1] + (1 << 20)) * (1 << 21)
        + (keys[:, 2] + (1 << 20))
    )
    _, first = np.unique(packed, return_index=True)
    return points[np.sort(first)]


def write_ply(path, points, colors=None):
    """Binary little-endian PLY: CloudCompare, MeshLab, Blender, Open3D.

    Binary rather than ASCII because a million points is 25 MB one way and
    upwards of 60 MB the other, and nothing reads the ASCII faster.
    """
    points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    header = [
        'ply',
        'format binary_little_endian 1.0',
        f'element vertex {len(points)}',
        'property float x',
        'property float y',
        'property float z',
    ]
    if colors is not None:
        colors = np.asarray(colors, dtype=np.uint8).reshape(-1, 3)
        if len(colors) != len(points):
            raise ValueError('colors and points must be the same length')
        header += [
            'property uchar red',
            'property uchar green',
            'property uchar blue',
        ]
    header += ['end_header']

    with open(path, 'wb') as handle:
        handle.write(('\n'.join(header) + '\n').encode('ascii'))
        if colors is None:
            handle.write(points.astype('<f4').tobytes())
            return
        for point, color in zip(points, colors):
            handle.write(struct.pack('<fffBBB', *point, *color))


def height_colors(points, low=None, high=None):
    """Colour by height, which is what reads best in a still image.

    A cloud coloured by camera shows you the extrinsics are right; a cloud
    coloured by height shows you the site. This is the second one.
    """
    points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    if points.size == 0:
        return np.zeros((0, 3), dtype=np.uint8)
    z = points[:, 2]
    low = float(np.percentile(z, 2)) if low is None else float(low)
    high = float(np.percentile(z, 98)) if high is None else float(high)
    span = max(high - low, 1e-6)
    t = np.clip((z - low) / span, 0.0, 1.0)
    # Deep blue -> teal -> sand -> white. Reads on a projector, and stays
    # legible printed in greyscale because lightness rises monotonically.
    stops = np.array([
        [0.11, 0.16, 0.36],
        [0.13, 0.45, 0.53],
        [0.55, 0.66, 0.45],
        [0.90, 0.84, 0.66],
        [1.00, 0.99, 0.96],
    ])
    position = t * (len(stops) - 1)
    index = np.clip(position.astype(int), 0, len(stops) - 2)
    frac = (position - index)[:, None]
    rgb = stops[index] * (1 - frac) + stops[index + 1] * frac
    return (rgb * 255).astype(np.uint8)


class SessionWriter:
    """Append frames to a session directory."""

    def __init__(self, directory, meta=None):
        self.directory = directory
        self.points_path = f'{directory}/points.f32'
        self.index_path = f'{directory}/index.jsonl'
        self.offset = 0
        self.frames = 0
        self._points = open(self.points_path, 'wb')
        self._index = open(self.index_path, 'w', encoding='utf-8')
        with open(f'{directory}/meta.json', 'w', encoding='utf-8') as handle:
            json.dump(meta or {}, handle, indent=2, sort_keys=True)

    def add_frame(self, points, stamp, pose=None):
        """Append one frame. ``points`` is (N, 5); ``pose`` is (x, y, yaw)."""
        points = np.asarray(points, dtype=np.float32).reshape(-1, len(COLUMNS))
        self._points.write(points.astype('<f4').tobytes())
        entry = {
            'frame': self.frames,
            'stamp': stamp,
            'offset': self.offset,
            'count': len(points),
        }
        if pose is not None:
            entry['pose'] = {
                'x': float(pose[0]), 'y': float(pose[1]), 'yaw': float(pose[2]),
            }
        self._index.write(json.dumps(entry) + '\n')
        self._index.flush()
        self.offset += len(points) * POINT_BYTES
        self.frames += 1
        return entry

    def flush(self):
        self._points.flush()

    def close(self):
        self._points.close()
        self._index.close()


class SessionReader:
    """Read a session back, one frame at a time or all at once."""

    def __init__(self, directory):
        self.directory = directory
        with open(f'{directory}/index.jsonl', encoding='utf-8') as handle:
            self.index = [json.loads(line) for line in handle if line.strip()]
        try:
            with open(f'{directory}/meta.json', encoding='utf-8') as handle:
                self.meta = json.load(handle)
        except OSError:
            self.meta = {}

    def __len__(self):
        return len(self.index)

    def frame(self, number):
        """Points of one frame as an (N, 5) array."""
        entry = self.index[number]
        with open(f'{self.directory}/points.f32', 'rb') as handle:
            handle.seek(entry['offset'])
            raw = handle.read(entry['count'] * POINT_BYTES)
        return np.frombuffer(raw, dtype='<f4').reshape(-1, len(COLUMNS))

    def frames(self, step=1):
        for number in range(0, len(self.index), step):
            yield self.index[number], self.frame(number)

    def trajectory(self):
        """Where the robot was, per frame that recorded a pose."""
        poses = [e['pose'] for e in self.index if 'pose' in e]
        if not poses:
            return np.zeros((0, 3), dtype=np.float32)
        return np.array(
            [[p['x'], p['y'], p['yaw']] for p in poses], dtype=np.float32)

    def accumulate(self, voxel_size=0.05, obstacles_only=True, step=1):
        """Merge every frame into one cloud, deduplicated by voxel."""
        kept = []
        for _, points in self.frames(step=step):
            if obstacles_only and len(points):
                points = points[points[:, 4] < 0.5]
            if len(points):
                kept.append(points)
        if not kept:
            return np.zeros((0, len(COLUMNS)), dtype=np.float32)
        return voxel_downsample(np.vstack(kept), voxel_size)
