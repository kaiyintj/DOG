"""Read the ScanNet++ cameras and mesh vertices used for retrieval scoring."""

from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def read_vertices(path):
    """Read the fixed-width vertex block of the supplied binary PLY meshes."""
    types = {'float': '<f4', 'uchar': 'u1', 'int': '<i4'}
    with Path(path).open('rb') as stream:
        if stream.readline().strip() != b'ply':
            raise ValueError('Not a PLY mesh')
        properties, count, in_vertices = [], None, False
        for raw in stream:
            line = raw.decode('ascii').strip().split()
            if line[:1] == ['format'] and line[1] != 'binary_little_endian':
                raise ValueError('Expected binary_little_endian ScanNet++ mesh')
            if line[:1] == ['element']:
                in_vertices = line[1] == 'vertex'
                if in_vertices:
                    count = int(line[2])
            if line[:1] == ['property'] and in_vertices:
                properties.append((line[2], types[line[1]]))
            if line == ['end_header']:
                break
        data = np.fromfile(stream, dtype=np.dtype(properties), count=count)
    if len(data) != count:
        raise ValueError('Truncated mesh vertices')
    return data


def read_cameras(iphone):
    """Return scan-aligned COLMAP cameras, using world-to-camera qvec/tvec."""
    cameras, frames = {}, {}
    for line in (iphone / 'colmap/cameras.txt').read_text().splitlines():
        if not line.strip() or line.startswith('#'):
            continue
        v = line.split()
        if v[1] != 'OPENCV':
            raise ValueError('This adapter expects the released iPhone OPENCV camera')
        fx, fy, cx, cy, *distortion = map(float, v[4:])
        cameras[int(v[0])] = {
            'width': int(v[2]), 'height': int(v[3]),
            'K': np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]]),
            'distortion': np.asarray(distortion),
        }
    with (iphone / 'colmap/images.txt').open() as stream:
        while True:
            line = stream.readline()
            if not line:
                break
            if not line.strip() or line.startswith('#'):
                continue
            v = line.split()
            stream.readline()  # 2D feature tracks are not semantic inputs.
            frame_id = int(Path(v[9]).stem.split('_')[-1])
            q = list(map(float, v[1:5]))
            frames[frame_id] = {
                'camera': cameras[int(v[8])],
                'rotation': Rotation.from_quat([*q[1:], q[0]]).as_matrix(),
                'translation': np.asarray(v[5:8], dtype=float),
            }
    return frames
