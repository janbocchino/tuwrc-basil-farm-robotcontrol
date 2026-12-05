"""PLY loading without Open3D; never infer coordinate frames from XYZ values."""
from __future__ import annotations

import hashlib
from pathlib import Path
import numpy as np

PLY_TYPES = {'char': 'i1', 'uchar': 'u1', 'short': 'i2', 'ushort': 'u2',
             'int': 'i4', 'uint': 'u4', 'float': 'f4', 'double': 'f8',
             'int8': 'i1', 'uint8': 'u1', 'float32': 'f4', 'float64': 'f8'}


def load_ply(path):
    """Return finite Nx3 XYZ and Nx3 RGB; support scalar vertex PLY exports."""
    with Path(path).open('rb') as stream:
        if stream.readline().strip() != b'ply':
            raise ValueError('Not a PLY file')
        properties, vertex_count, fmt, in_vertices = [], None, None, False
        for _ in range(256):
            line = stream.readline().decode('ascii').strip().split()
            if not line:
                raise ValueError('Truncated PLY header')
            if line[0] == 'end_header':
                break
            if line[0] == 'format':
                fmt = line[1]
            elif line[0] == 'element':
                in_vertices = line[1] == 'vertex'
                if in_vertices:
                    vertex_count = int(line[2])
                elif vertex_count is None and int(line[2]) > 0:
                    raise ValueError('Vertices must be the first populated PLY element')
            elif line[0] == 'property' and in_vertices:
                if line[1] == 'list' or line[1] not in PLY_TYPES:
                    raise ValueError('Unsupported vertex property')
                properties.append((line[2], PLY_TYPES[line[1]]))
        else:
            raise ValueError('PLY header is too long')
        if vertex_count is None or vertex_count <= 0:
            raise ValueError('Cloud is empty')
        names = [name for name, _ in properties]
        if not {'x', 'y', 'z'}.issubset(names):
            raise ValueError('PLY needs x, y, z fields')
        if fmt == 'ascii':
            raw = np.loadtxt(stream, max_rows=vertex_count, ndmin=2)
            if raw.shape != (vertex_count, len(names)):
                raise ValueError('PLY vertex count/columns do not match header')
            columns = {name: raw[:, i] for i, name in enumerate(names)}
        elif fmt in ('binary_little_endian', 'binary_big_endian'):
            order = '<' if fmt == 'binary_little_endian' else '>'
            raw = np.fromfile(stream, dtype=np.dtype([(n, order+t) for n, t in properties]),
                              count=vertex_count)
            if len(raw) != vertex_count:
                raise ValueError('Truncated binary PLY')
            columns = {name: raw[name] for name in names}
        else:
            raise ValueError(f'Unsupported PLY format: {fmt}')
    xyz = np.column_stack([columns[n] for n in ('x', 'y', 'z')]).astype(float)
    rgb = np.column_stack([columns.get(n, np.full(len(xyz), 150))
                           for n in ('red', 'green', 'blue')]).astype(float) / 255
    if not np.isfinite(xyz).all() or not np.isfinite(rgb).all():
        raise ValueError('Cloud contains nonfinite coordinates or colours')
    return xyz, np.clip(rgb, 0, 1)


def file_hash(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def voxel_downsample(xyz, rgb, size):
    """Centroids preserve thin objects better than arbitrary voxel samples."""
    _, inverse = np.unique(np.floor(xyz / size).astype(np.int64), axis=0, return_inverse=True)
    count = np.bincount(inverse)
    means = lambda a: np.column_stack([np.bincount(inverse, weights=a[:, i])/count
                                      for i in range(3)])
    return means(xyz), means(rgb)
