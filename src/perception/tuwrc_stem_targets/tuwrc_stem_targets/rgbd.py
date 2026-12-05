"""Pure RGB-D capture functions adapted from the teammate's TSDF script.

No ROS/Open3D imports. Preserve original frames, reject bad camera models,
and keep raw-view union independent of temporal median / TSDF processing.
"""
from __future__ import annotations

from dataclasses import dataclass
import numpy as np
from .geometry import validate_transform


def image_array(message):
    kind, channels = {'16UC1': ('u2', 1), 'mono16': ('u2', 1),
                      '32FC1': ('f4', 1), 'rgb8': ('u1', 3), 'bgr8': ('u1', 3)}.get(
                          message.encoding, (None, None))
    if kind is None:
        raise ValueError(f'Unsupported image encoding {message.encoding}')
    dtype = np.dtype(('>' if message.is_bigendian else '<')+kind)
    row_bytes = message.width*channels*dtype.itemsize
    if message.height <= 0 or message.width <= 0 or message.step < row_bytes:
        raise ValueError('Invalid image dimensions or row stride')
    data = bytes(message.data)
    if len(data) != message.height*message.step:
        raise ValueError('Image buffer does not match dimensions/stride')
    array = np.ndarray((message.height, message.width, channels), dtype=dtype,
                       buffer=data, strides=(message.step, channels*dtype.itemsize, dtype.itemsize)).copy()
    if channels == 1:
        array = array[:, :, 0].astype(np.float32)
        if kind == 'u2':
            array *= .001  # ROS depth convention: 16UC1 mm, 32FC1 m.
        array[~np.isfinite(array) | (array <= 0)] = 0
    elif message.encoding == 'bgr8':
        array = array[:, :, ::-1].copy()
    return array


def camera_matrix(info, shape, frame_id):
    """Require rectified/aligned pinhole geometry; never repair it by resizing."""
    if (info.height, info.width) != tuple(shape) or info.header.frame_id != frame_id:
        raise ValueError('Aligned depth, colour camera model and optical frame must match')
    if any(abs(v) > 1e-8 for v in info.d):
        raise ValueError('Use rectified/aligned topics and a zero-distortion camera model')
    k = np.asarray(info.k, dtype=float).reshape(3, 3)
    if not np.isfinite(k).all() or k[0, 0] <= 0 or k[1, 1] <= 0 or not np.allclose(k[2], [0, 0, 1]):
        raise ValueError('Invalid camera intrinsics')
    return k


def unproject(depth, rgb, k, world_from_camera, limits=(.10, .8)):
    depth, rgb = np.asarray(depth), np.asarray(rgb)
    if rgb.shape != depth.shape+(3,):
        raise ValueError('Depth and colour must already be registered at equal resolution')
    transform = validate_transform(world_from_camera)
    v, u = np.indices(depth.shape)
    valid = np.isfinite(depth) & (depth >= limits[0]) & (depth <= limits[1])
    z = depth[valid]
    xyz = np.column_stack(((u[valid]-k[0, 2])*z/k[0, 0],
                           (v[valid]-k[1, 2])*z/k[1, 1], z))
    return xyz@transform[:3, :3].T+transform[:3, 3], rgb[valid].astype(float)/255


def temporal_median(depths, minimum_fraction=.4, limits=(.10, .8)):
    values = np.asarray(depths, dtype=float).copy()
    if not 0 < minimum_fraction <= 1:
        raise ValueError('minimum_fraction must be in (0, 1]')
    values[(values < limits[0]) | (values > limits[1]) | ~np.isfinite(values)] = np.nan
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        median = np.nanmedian(values, axis=0)
    median[np.isfinite(values).sum(axis=0) < np.ceil(len(values)*minimum_fraction)] = np.nan
    return np.nan_to_num(median, nan=0).astype(np.float32)


def check_motion(transforms, max_translation=.001, max_rotation_rad=.0035):
    from scipy.spatial.transform import Rotation
    matrices = [validate_transform(t) for t in transforms]
    first = matrices[0]
    for t in matrices:
        if (np.linalg.norm(t[:3, 3]-first[:3, 3]) > max_translation
                or Rotation.from_matrix(first[:3, :3].T@t[:3, :3]).magnitude() > max_rotation_rad):
            raise ValueError('Camera moved during capture burst')


def check_depth_stability(frames, max_change=.004, max_changed_fraction=.20):
    """Reject widespread depth changes; this is not full object tracking.

    Only pixels valid throughout the burst are compared. Sparse foreground
    evidence remains in the union rather than being erased by a median.
    """
    stack = np.stack([f.depth for f in frames])
    shared = np.all(np.isfinite(stack) & (stack > .10) & (stack < .8), axis=0)
    if len(frames) < 3 or shared.sum() < 256:
        return 0.
    changed = np.ptp(stack[:, shared], axis=0) > max_change
    fraction = float(np.mean(changed))
    if fraction > max_changed_fraction:
        raise ValueError('Plant/depth changed during capture; settle and rescan')
    return fraction


@dataclass
class Frame:
    depth: np.ndarray
    rgb: np.ndarray
    k: np.ndarray
    world_from_camera: np.ndarray
    depth_stamp_ns: int
    color_stamp_ns: int
    frame_id: str


class ScanAccumulator:
    """Caller serializes operations; scan/station identity cannot be reused accidentally."""
    def __init__(self):
        self.station_id = self.scan_id = None
        self.frames = []
        self.views = 0

    def add(self, station_id, scan_id, frames, not_before_ns, reset=False):
        if not station_id or not scan_id or not frames:
            raise ValueError('Capture needs station ID, scan ID, and frames')
        if any(f.depth_stamp_ns <= not_before_ns or f.color_stamp_ns <= not_before_ns for f in frames):
            raise ValueError('Capture includes stale pre-settle data')
        if any(abs(f.depth_stamp_ns-f.color_stamp_ns) > 15_000_000 for f in frames):
            raise ValueError('Depth/colour timestamp skew exceeds 15 ms')
        if any(b.depth_stamp_ns <= a.depth_stamp_ns for a, b in zip(frames, frames[1:])):
            raise ValueError('Capture frames are not strictly ordered')
        check_motion([f.world_from_camera for f in frames])
        if not reset and (station_id, scan_id) != (self.station_id, self.scan_id):
            raise ValueError('Wrong station/scan identity; start with reset=true')
        retained = [] if reset else self.frames
        if sum(f.depth.nbytes+f.rgb.nbytes for f in retained+list(frames)) > 128*1024*1024:
            raise ValueError('Raw scan exceeds 128 MiB; reduce resolution/frame count')
        # Validate first, then commit; failed bursts leave prior state intact.
        if reset:
            if scan_id == self.scan_id:
                raise ValueError('Reset requires a new scan ID')
            self.frames = []
            self.views = 0
        self.station_id, self.scan_id = station_id, scan_id
        self.frames.extend(frames)
        self.views += 1

    def union(self, roi_min, roi_max):
        parts, colours = [], []
        low, high = np.asarray(roi_min), np.asarray(roi_max)
        if (low.shape != (3,) or high.shape != (3,) or not np.isfinite([low, high]).all()
                or np.any(low >= high)):
            raise ValueError('Invalid plant ROI')
        for frame in self.frames:
            xyz, rgb = unproject(frame.depth, frame.rgb, frame.k, frame.world_from_camera)
            keep = np.all((xyz >= low) & (xyz <= high), axis=1)
            parts.append(xyz[keep]); colours.append(rgb[keep])
        return np.vstack(parts), np.vstack(colours)
