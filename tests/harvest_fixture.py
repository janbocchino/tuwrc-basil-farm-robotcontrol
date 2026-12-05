"""Synthetic thin-leaf RGB-D fixture, not a model of measured basil plants."""
import numpy as np
from scipy.spatial.transform import Rotation


def plant_geometry(contact, rotation, leaf_half_width=.0006):
    angle, height = np.meshgrid(np.linspace(0, 2*np.pi, 40, endpoint=False), np.arange(-.070, .096, .0003))
    stem = np.column_stack((.0015*np.cos(angle).ravel(), height.ravel(), .0015*np.sin(angle).ravel()))
    parts = [stem]
    for level in (-.005, .055):
        z, x = np.meshgrid(np.arange(.002, .045, .00025), np.linspace(-leaf_half_width, leaf_half_width, 11))
        leaf = np.column_stack((x.ravel(), np.full(x.size, level), z.ravel()))
        parts.extend([leaf, leaf*[1, 1, -1]])
    local = np.vstack(parts)
    return local@rotation.T+contact, np.tile([.25, .75, .15], (len(local), 1))


def camera_at(contact):
    from tuwrc_stem_targets.geometry import grasp_rotation, unit
    origin = np.asarray(contact)+[0, .25, .035]
    rotation = grasp_rotation([0, 0, 1], unit(np.asarray(contact)+[0, 0, .015]-origin))@np.diag([-1, -1, 1])
    transform = np.eye(4); transform[:3, :3] = rotation; transform[:3, 3] = origin
    return transform


def render(xyz, colors, transform, size=480, focal=420):
    camera = (xyz-transform[:3, 3])@transform[:3, :3]
    k = np.array([[focal, 0, size/2], [0, focal, size/2], [0, 0, 1.]])
    uv = np.rint(camera[:, :2]/camera[:, 2, None]*focal+size/2).astype(int)
    valid = (camera[:, 2] > .1) & np.all((uv >= 0) & (uv < size), axis=1)
    uv, camera, colors = uv[valid], camera[valid], colors[valid]
    order = np.argsort(camera[:, 2]); uv, camera, colors = uv[order], camera[order], colors[order]
    key = uv[:, 1]*size+uv[:, 0]; _, index = np.unique(key, return_index=True)
    depth = np.zeros((size, size), dtype=np.float32); rgb = np.zeros((size, size, 3), dtype=np.uint8)
    uv, camera, colors = uv[index], camera[index], colors[index]
    depth[uv[:, 1], uv[:, 0]] = camera[:, 2]
    rgb[uv[:, 1], uv[:, 0]] = (colors*255).astype(np.uint8)
    return depth, rgb, k
