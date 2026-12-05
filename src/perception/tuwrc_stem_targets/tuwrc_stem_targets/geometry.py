"""Tool-frame construction and observed-cloud jaw clearance."""
import numpy as np
from scipy.spatial.transform import Rotation


def unit(vector):
    v = np.asarray(vector, dtype=float)
    if v.shape != (3,) or not np.isfinite(v).all() or np.linalg.norm(v) < 1e-9:
        raise ValueError('Expected finite nonzero 3-vector')
    return v / np.linalg.norm(v)


def pose(position, rotation):
    return {'position': np.asarray(position).tolist(),
            'orientation_xyzw': Rotation.from_matrix(rotation).as_quat().tolist()}


def grasp_rotation(tangent, approach):
    """TCP Z approaches the plant; X closes jaws; Y follows the stem."""
    z = unit(approach)
    y = unit(np.asarray(tangent) - z * np.dot(tangent, z))
    x = unit(np.cross(y, z))
    return np.column_stack((x, np.cross(z, x), z))


def contact_to_tip(contact_position, rotation, depth=0.015):
    """The tip extends `depth` past the stem along TCP +Z."""
    if not np.isfinite(depth) or not 0 < depth < .05:
        raise ValueError('Contact depth must be in (0, 0.05) metres')
    return np.asarray(contact_position) + np.asarray(rotation)[:, 2]*depth


def jaw_collision(xyz, point, rotation, opening, margin=0.0015):
    """Swept jaw boxes from current v2.1 URDF; full robot checked in MoveIt.

    Jaw centre is 50 mm behind TCP and 6 mm outside joint displacement.
    8x22x100 mm box per jaw; `opening` is joint 6 per-jaw travel.
    """
    local = (xyz - point) @ rotation
    half = np.array([0.004, 0.011, 0.050]) + margin
    for sign in (-1, 1):
        centre = np.array([sign * (opening + 0.006), 0, -0.050])
        if np.any(np.all(np.abs(local-centre) <= half, axis=1)):
            return True
    return False


def transform_pose(value, matrix):
    rotation = Rotation.from_quat(value['orientation_xyzw']).as_matrix()
    return pose(np.asarray(matrix)[:3, :3] @ value['position'] + np.asarray(matrix)[:3, 3],
                np.asarray(matrix)[:3, :3] @ rotation)


def validate_transform(matrix):
    m = np.asarray(matrix, dtype=float)
    if (m.shape != (4, 4) or not np.isfinite(m).all()
            or not np.allclose(m[3], [0, 0, 0, 1])
            or not np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(m[:3, :3]), 1, atol=1e-6)):
        raise ValueError('Expected a rigid 4x4 transform')
    return m
