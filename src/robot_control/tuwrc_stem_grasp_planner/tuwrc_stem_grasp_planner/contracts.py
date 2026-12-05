"""Pure validation shared by client and server; no motion side effects."""
import math
import numpy as np
from scipy.spatial.transform import Rotation


def validate_target(target, mode, now_sec, allow_hardware=False, max_age=3.0):
    if mode not in ('plan', 'mock', 'hardware'):
        raise ValueError('mode must be plan, mock, or hardware')
    if not target.header.frame_id or not target.target_id or not target.source_id:
        raise ValueError('Target needs frame, ID, and source provenance')
    if not 0 < target.confidence <= 1 or not 0 < target.stem_diameter_m < .020:
        raise ValueError('Invalid confidence or stem diameter')
    if not 0 < target.jaw_opening_m <= .017 or target.stem_diameter_m > 2*target.jaw_opening_m:
        raise ValueError('Invalid per-jaw opening or stem too large')
    if not target.grasp_poses or len(target.grasp_poses) != len(target.pregrasp_poses):
        raise ValueError('Grasp and pregrasp pose arrays must match')
    if len(target.grasp_poses) > 24:
        raise ValueError('Too many grasp orientations (maximum 24)')
    tangent = np.array([target.stem_tangent.x, target.stem_tangent.y, target.stem_tangent.z])
    if not np.isfinite(tangent).all() or abs(np.linalg.norm(tangent)-1) > .01:
        raise ValueError('Stem tangent must be a unit vector')
    for grasp, pre in zip(target.grasp_poses, target.pregrasp_poses):
        for p in (grasp, pre, target.node_pose):
            values = [p.position.x, p.position.y, p.position.z,
                      p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]
            if not all(math.isfinite(v) for v in values) or abs(np.linalg.norm(values[3:])-1) > .01:
                raise ValueError('Pose must contain finite values and a unit quaternion')
        delta = np.array([grasp.position.x-pre.position.x, grasp.position.y-pre.position.y,
                          grasp.position.z-pre.position.z])
        if not .015 <= np.linalg.norm(delta) <= .150:
            raise ValueError('Pregrasp distance must be 15–150 mm')
        q = lambda p: [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]
        rotation = Rotation.from_quat(q(grasp))
        if np.dot(delta/np.linalg.norm(delta), rotation.as_matrix()[:, 2]) < .99:
            raise ValueError('Pregrasp must lie behind TCP along its approach Z axis')
        if (rotation.inv()*Rotation.from_quat(q(pre))).magnitude() > .01:
            raise ValueError('Final approach must preserve grasp orientation')
        if abs(np.dot(tangent, rotation.as_matrix()[:, 1])) < .95:
            raise ValueError('TCP Y must follow the stem so the jaws close across it')
        position = lambda p: np.array([p.position.x, p.position.y, p.position.z])
        if np.linalg.norm(position(grasp)-position(target.grasp_poses[0])) > .001:
            raise ValueError('Alternative orientations must share one grasp centre')
        below = np.dot(position(target.node_pose)-position(grasp), tangent)
        if not .005 <= below <= .080:
            raise ValueError('Grasp must lie 5–80 mm below the supplied node along the stem')
    if mode == 'hardware':
        if not allow_hardware:
            raise ValueError('Hardware execution is disabled on this server')
        if target.replay or not target.registration_verified:
            raise ValueError('Hardware requires a live, registered target; recorded PLY is mock-only')
        capture = target.header.stamp.sec + target.header.stamp.nanosec*1e-9
        if not 0 <= now_sec-capture <= max_age:
            raise ValueError('Target is stale or future-dated')
