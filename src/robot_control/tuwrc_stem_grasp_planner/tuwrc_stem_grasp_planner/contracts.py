"""Pure validation shared by client and server; no motion side effects."""
import math
import numpy as np
from scipy.spatial.transform import Rotation


def validate_capture_response(capture, station_id, scan_id, view_count, not_before_ns, now_ns, mode):
    if not capture.success:
        raise ValueError('Capture failed: '+capture.message)
    if (capture.station_id != station_id or capture.scan_id != scan_id
            or capture.view_count != view_count or capture.simulated != (mode == 'mock')):
        raise ValueError('Capture identity, view count, or simulation mode mismatch')
    stamp = capture.cloud.header.stamp
    observed_ns = stamp.sec*1_000_000_000+stamp.nanosec
    if capture.cloud.header.frame_id != 'world' or not not_before_ns < observed_ns <= now_ns+50_000_000:
        raise ValueError('Capture is stale, future-dated, or not world-registered')
    if not all(math.isfinite(e) for e in (capture.depth_error_bound_m, capture.registration_error_bound_m)):
        raise ValueError('Nonfinite capture error bound')
    if mode == 'hardware' and (not capture.registration_verified or min(capture.depth_error_bound_m, capture.registration_error_bound_m) < 0):
        raise ValueError('Camera registration/error readiness is not established')


def validate_target(target, mode, now_sec, allow_hardware=False, max_age=3.0):
    if mode not in ('plan', 'mock', 'hardware'):
        raise ValueError('mode must be plan, mock, or hardware')
    if not target.header.frame_id or not target.target_id or not target.source_id or not target.scan_id or not target.station_id:
        raise ValueError('Target needs frame, ID, and source provenance')
    if not 0 < target.confidence <= 1 or not 0 < target.stem_diameter_m < .020:
        raise ValueError('Invalid confidence or stem diameter')
    if not 0 < target.jaw_opening_m <= .017 or target.stem_diameter_m > 2*target.jaw_opening_m:
        raise ValueError('Invalid per-jaw opening or stem too large')
    if target.selection_rule != 'above_second_node_v1' or not target.top_observed:
        raise ValueError('Above-second-node rule and observed top are required')
    if not 0 <= target.position_uncertainty_m < .0025:
        raise ValueError('Position uncertainty must be below half the 5 mm clearance')
    if not math.isclose(target.above_node_clearance_m, .005, abs_tol=1e-6):
        raise ValueError('This task requires 5 mm above N2')
    if not math.isclose(target.grasp_contact_depth_m, .015, abs_tol=1e-6):
        raise ValueError('This task requires 15 mm behind the tips')
    if not target.grasp_poses or len(target.grasp_poses) != len(target.pregrasp_poses) or len(target.contact_poses) != len(target.grasp_poses):
        raise ValueError('Grasp and pregrasp pose arrays must match')
    if len(target.grasp_poses) > 24:
        raise ValueError('Too many grasp orientations (maximum 24)')
    tangent = np.array([target.stem_tangent.x, target.stem_tangent.y, target.stem_tangent.z])
    if not np.isfinite(tangent).all() or abs(np.linalg.norm(tangent)-1) > .01:
        raise ValueError('Stem tangent must be a unit vector')
    for grasp, pre, contact in zip(target.grasp_poses, target.pregrasp_poses, target.contact_poses):
        for p in (grasp, pre, contact, target.node_pose, target.first_node_pose, target.cut_pose):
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
        if np.linalg.norm(position(contact)-position(target.contact_poses[0])) > .001:
            raise ValueError('Alternative orientations must share one grasp centre')
        expected_contact = position(grasp)-rotation.as_matrix()[:, 2]*target.grasp_contact_depth_m
        if (rotation.inv()*Rotation.from_quat(q(contact))).magnitude() > .001:
            raise ValueError('Contact frame must have the tip frame orientation')
        if np.linalg.norm(expected_contact-position(contact)) > .0001:
            raise ValueError('Tip/contact transform does not match the 15 mm grip depth')
        if np.linalg.norm(position(contact)-position(target.cut_pose)) > .001:
            raise ValueError('Contact zone must coincide with the selected cutting point')
        above = np.dot(position(target.cut_pose)-position(target.node_pose), tangent)
        if abs(above-target.above_node_clearance_m) > .001:
            raise ValueError('Cut must lie 5 mm above N2 along the stem')
        if np.dot(position(target.first_node_pose)-position(target.cut_pose), tangent) <= .003:
            raise ValueError('Cut must remain below N1 on the selected stem')
    if mode == 'hardware':
        if not allow_hardware:
            raise ValueError('Hardware execution is disabled on this server')
        if target.replay or not target.registration_verified or target.selection_mode != 'automatic':
            raise ValueError('Hardware requires a live, registered target; recorded PLY is mock-only')
        capture = target.header.stamp.sec + target.header.stamp.nanosec*1e-9
        if not 0 <= now_sec-capture <= max_age:
            raise ValueError('Target is stale or future-dated')
