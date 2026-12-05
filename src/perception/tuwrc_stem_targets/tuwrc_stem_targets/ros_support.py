"""Explicit point-cloud/target conversion shared by live and recorded clients."""
import uuid
import numpy as np
from geometry_msgs.msg import Point, Pose
from sensor_msgs.msg import PointCloud2, PointField
from tuwrc_interfaces.msg import StemGraspTarget


def point(value):
    return Point(x=float(value[0]), y=float(value[1]), z=float(value[2]))


def ros_pose(value):
    pose = Pose(position=point(value['position']))
    q = value['orientation_xyzw']
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = [float(v) for v in q]
    return pose


def pack_cloud(xyz, rgb, header):
    cloud = PointCloud2(header=header, height=1, width=len(xyz), is_dense=True,
                        point_step=16, row_step=16*len(xyz))
    cloud.fields = [PointField(name=n, offset=4*i, datatype=PointField.FLOAT32, count=1)
                    for i, n in enumerate(('x', 'y', 'z', 'rgb'))]
    packed = np.zeros((len(xyz), 4), dtype='<f4'); packed[:, :3] = xyz
    colors = np.clip(np.asarray(rgb)*255, 0, 255).astype(np.uint32)
    packed[:, 3] = ((colors[:, 0] << 16) | (colors[:, 1] << 8) | colors[:, 2]).view(np.float32)
    cloud.data = packed.tobytes()
    return cloud


def unpack_cloud(cloud):
    fields = {f.name: f for f in cloud.fields}
    if not {'x', 'y', 'z'}.issubset(fields):
        raise ValueError('Cloud lacks XYZ fields')
    names, types, offsets = [], [], []
    endian = '>' if cloud.is_bigendian else '<'
    for name in ('x', 'y', 'z', 'rgb', 'rgba'):
        if name not in fields:
            continue
        field = fields[name]
        kind = {PointField.FLOAT32: 'f4', PointField.FLOAT64: 'f8', PointField.UINT32: 'u4'}.get(field.datatype)
        if kind is None or field.count != 1 or field.offset+np.dtype(kind).itemsize > cloud.point_step:
            raise ValueError('Unsupported cloud field layout')
        if name in ('rgb', 'rgba') and kind not in ('f4', 'u4'):
            raise ValueError('Packed colour must be a 32-bit field')
        names.append(name); types.append(endian+kind); offsets.append(field.offset)
    dtype = np.dtype(dict(names=names, formats=types, offsets=offsets, itemsize=cloud.point_step))
    if cloud.row_step < cloud.width*cloud.point_step or len(cloud.data) != cloud.row_step*cloud.height:
        raise ValueError('Cloud buffer/stride mismatch')
    raw = np.ndarray((cloud.height, cloud.width), dtype=dtype, buffer=bytes(cloud.data),
                     strides=(cloud.row_step, cloud.point_step)).reshape(-1)
    xyz = np.column_stack([raw[n] for n in ('x', 'y', 'z')]).astype(float)
    rgb = np.full(xyz.shape, .5)
    color_name = 'rgb' if 'rgb' in names else 'rgba' if 'rgba' in names else None
    if color_name:
        values = np.ascontiguousarray(raw[color_name])
        colors = values.view(endian+'u4').astype(np.uint32)
        rgb = np.column_stack(((colors >> 16) & 255, (colors >> 8) & 255, colors & 255))/255
    valid = np.isfinite(xyz).all(axis=1)
    return xyz[valid], rgb[valid]


def obstacle_voxels(xyz, contact, tangent, diameter, size=.002):
    delta = xyz-contact
    axial = delta@tangent
    radial = np.linalg.norm(delta-axial[:, None]*tangent, axis=1)
    # Only observed stem material is replaced by the jaw-contact cylinder.
    remove = (np.abs(axial) <= .013) & (radial <= diameter/2+.0005)
    occupied = np.unique(np.floor((xyz[~remove]-contact)/size+.5).astype(np.int64), axis=0)
    if len(occupied) > 16000:
        raise ValueError('Too many occupied voxels; restrict station ROI, never discard obstacles')
    return occupied*size+contact


def target_from_detection(result, xyz, header, station_id, scan_id, source_id,
                          simulated=True, registered=False, candidate_index=0):
    if result.get('schema_version') != 2 or result.get('status') != 'ok':
        raise ValueError('A successful v2 above-second-node detection is required')
    candidate = result['candidates'][candidate_index]
    target = StemGraspTarget(header=header, station_id=station_id, scan_id=scan_id,
        source_id=source_id, target_id='n2_'+uuid.uuid4().hex[:12],
        selection_rule=result['selection_rule'], top_observed=result['top_observed'],
        replay=simulated, registration_verified=registered,
        selection_mode=candidate['selection_mode'],
        position_uncertainty_m=float(candidate['position_uncertainty_m']),
        above_node_clearance_m=float(candidate['above_node_m']),
        grasp_contact_depth_m=float(candidate['grasp_contact_depth_m']),
        stem_diameter_m=float(candidate['diameter_m']), confidence=float(candidate['confidence']),
        jaw_opening_m=float(candidate['jaw_opening_m']), obstacle_size_m=.002)
    make = lambda p: ros_pose(dict(position=p, orientation_xyzw=[0, 0, 0, 1]))
    target.node_pose = make(candidate['node']); target.first_node_pose = make(candidate['first_node'])
    target.cut_pose = make(candidate['point'])
    target.stem_tangent.x, target.stem_tangent.y, target.stem_tangent.z = candidate['tangent']
    target.grasp_poses = [ros_pose(pair['grasp']) for pair in candidate['poses']]
    target.pregrasp_poses = [ros_pose(pair['pregrasp']) for pair in candidate['poses']]
    target.contact_poses = [ros_pose(pair['contact']) for pair in candidate['poses']]
    centers = obstacle_voxels(xyz, np.array(candidate['point']), np.array(candidate['tangent']),
                              target.stem_diameter_m, target.obstacle_size_m)
    target.obstacle_centers = [point(p) for p in centers]
    return target
