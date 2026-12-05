"""Send an inspected recorded target for planning or explicit mock execution."""
from __future__ import annotations

import argparse
import copy
import json
from pathlib import Path
import threading
import time
import uuid

import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from geometry_msgs.msg import Point, Pose
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from tuwrc_stem_targets.ros_support import target_from_detection
from visualization_msgs.msg import Marker, MarkerArray
from tuwrc_interfaces.action import GraspStem
from tuwrc_interfaces.msg import StemGraspTarget
from tuwrc_stem_targets.cloud_io import file_hash, load_ply
from tuwrc_stem_targets.geometry import unit
from tuwrc_stem_grasp_planner.contracts import validate_target


def make_pose(value, translation):
    result = Pose()
    result.position.x, result.position.y, result.position.z = (np.array(value['position'])+translation).tolist()
    q = value['orientation_xyzw']
    result.orientation.x, result.orientation.y, result.orientation.z, result.orientation.w = [float(v) for v in q]
    return result


def obstacle_voxels(xyz, point, tangent, diameter, size=.006):
    """Keep observations; replace only the 26 mm contact interval by a cylinder."""
    delta = xyz-point
    axial = delta @ tangent
    radius = np.linalg.norm(delta-axial[:, None]*tangent, axis=1)
    intended_contact = (np.abs(axial) <= .013) & (radius <= diameter/2+.001)
    occupied = np.unique(np.floor(xyz[~intended_contact]/size).astype(np.int64), axis=0)
    if len(occupied) > 16000:
        raise ValueError('More than 16000 obstacle voxels; crop input rather than silently dropping obstacles')
    return (occupied+.5)*size


def from_report(report, index, cloud_override=None, mock_world=False, translation=(0, 0, 0)):
    if report.get('status') != 'ok' or report.get('units') != 'm':
        raise ValueError('Report contains no valid metre-scale target')
    if report.get('schema_version') != 2:
        raise ValueError('Regenerate this report with the current above-N2 detector')
    shift = np.asarray(translation, dtype=float)
    if not np.isfinite(shift).all() or (np.any(shift) and not mock_world):
        raise ValueError('Translation is available only with explicit mock-world placement')
    options = [Path(cloud_override)] if cloud_override else [Path(report['source']['path']),
                                                         Path('data/point_clouds')/report['source']['file']]
    path = next((p for p in options if p.is_file()), None)
    if path is None or file_hash(path) != report['source']['sha256']:
        raise ValueError('Source PLY is missing or differs from inspected report')
    xyz, rgb = load_ply(path)
    declared = report['source']['units_declared']
    if declared not in ('m', 'mm'):
        raise ValueError('Source cloud has no declared units')
    xyz = xyz*(.001 if declared == 'mm' else 1)+shift
    shifted = copy.deepcopy(report)
    for candidate in shifted['candidates']:
        for key in ('point', 'node', 'first_node'):
            candidate[key] = (np.array(candidate[key])+shift).tolist()
        for pair in candidate['poses']:
            for key in ('grasp', 'pregrasp', 'contact'):
                pair[key]['position'] = (np.array(pair[key]['position'])+shift).tolist()
    header = Header(frame_id='world' if mock_world else report['frame_id'])
    target = target_from_detection(shifted, xyz, header, 'recorded', 'replay_'+uuid.uuid4().hex[:12],
                                   report['source']['sha256'], True, False, index)
    return target, xyz, rgb



def publish_debug(node, target, xyz, rgb):
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    cloud_pub = node.create_publisher(PointCloud2, '/stem_grasp/cloud', qos)
    markers_pub = node.create_publisher(MarkerArray, '/stem_grasp/markers', qos)
    # Keep publishers alive while the action is running.
    node.debug_publishers = [cloud_pub, markers_pub]
    cloud = PointCloud2()
    cloud.header = target.header
    cloud.height, cloud.width = 1, len(xyz)
    cloud.fields = [PointField(name=n, offset=4*i, datatype=PointField.FLOAT32, count=1)
                    for i, n in enumerate(('x', 'y', 'z', 'rgb'))]
    packed = np.zeros((len(xyz), 4), dtype='<f4'); packed[:, :3] = xyz
    colour = np.clip(rgb*255, 0, 255).astype(np.uint32)
    packed[:, 3] = ((colour[:, 0] << 16) | (colour[:, 1] << 8) | colour[:, 2]).view(np.float32)
    cloud.point_step, cloud.row_step, cloud.is_dense = 16, 16*len(xyz), True
    cloud.data = packed.tobytes(); cloud_pub.publish(cloud)
    markers = MarkerArray()
    markers.markers.append(Marker(action=Marker.DELETEALL))
    for i, pose in enumerate([target.node_pose]+list(target.grasp_poses)):
        m = Marker(); m.header = target.header; m.ns = 'stem_target'; m.id = i
        m.type = Marker.SPHERE if i == 0 else Marker.ARROW; m.action = Marker.ADD
        m.pose = pose
        m.scale.x, m.scale.y, m.scale.z = (.008, .008, .008) if i == 0 else (.025, .003, .003)
        m.color.r, m.color.g, m.color.b, m.color.a = (1., .6, 0., 1.) if i == 0 else (0., 1., 1., 1.)
        if i:
            q = pose.orientation
            endpoint = np.array([pose.position.x, pose.position.y, pose.position.z]) + \
                Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()[:, 2]*.03
            m.points = [pose.position, Point(x=float(endpoint[0]), y=float(endpoint[1]), z=float(endpoint[2]))]
            m.pose = Pose(); m.pose.orientation.w = 1.
            m.scale.x, m.scale.y, m.scale.z = .002, .004, .006
        markers.markers.append(m)
    markers_pub.publish(markers)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('--candidate', type=int, default=0)
    parser.add_argument('--mode', choices=['plan', 'mock'], default='plan')
    parser.add_argument('--mock-world', action='store_true', help='Explicitly place recorded coordinates in mock world; not registration')
    parser.add_argument('--mock-translation', nargs=3, type=float, default=[0, 0, 0])
    parser.add_argument('--cloud', type=Path)
    parser.add_argument('--retreat', action='store_true')
    parser.add_argument('--timeout', type=float, default=240)
    args = parser.parse_args(argv)
    try:
        report = json.loads(args.report.read_text())
        target, xyz, rgb = from_report(report, args.candidate, args.cloud, args.mock_world, args.mock_translation)
        validate_target(target, args.mode, 0)
    except (ValueError, KeyError, IndexError, OSError) as exc:
        parser.exit(1, f'stem_grasp: {exc}\n')
    rclpy.init()
    node = Node('stem_grasp_client')
    executor = MultiThreadedExecutor(num_threads=2); executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True); thread.start()
    client = ActionClient(node, GraspStem, '/grasp_stem')
    handle = None
    pending = None
    def wait(future, timeout=None):
        deadline = time.monotonic()+(args.timeout if timeout is None else timeout)
        while rclpy.ok() and not future.done():
            if time.monotonic() > deadline:
                raise TimeoutError('Grasp action timed out')
            time.sleep(.025)
        if not future.done():
            raise RuntimeError('ROS shut down before result')
        return future.result()
    try:
        if not client.wait_for_server(timeout_sec=10):
            raise RuntimeError('Start stem_grasp_server first')
        publish_debug(node, target, xyz, rgb)
        if args.mock_world:
            print('Using synthetic mock-world placement; this does not verify physical registration.', flush=True)
        goal = GraspStem.Goal(target=target, mode=args.mode, retreat=args.retreat)
        pending = client.send_goal_async(goal, feedback_callback=lambda f: print(f.feedback.stage, flush=True))
        handle = wait(pending)
        if not handle.accepted:
            raise RuntimeError('Server rejected target (see server log)')
        wrapped = wait(handle.get_result_async())
        result = wrapped.result
        print(json.dumps(dict(success=result.success, outcome=result.outcome, message=result.message)))
        return 0 if result.success else 1
    except (KeyboardInterrupt, TimeoutError, RuntimeError) as exc:
        if handle is not None and handle.accepted:
            try:
                wait(handle.cancel_goal_async(), 5)
                wait(handle.get_result_async(), 10)
            except Exception:
                pass
        elif pending is not None:
            def cancel_late(future):
                late = future.result()
                if late is not None and late.accepted:
                    late.cancel_goal_async()
            pending.add_done_callback(cancel_late)
            try:
                late = wait(pending, 5)
                if late is not None and late.accepted:
                    wait(late.cancel_goal_async(), 5)
            except Exception:
                pass
        print(f'stem_grasp: {exc}')
        return 1
    finally:
        executor.shutdown(); node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
