#!/usr/bin/env python3
"""Check every recorded mock state against whole-robot MoveIt collisions.

Run with the matching mock bringup. This does not execute trajectories.
Also checks a deliberately blocked pose to prove the pipe is enforced.
"""
import argparse
import json
from pathlib import Path
import threading

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from moveit_msgs.msg import RobotState, RobotTrajectory
from moveit_msgs.srv import GetStateValidity
from trajectory_msgs.msg import JointTrajectoryPoint
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tuwrc_stem_grasp_planner.moveit_client import MoveItClient, JOINTS
from tuwrc_stem_grasp_planner.scene import farm_primitives


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    trace = json.loads(args.trace.read_text())
    assert trace['simulated'] is True, 'Only mock recordings are supported'
    rclpy.init(); node = Node('harvest_collision_audit')
    executor = MultiThreadedExecutor(num_threads=3); executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    planner = MoveItClient(node)
    try:
        assert planner.mock_service.wait_for_service(timeout_sec=5), 'Mock bringup required'
        planner.initialise('mock')
        old, current = farm_primitives(trace['urdf']), farm_primitives(planner.urdf)
        assert len(old) == len(current)
        for (kind, dims, matrix), (other, other_dims, other_matrix) in zip(old, current):
            assert kind == other and np.allclose(dims, other_dims) and np.allclose(matrix, other_matrix), 'Trace/model geometry mismatch'
        invalid = []
        for index, frame in enumerate(trace['frames']):
            state = RobotState(); state.joint_state.name = list(JOINTS)
            state.joint_state.position = [float(frame['joints'][name]) for name in JOINTS]
            response = planner.call(planner.validity_service, GetStateValidity.Request(robot_state=state))
            if not response.valid:
                invalid.append(dict(frame=index, t=frame['t'], contacts=[
                    [c.contact_body_1, c.contact_body_2] for c in response.contacts]))
            if index % 250 == 0: print(f'Checked {index}/{len(trace["frames"])} states', flush=True)
        # Jaw centre sits inside the pipe at this FK-derived posture.
        blocked = RobotState(); blocked.joint_state.name = list(JOINTS)
        blocked.joint_state.position = [.2, 0., -.2, .5625, 0., 0., 0.]
        negative = planner.call(planner.validity_service, GetStateValidity.Request(robot_state=blocked))
        # Two legal endpoints can still cross the pipe. A single sparse goal
        # must be rejected before controllers receive it.
        safe = []
        for angle in np.linspace(-1.8, 1.8, 19):
            state = RobotState(); state.joint_state.name = list(JOINTS)
            state.joint_state.position = [.2, 0., float(angle), .5625, 0., 0., 0.]
            if planner.call(planner.validity_service, GetStateValidity.Request(robot_state=state)).valid:
                safe.append(state)
        left = [s for s in safe if s.joint_state.position[2] < -.2]
        right = [s for s in safe if s.joint_state.position[2] > -.2]
        assert left and right, 'Cannot construct the crossing-path control'
        path = RobotTrajectory(); path.joint_trajectory.joint_names = list(JOINTS)
        path.joint_trajectory.points = [JointTrajectoryPoint(
            positions=right[0].joint_state.position, time_from_start=Duration(sec=1))]
        crossing_rejected = False
        try:
            planner.check_collision_path(path, left[-1])
        except RuntimeError as exc:
            crossing_rejected = 'collides' in str(exc)
        report = dict(checked_states=len(trace['frames']), invalid=invalid,
            blocked_pose_rejected=not negative.valid,
            safe_endpoints_crossing_path_rejected=crossing_rejected,
            blocked_contacts=[[c.contact_body_1, c.contact_body_2] for c in negative.contacts])
        args.output.write_text(json.dumps(report, indent=2))
        print(json.dumps({key: value for key, value in report.items() if key != 'invalid'}), flush=True)
        assert not negative.valid, 'Blocked-pose control unexpectedly passed'
        assert crossing_rejected, 'Path with a blocked middle unexpectedly passed'
        assert not invalid, f'{len(invalid)} recorded states collide; see {args.output}'
    finally:
        executor.shutdown(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
