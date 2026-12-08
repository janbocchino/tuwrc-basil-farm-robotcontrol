#!/usr/bin/env python3
"""ROS/Jazzy integration test. Refuses to run without the mock hardware node.

Start view bringup and stem_grasp_server first. This test moves ONLY the mock
robot, seeds a known collision-free posture, and derives its target via FK.
"""
import copy
import json
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.msg import RobotState, PlanningSceneComponents
from moveit_msgs.srv import GetPositionFK, GetPlanningScene
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from tuwrc_interfaces.action import GraspStem
from tuwrc_interfaces.msg import StemGraspTarget
from tuwrc_interfaces.srv import VerifyGrasp
from rclpy.callback_groups import ReentrantCallbackGroup


def main():
    rclpy.init()
    node = Node('stem_grasp_smoke')
    executor = MultiThreadedExecutor(num_threads=3); executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True); thread.start()
    current = {}
    node.create_subscription(JointState, '/joint_states',
        lambda m: current.update(zip(m.name, m.position)), 10)
    def wait(future, timeout=100):
        done = threading.Event(); future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            raise TimeoutError('Integration call timed out')
        return future.result()
    make = lambda kind, name: node.create_client(kind, name)
    mock = make(GetParameters, '/tuwrc_mock_hardware/get_parameters')
    assert mock.wait_for_service(timeout_sec=5), 'Refusing to move: mock hardware is absent'
    fk = make(GetPositionFK, '/compute_fk'); assert fk.wait_for_service(timeout_sec=5)
    scene = make(GetPlanningScene, '/get_planning_scene'); assert scene.wait_for_service(timeout_sec=5)
    client = ActionClient(node, GraspStem, '/grasp_stem'); assert client.wait_for_server(timeout_sec=5)
    arm = ActionClient(node, FollowJointTrajectory, '/six_motor_controller/follow_joint_trajectory')
    assert arm.wait_for_server(timeout_sec=5)
    # Seed the MOCK ONLY with the repository's existing measured home posture
    # for repeatable planning. This raw fixture setup is outside the task flow.
    seed = FollowJointTrajectory.Goal()
    seed.trajectory.joint_names = ['1', '2', '3', '4', '5', '6']
    seed.trajectory.points = [JointTrajectoryPoint(positions=[.0107, -1.5616, 1.5447, .0123, 2.3363, .017],
                                                  time_from_start=Duration(sec=1))]
    handle = wait(arm.send_goal_async(seed)); assert handle.accepted
    assert wait(handle.get_result_async()).result.error_code == 0
    time.sleep(.15)
    names = ['rail_joint', '1', '2', '3', '4', '5', '6']
    verification_calls = []
    def negative_verification(request, response):
        verification_calls.append(request.target.target_id)
        response.verified = False
        response.simulated = True
        response.target_id = request.target.target_id
        response.scan_id = request.target.scan_id
        response.observed_at = node.get_clock().now().to_msg()
        response.evidence = 'SIMULATION TEST: independent verifier reports no grasp'
        return response
    node.create_service(VerifyGrasp, '/harvest/verify_grasp', negative_verification,
                        callback_group=ReentrantCallbackGroup())
    def target_at(rail):
        state = RobotState()
        state.joint_state.name = names
        state.joint_state.position = [rail, 0., -1.5, 1., 0., 0., .017]
        response = wait(fk.call_async(GetPositionFK.Request(fk_link_names=['tcp'], robot_state=state)))
        assert response.error_code.val == 1
        pose = response.pose_stamped[0].pose
        r = Rotation.from_quat([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]).as_matrix()
        pre = copy.deepcopy(pose)
        xyz = np.array([pose.position.x, pose.position.y, pose.position.z])
        pre.position.x, pre.position.y, pre.position.z = (xyz-r[:, 2]*.03).tolist()
        target = StemGraspTarget()
        target.header.frame_id = 'world'; target.target_id = 'smoke_fk'; target.source_id = 'synthetic-current-URDF-FK'
        target.replay = True; target.selection_mode = 'synthetic'
        target.station_id = 'plant_00'; target.scan_id = 'fk_fixture'
        target.selection_rule = 'above_second_node_v1'; target.top_observed = True
        target.above_node_clearance_m = .005; target.grasp_contact_depth_m = .015
        target.position_uncertainty_m = .0005
        target.confidence, target.stem_diameter_m, target.jaw_opening_m = 1., .004, .017
        contact = xyz-r[:, 2]*.015
        target.cut_pose = copy.deepcopy(pose)
        target.cut_pose.position.x, target.cut_pose.position.y, target.cut_pose.position.z = contact.tolist()
        target.contact_poses = [copy.deepcopy(target.cut_pose)]
        target.node_pose = copy.deepcopy(pose)
        target.node_pose.position.x, target.node_pose.position.y, target.node_pose.position.z = (contact-r[:, 1]*.005).tolist()
        target.first_node_pose = copy.deepcopy(pose)
        target.first_node_pose.position.x, target.first_node_pose.position.y, target.first_node_pose.position.z = (contact+r[:, 1]*.04).tolist()
        target.stem_tangent.x, target.stem_tangent.y, target.stem_tangent.z = r[:, 1].tolist()
        target.grasp_poses, target.pregrasp_poses = [pose], [pre]
        return target
    def send(target, mode, cancel=False, retreat=False, verify=False):
        state = {'handle': None, 'cancel_future': None}
        stages = []
        def feedback(msg):
            stages.append(msg.feedback.stage)
            print('stage:', msg.feedback.stage, flush=True)
            if cancel and msg.feedback.stage == 'pregrasp' and state['handle']:
                state['cancel_future'] = state['handle'].cancel_goal_async()
        h = wait(client.send_goal_async(GraspStem.Goal(target=target, mode=mode, retreat=retreat, require_verification=verify),
                                        feedback_callback=feedback))
        assert h.accepted, f'Unexpected rejection in {mode}'
        state['handle'] = h
        result = wait(h.get_result_async(), 180).result
        print(json.dumps(dict(mode=mode, success=result.success, outcome=result.outcome, message=result.message)), flush=True)
        return result, stages
    try:
        target = target_at(.2)
        before = dict(current)
        result, _ = send(target, 'plan')
        assert result.success and result.outcome == 'plan_ready', result.message
        assert all(abs(current[k]-v) < 1e-8 for k, v in before.items()), 'Plan-only moved a joint'
        result, stages = send(target, 'mock', retreat=True)
        assert result.success and result.outcome == 'closure_commanded', result.message
        assert stages.index('approach') < stages.index('close') < stages.index('retreat')
        assert abs(current['6']) < .002
        result, stages = send(target, 'mock', retreat=True, verify=True)
        assert not result.success and verification_calls and 'verify' in stages
        assert 'retreat' not in stages and abs(current['6']) < .002
        invalid = copy.deepcopy(target)
        for p in list(invalid.grasp_poses)+list(invalid.pregrasp_poses)+list(invalid.contact_poses)+[invalid.cut_pose, invalid.first_node_pose]:
            p.position.x += 10.
        invalid.node_pose.position.x += 10.
        result, stages = send(invalid, 'plan')
        assert not result.success and 'close' not in stages
        rejected = wait(client.send_goal_async(GraspStem.Goal(target=target, mode='hardware')))
        assert not rejected.accepted, 'Recorded target must never execute hardware'
        result, stages = send(target_at(.35), 'mock', cancel=True)
        assert not result.success and result.outcome == 'cancelled'
        assert 'close' not in stages
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        response = wait(scene.call_async(request)).scene
        assert not any('_contact' in o.id or '_cloud' in o.id for o in response.world.collision_objects)
        assert not any(name.startswith('stem_grasp_smoke') for name in response.allowed_collision_matrix.entry_names)
        print('PASS: plan-only, mock approach/closure/retreat, negative verification without retreat, unreachable target, hardware rejection, cancellation, scene cleanup', flush=True)
    finally:
        executor.shutdown(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
