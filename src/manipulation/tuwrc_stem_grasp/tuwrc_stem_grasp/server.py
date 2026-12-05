"""GraspStem action server with stage failures, cancellation, and mock default."""
from __future__ import annotations

import copy
import threading
import numpy as np
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener
from tuwrc_interfaces.action import GraspStem
from tuwrc_interfaces.srv import VerifyGrasp
from tuwrc_stem_grasp_planner.contracts import validate_target
from tuwrc_stem_grasp_planner.moveit_client import Cancelled, MoveItClient


class StemGraspServer(Node):
    def __init__(self):
        super().__init__('tuwrc_stem_grasp')
        self.declare_parameter('allow_hardware', False)
        self.declare_parameter('max_target_age_s', 30.0)
        self.verifier = self.create_client(VerifyGrasp, '/harvest/verify_grasp', callback_group=ReentrantCallbackGroup())
        self.busy = threading.Lock()
        self.planner = MoveItClient(self)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.action = ActionServer(self, GraspStem, '/grasp_stem',
            execute_callback=self.execute, goal_callback=self.accept,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.get_logger().info('Stem grasp ready; plan/mock available; hardware requires explicit server opt-in')

    def validate(self, goal):
        validate_target(goal.target, goal.mode, self.get_clock().now().nanoseconds*1e-9,
                        self.get_parameter('allow_hardware').value,
                        self.get_parameter('max_target_age_s').value)
        target = goal.target
        if target.confidence < .45:
            raise ValueError('Target confidence below .45')
        if len(target.obstacle_centers) > 16000:
            raise ValueError('Obstacle cloud exceeds 16000 occupied voxels')
        if target.obstacle_centers and not .002 <= target.obstacle_size_m <= .015:
            raise ValueError('Obstacle voxel size must be 2–15 mm')
        if goal.mode == 'hardware' and not target.obstacle_centers:
            raise ValueError('Hardware needs observed obstacle geometry')
        if goal.mode == 'hardware' and not goal.require_verification:
            raise ValueError('Hardware requires independent grasp verification')
        for centre in target.obstacle_centers:
            if not np.isfinite([centre.x, centre.y, centre.z]).all():
                raise ValueError('Nonfinite obstacle geometry')

    def accept(self, goal):
        try:
            self.validate(goal)
        except (ValueError, TypeError) as exc:
            self.get_logger().warn(f'Rejecting target: {exc}')
            return GoalResponse.REJECT
        if not self.busy.acquire(blocking=False):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def world_target(self, original):
        target = copy.deepcopy(original)
        if target.header.frame_id == 'world':
            return target
        tf = self.tf.lookup_transform('world', target.header.frame_id,
            Time.from_msg(target.header.stamp), timeout=Duration(seconds=1))
        t, q = tf.transform.translation, tf.transform.rotation
        rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
        translation = np.array([t.x, t.y, t.z])
        for pose in [target.node_pose, target.first_node_pose, target.cut_pose]+list(target.contact_poses)+list(target.grasp_poses)+list(target.pregrasp_poses):
            p = rotation.apply([pose.position.x, pose.position.y, pose.position.z])+translation
            old = pose.orientation
            new = (rotation*Rotation.from_quat([old.x, old.y, old.z, old.w])).as_quat().tolist()
            pose.position.x, pose.position.y, pose.position.z = p.tolist()
            old.x, old.y, old.z, old.w = new
        tangent = target.stem_tangent
        tangent.x, tangent.y, tangent.z = rotation.apply([tangent.x, tangent.y, tangent.z]).tolist()
        for centre in target.obstacle_centers:
            centre.x, centre.y, centre.z = (rotation.apply([centre.x, centre.y, centre.z])+translation).tolist()
        # Axis-aligned input voxels need an inflated world AABB after rotation.
        target.obstacle_size_m *= float(np.max(np.sum(np.abs(rotation.as_matrix()), axis=1)))
        target.header.frame_id = 'world'
        return target

    def execute(self, handle):
        result = GraspStem.Result()
        stage = 'validate'
        terminal = 'aborted'
        self.planner.cancelled = lambda: handle.is_cancel_requested
        def feedback(name, progress):
            nonlocal stage
            stage = name
            handle.publish_feedback(GraspStem.Feedback(stage=name, progress=float(progress)))
            if handle.is_cancel_requested:
                raise Cancelled('Grasp cancelled')
        try:
            feedback('validate', 0)
            self.validate(handle.request)
            target = self.world_target(handle.request.target)
            self.planner.initialise(handle.request.mode)
            self.planner.add_target_scene(target)
            feedback('plan', .10)
            failures, selected, planned = [], None, None
            for index in range(len(target.grasp_poses)):
                try:
                    feedback(f'plan_orientation_{index+1}', .10+.15*index/len(target.grasp_poses))
                    planned = self.planner.plan_pair(target, index, handle.request.retreat)
                    selected = index
                    break
                except (RuntimeError, ValueError) as exc:
                    if isinstance(exc, Cancelled):
                        raise
                    failures.append(str(exc))
                    self.get_logger().info(f'Orientation {index+1} rejected: {exc}')
            if planned is None:
                raise RuntimeError('No complete approach plan. '+ '; '.join(failures[-3:]))
            if handle.request.mode == 'plan':
                result.success, result.outcome = True, 'plan_ready'
                result.message = f'Orientation {selected}: pregrasp and full approach planned; no motion sent'
            else:
                # Hardware target freshness is checked again after planning.
                self.validate(handle.request)
                start, pre, approach, retreat = planned
                feedback('open', .30)
                self.planner.jaw(target.jaw_opening_m)
                feedback('pregrasp', .40)
                after_pre = self.planner.execute(pre, start)
                feedback('approach', .65)
                after_grasp = self.planner.execute(approach, after_pre)
                result.reached_pose = self.planner.arrival(target.grasp_poses[selected],
                    target.contact_poses[selected], target.grasp_contact_depth_m,
                    min(.002, .005-target.position_uncertainty_m-.0005))
                feedback('close', .85)
                self.planner.jaw(0.)
                if handle.request.require_verification:
                    feedback('verify', .88)
                    closed_after = self.get_clock().now().to_msg()
                    verification = self.planner.call(self.verifier, VerifyGrasp.Request(
                        target=target, reached_tip_pose=result.reached_pose, closed_after=closed_after,
                        simulated=handle.request.mode == 'mock'), timeout=20)
                    observed = verification.observed_at.sec+verification.observed_at.nanosec*1e-9
                    closed_time = closed_after.sec+closed_after.nanosec*1e-9
                    now = self.get_clock().now().nanoseconds*1e-9
                    if (not verification.verified or verification.simulated != (handle.request.mode == 'mock')
                            or verification.target_id != target.target_id or verification.scan_id != target.scan_id
                            or not closed_time <= observed <= now+.05 or not verification.evidence):
                        raise RuntimeError('Grasp verification missing, stale, or negative; retreat withheld')
                    result.grasp_verified = True
                    result.verification_evidence = verification.evidence
                if retreat is not None:
                    feedback('retreat', .90)
                    after_grasp.joint_state.position[after_grasp.joint_state.name.index('6')] = 0.
                    self.planner.execute(retreat, after_grasp)
                result.success, result.outcome = True, 'closure_commanded'
                result.message = 'Reached grasp pose and closed jaws; physical grasp is not verified'
                if result.grasp_verified:
                    result.outcome = 'simulated_grasp_verified' if handle.request.mode == 'mock' else 'grasp_verified'
                    result.message = result.verification_evidence
            feedback('done', 1)
            terminal = 'succeeded'
        except Cancelled as exc:
            result.success = False
            result.outcome, result.message = 'cancelled', str(exc)
            terminal = 'canceled'
        except Exception as exc:
            result.outcome, result.message = stage+'_failed', str(exc)
            self.get_logger().error(f'{result.outcome}: {exc}')
        finally:
            try:
                self.planner.cleanup()
            except Exception as exc:
                self.get_logger().error(f'Planning scene cleanup failed: {exc}')
                result.success = False
                if terminal == 'succeeded':
                    terminal = 'aborted'
                result.message += f'; scene cleanup failed: {exc}'
            self.planner.cancelled = lambda: False
            if terminal == 'succeeded':
                handle.succeed()
            elif terminal == 'canceled':
                handle.canceled()
            else:
                handle.abort()
            self.busy.release()
        return result


def main(args=None):
    rclpy.init(args=args)
    node = StemGraspServer()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown(); node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
