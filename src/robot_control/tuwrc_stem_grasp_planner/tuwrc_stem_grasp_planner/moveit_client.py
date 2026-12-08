"""Bounded synchronous MoveIt calls, serviced by a multithreaded ROS executor."""
from __future__ import annotations

import copy
import threading
import time
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (AllowedCollisionEntry, CollisionObject, Constraints,
                            DisplayTrajectory, JointConstraint, OrientationConstraint,
                            PlanningScene, PlanningSceneComponents, PositionConstraint, RobotState)
from moveit_msgs.srv import (ApplyPlanningScene, GetCartesianPath, GetMotionPlan,
                            GetPlanningScene, GetPositionFK, GetStateValidity)
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint

from .scene import farm_primitives
from .path_sampling import joint_samples

PIPE_CLEARANCE_M = .005

JOINTS = ['rail_joint', '1', '2', '3', '4', '5', '6']


class Cancelled(RuntimeError):
    pass


class MoveItClient:
    def __init__(self, node):
        self.node = node
        self.group = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.positions, self.received = {}, {}
        self.cancelled = lambda: False
        self.created_objects = []
        self.original_acm = None
        self.limits = {}
        self.faulted = False
        self.urdf = None
        self.node.create_subscription(JointState, '/joint_states', self.on_state, 10,
                                      callback_group=self.group)
        make = lambda kind, name: node.create_client(kind, name, callback_group=self.group)
        self.plan_service = make(GetMotionPlan, '/plan_kinematic_path')
        self.cartesian_service = make(GetCartesianPath, '/compute_cartesian_path')
        self.fk_service = make(GetPositionFK, '/compute_fk')
        self.validity_service = make(GetStateValidity, '/check_state_validity')
        self.apply_service = make(ApplyPlanningScene, '/apply_planning_scene')
        self.scene_service = make(GetPlanningScene, '/get_planning_scene')
        self.description_service = make(GetParameters, '/robot_state_publisher/get_parameters')
        self.mock_service = make(GetParameters, '/tuwrc_mock_hardware/get_parameters')
        self.hardware_service = make(GetParameters, '/six_motor_driver/get_parameters')
        self.execute_client = ActionClient(node, ExecuteTrajectory, '/execute_trajectory', callback_group=self.group)
        self.jaw_client = ActionClient(node, FollowJointTrajectory,
            '/six_motor_controller/follow_joint_trajectory', callback_group=self.group)
        self.display = node.create_publisher(DisplayTrajectory, '/display_planned_path', 10)

    def on_state(self, msg):
        with self.lock:
            for name, value in zip(msg.name, msg.position):
                if name in JOINTS:
                    self.positions[name] = float(value)
                    self.received[name] = time.monotonic()

    def wait(self, future, timeout=15.0, cancellable=True):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        deadline = time.monotonic()+timeout
        while not done.wait(.025):
            if cancellable and self.cancelled():
                raise Cancelled('Grasp cancelled')
            if time.monotonic() > deadline:
                raise TimeoutError('ROS operation timed out')
        if cancellable and self.cancelled():
            raise Cancelled('Grasp cancelled')
        value = future.result()
        if value is None:
            raise RuntimeError('ROS operation returned no response')
        return value

    def call(self, client, request, timeout=15.0, cancellable=True):
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f'Missing service: {client.srv_name}')
        return self.wait(client.call_async(request), timeout, cancellable)

    def run_action(self, client, goal, timeout):
        if not client.wait_for_server(timeout_sec=3.0):
            raise RuntimeError(f'Missing action: {client.action_name}')
        send = client.send_goal_async(goal)
        handle = None
        try:
            handle = self.wait(send, 5)
            if not handle.accepted:
                raise RuntimeError('Controller rejected goal')
            result = self.wait(handle.get_result_async(), timeout)
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                detail = getattr(result.result, 'message', '')
                raise RuntimeError(f'Action failed with status {result.status}: {detail}')
            return result.result
        except BaseException:
            if handle is not None and handle.accepted:
                try:
                    self.wait(handle.cancel_goal_async(), 3, cancellable=False)
                    final = self.wait(handle.get_result_async(), 5, cancellable=False)
                    if final.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED):
                        raise RuntimeError('Action did not enter a terminal state')
                except Exception as exc:
                    self.faulted = True
                    raise RuntimeError('Motion stop could not be confirmed; planner is latched faulted') from exc
            else:
                # Cancellation may arrive before the acceptance response.
                def cancel_late(future):
                    try:
                        late = future.result()
                        if late is not None and late.accepted:
                            late.cancel_goal_async()
                    except Exception:
                        pass
                send.add_done_callback(cancel_late)
                if not send.done():
                    self.faulted = True
            raise

    def state(self, opening=None):
        with self.lock:
            if any(name not in self.positions or time.monotonic()-self.received[name] > 1.5 for name in JOINTS):
                raise RuntimeError('Missing or stale arm/rail/jaw joint feedback')
            values = [self.positions[n] for n in JOINTS]
        if not np.isfinite(values).all():
            raise ValueError('Nonfinite joint feedback')
        for name, value in zip(JOINTS, values):
            if name in self.limits and not self.limits[name][0]-.001 <= value <= self.limits[name][1]+.001:
                raise ValueError(f'Joint {name} is outside current model limits')
        if opening is not None:
            values[-1] = opening
        result = RobotState()
        result.joint_state.name, result.joint_state.position = list(JOINTS), values
        result.joint_state.header.stamp = self.node.get_clock().now().to_msg()
        return result

    def initialise(self, mode):
        if self.faulted:
            raise RuntimeError('Previous motion stop is unconfirmed; inspect controllers before restarting this node')
        if mode == 'mock' and not self.mock_service.wait_for_service(timeout_sec=1):
            raise ValueError('Mock execution requires tuwrc_mock_hardware; refusing other controllers')
        if mode == 'hardware':
            if self.mock_service.wait_for_service(timeout_sec=.2):
                raise ValueError('Hardware mode cannot run against mock controllers')
            request = GetParameters.Request(names=['gripper_closed_steps', 'gripper_open_steps'])
            params = self.call(self.hardware_service, request).values
            if len(params) != 2 or any(p.type != 2 or p.integer_value < 0 for p in params):
                raise ValueError('Jaw driver is not ready')
        response = self.call(self.description_service, GetParameters.Request(names=['robot_description']))
        self.urdf = response.values[0].string_value
        root = ET.fromstring(self.urdf)
        self.limits = {joint.get('name'): (float(joint.find('limit').get('lower')),
                                          float(joint.find('limit').get('upper')))
                       for joint in root.findall('joint') if joint.get('name') in JOINTS}
        self.state()
        scene = PlanningScene(is_diff=True)
        farm = CollisionObject(id='stem_grasp_farm')
        farm.header.frame_id = 'world'
        farm.operation = CollisionObject.ADD
        for kind, dims, matrix in farm_primitives(self.urdf):
            # A solid volume excludes the inside of the pipe too. Inflate both
            # ends and the radius, using the exact same transform as its visual.
            if kind == 'cylinder' and dims[0] > .5:
                dims = [dims[0]+2*PIPE_CLEARANCE_M, dims[1]+PIPE_CLEARANCE_M]
            primitive = SolidPrimitive(type=SolidPrimitive.BOX if kind == 'box' else SolidPrimitive.CYLINDER,
                                       dimensions=dims)
            farm.primitives.append(primitive)
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = matrix[:3, 3].tolist()
            q = Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
            farm.primitive_poses.append(pose)
        scene.world.collision_objects.append(farm)
        self.apply(scene)
        # A stale/misconfigured ACM must never permit contact with the farm.
        request = GetPlanningScene.Request()
        request.components.components = (PlanningSceneComponents.ALLOWED_COLLISION_MATRIX |
                                         PlanningSceneComponents.WORLD_OBJECT_GEOMETRY)
        actual = self.call(self.scene_service, request).scene
        installed = next((o for o in actual.world.collision_objects if o.id == farm.id), None)
        if (installed is None or len(installed.primitives) != len(farm.primitives)
                or len(installed.primitive_poses) != len(farm.primitive_poses)):
            raise RuntimeError('Farm no-go geometry was not installed')
        if installed.header.frame_id != 'world':
            raise RuntimeError('Farm no-go geometry has the wrong frame')
        for expected, observed, ep, op in zip(farm.primitives, installed.primitives,
                farm.primitive_poses, installed.primitive_poses):
            xyz = lambda p: [p.position.x, p.position.y, p.position.z]
            quat = lambda p: [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]
            if (expected.type != observed.type or not np.allclose(expected.dimensions, observed.dimensions, atol=1e-8)
                    or not np.allclose(xyz(ep), xyz(op), atol=1e-8)
                    or not np.isclose(abs(np.dot(quat(ep), quat(op))), 1., atol=1e-8)):
                raise RuntimeError('Farm no-go geometry differs from the current model')
        acm = actual.allowed_collision_matrix
        for name in [farm.id]+[link.get('name') for link in root.findall('link')]:
            if name not in acm.entry_names:
                n = len(acm.entry_names); acm.entry_names.append(name)
                for row in acm.entry_values: row.enabled.append(False)
                acm.entry_values.append(AllowedCollisionEntry(enabled=[False]*(n+1)))
        index = acm.entry_names.index(farm.id)
        for i, row in enumerate(acm.entry_values):
            row.enabled[index] = False
            acm.entry_values[index].enabled[i] = False
        if farm.id in acm.default_entry_names:
            acm.default_entry_values[acm.default_entry_names.index(farm.id)] = False
        else:
            acm.default_entry_names.append(farm.id); acm.default_entry_values.append(False)
        self.apply(PlanningScene(is_diff=True, allowed_collision_matrix=acm))

    def apply(self, scene, cleanup=False):
        response = self.call(self.apply_service, ApplyPlanningScene.Request(scene=scene), cancellable=not cleanup)
        if not response.success:
            raise RuntimeError('MoveIt rejected planning-scene update')

    def add_target_scene(self, target):
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        self.original_acm = copy.deepcopy(self.call(self.scene_service, request).scene.allowed_collision_matrix)
        scene = PlanningScene(is_diff=True)
        prefix = 'stem_grasp_'+target.target_id.replace('/', '_')
        contact = CollisionObject(id=prefix+'_contact')
        contact.header.frame_id = 'world'; contact.operation = CollisionObject.ADD
        contact.primitives = [SolidPrimitive(type=SolidPrimitive.CYLINDER,
                              dimensions=[.026, target.stem_diameter_m/2])]
        p = copy.deepcopy(target.cut_pose)
        t = np.array([target.stem_tangent.x, target.stem_tangent.y, target.stem_tangent.z])
        seed = np.array([1., 0, 0]) if abs(t[0]) < .8 else np.array([0., 1, 0])
        x = np.cross(seed, t); x /= np.linalg.norm(x)
        q = Rotation.from_matrix(np.column_stack((x, np.cross(t, x), t))).as_quat().tolist()
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
        contact.primitive_poses = [p]
        scene.world.collision_objects.append(contact)
        if target.obstacle_centers:
            obstacles = CollisionObject(id=prefix+'_cloud')
            obstacles.header.frame_id = 'world'; obstacles.operation = CollisionObject.ADD
            for centre in target.obstacle_centers:
                obstacles.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX,
                    dimensions=[target.obstacle_size_m]*3))
                pose = Pose(); pose.position = copy.deepcopy(centre); pose.orientation.w = 1.
                obstacles.primitive_poses.append(pose)
            scene.world.collision_objects.append(obstacles)
        self.created_objects = [o.id for o in scene.world.collision_objects]
        acm = copy.deepcopy(self.original_acm)
        if contact.id in acm.entry_names:
            raise ValueError('Target collision ID already exists')
        old_count = len(acm.entry_names)
        acm.entry_names.append(contact.id)
        for row in acm.entry_values:
            row.enabled.append(False)
        acm.entry_values.append(AllowedCollisionEntry(enabled=[False]*(old_count+1)))
        for jaw in ('jaw', 'jaw_opposite'):
            if jaw not in acm.entry_names:
                n = len(acm.entry_names)
                acm.entry_names.append(jaw)
                for row in acm.entry_values:
                    row.enabled.append(False)
                acm.entry_values.append(AllowedCollisionEntry(enabled=[False]*(n+1)))
            i, j = acm.entry_names.index(jaw), acm.entry_names.index(contact.id)
            acm.entry_values[i].enabled[j] = acm.entry_values[j].enabled[i] = True
        scene.allowed_collision_matrix = acm
        self.apply(scene)

    def cleanup(self):
        if not self.created_objects and self.original_acm is None:
            return
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [CollisionObject(id=name, operation=CollisionObject.REMOVE)
                                         for name in self.created_objects]
        if self.original_acm is not None:
            scene.allowed_collision_matrix = self.original_acm
        try:
            self.apply(scene, cleanup=True)
        finally:
            self.created_objects, self.original_acm = [], None

    @staticmethod
    def endpoint(start, trajectory):
        state = copy.deepcopy(start)
        end = trajectory.joint_trajectory
        values = dict(zip(state.joint_state.name, state.joint_state.position))
        values.update(zip(end.joint_names, end.points[-1].positions))
        state.joint_state.name = list(values)
        state.joint_state.position = list(values.values())
        return state

    def check_trajectory(self, trajectory):
        traj = trajectory.joint_trajectory
        if not traj.points or not traj.joint_names or len(set(traj.joint_names)) != len(traj.joint_names):
            raise ValueError('Planner returned empty/invalid trajectory')
        if any(name not in JOINTS for name in traj.joint_names):
            raise ValueError('Unexpected trajectory joint')
        previous_time = -1.
        for point in traj.points:
            duration = point.time_from_start.sec + point.time_from_start.nanosec*1e-9
            if duration < 0 or duration <= previous_time or len(point.positions) != len(traj.joint_names):
                raise ValueError('Trajectory needs increasing timestamps and matching joint vectors')
            if not np.isfinite(point.positions).all():
                raise ValueError('Nonfinite trajectory')
            for name, value in zip(traj.joint_names, point.positions):
                if not self.limits[name][0]-1e-5 <= value <= self.limits[name][1]+1e-5:
                    raise ValueError(f'Trajectory exceeds joint {name} limits')
            previous_time = duration
        if previous_time <= 0:
            raise ValueError('Trajectory has no executable duration')

    def plan_pregrasp(self, pose, start):
        request = GetMotionPlan.Request()
        req = request.motion_plan_request
        req.group_name, req.pipeline_id = 'arm', 'ompl'
        req.planner_id = 'RRTConnect'
        req.start_state = start
        req.num_planning_attempts = 2
        req.allowed_planning_time = 5.
        req.max_velocity_scaling_factor = .15
        req.max_acceleration_scaling_factor = .15
        req.workspace_parameters.header.frame_id = 'world'
        req.workspace_parameters.min_corner.x = req.workspace_parameters.min_corner.y = -2.
        req.workspace_parameters.min_corner.z = -1.
        req.workspace_parameters.max_corner.x = req.workspace_parameters.max_corner.y = 2.
        req.workspace_parameters.max_corner.z = 2.
        constraints = Constraints(name='stem_pregrasp')
        position = PositionConstraint(link_name='tcp', weight=1.)
        position.header.frame_id = 'world'
        position.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[.003])]
        region_pose = Pose(); region_pose.position = copy.deepcopy(pose.position); region_pose.orientation.w = 1.
        position.constraint_region.primitive_poses = [region_pose]
        orientation = OrientationConstraint(link_name='tcp', orientation=copy.deepcopy(pose.orientation), weight=1.)
        orientation.header.frame_id = 'world'
        orientation.absolute_x_axis_tolerance = .02
        orientation.absolute_y_axis_tolerance = .02
        orientation.absolute_z_axis_tolerance = .02
        constraints.position_constraints, constraints.orientation_constraints = [position], [orientation]
        req.goal_constraints = [constraints]
        response = self.call(self.plan_service, request, 15).motion_plan_response
        if response.error_code.val != 1:
            detail = getattr(response.error_code, 'message', '')
            raise RuntimeError(f'Pregrasp planning failed: MoveIt {response.error_code.val} {detail}')
        self.check_trajectory(response.trajectory)
        self.check_collision_path(response.trajectory, start)
        return response.trajectory

    def check_collision_path(self, trajectory, start):
        """Check the whole robot, including interpolated controller positions."""
        path = trajectory.joint_trajectory
        initial = dict(zip(start.joint_state.name, start.joint_state.position))
        for index, values in enumerate(joint_samples(initial, path.joint_names,
                [point.positions for point in path.points])):
            state = copy.deepcopy(start)
            state.joint_state.position = [values[n] for n in state.joint_state.name]
            response = self.call(self.validity_service, GetStateValidity.Request(robot_state=state))
            if not response.valid:
                contacts = ', '.join(f'{c.contact_body_1}/{c.contact_body_2}' for c in response.contacts[:3])
                raise RuntimeError(f'Whole-robot path collides at sample {index}: {contacts}')

    def cartesian(self, pose, start):
        request = GetCartesianPath.Request()
        request.header.frame_id = 'world'
        request.start_state = start
        request.group_name, request.link_name = 'arm', 'tcp'
        request.waypoints = [pose]
        request.max_step, request.jump_threshold = .002, 2.
        request.avoid_collisions = True
        # Jazzy distributions differ in additional speed/jump fields.
        for field, value in [('prismatic_jump_threshold', .01), ('revolute_jump_threshold', .20),
                             ('max_velocity_scaling_factor', .10), ('max_acceleration_scaling_factor', .10),
                             ('cartesian_speed_limited_link', 'tcp'), ('max_cartesian_speed', .01)]:
            if hasattr(request, field):
                setattr(request, field, value)
        response = self.call(self.cartesian_service, request, 15)
        if response.error_code.val != 1 or response.fraction < .9999:
            raise RuntimeError(f'Incomplete Cartesian approach: {response.fraction:.3f}, code {response.error_code.val}')
        self.check_trajectory(response.solution)
        self.check_collision_path(response.solution, start)
        # Independent jump check also covers older service implementations.
        traj = response.solution.joint_trajectory
        delta = np.abs(np.diff(np.asarray([p.positions for p in traj.points]), axis=0))
        maximum = np.array([.01 if n == 'rail_joint' else .20 for n in traj.joint_names])
        if len(delta) and np.any(delta > maximum):
            raise RuntimeError('Cartesian path has an excessive joint jump')
        # Guarantee a deliberately slow approach even if velocity scaling fields
        # are unavailable: conservatively stretch all timing by at least 3x.
        for point in traj.points:
            seconds = (point.time_from_start.sec + point.time_from_start.nanosec*1e-9)*3
            point.time_from_start = Duration(sec=int(seconds), nanosec=int(seconds % 1 * 1e9))
            point.velocities = [v/3 for v in point.velocities]
            point.accelerations = [v/9 for v in point.accelerations]
        return response.solution

    def plan_pair(self, target, index, retreat):
        start = self.state(target.jaw_opening_m)
        pre = self.plan_pregrasp(target.pregrasp_poses[index], start)
        after_pre = self.endpoint(start, pre)
        approach = self.cartesian(target.grasp_poses[index], after_pre)
        after_grasp = self.endpoint(after_pre, approach)
        # Closing changes collision geometry too. Validate every jaw position
        # before any movement, retaining all off-stem leaf/branch obstacles.
        for opening in np.linspace(target.jaw_opening_m, 0., 10):
            state = copy.deepcopy(after_grasp)
            state.joint_state.position[state.joint_state.name.index('6')] = float(opening)
            valid = self.call(self.validity_service, GetStateValidity.Request(robot_state=state))
            if not valid.valid:
                contacts = ', '.join(f'{c.contact_body_1}/{c.contact_body_2}' for c in valid.contacts[:3])
                raise RuntimeError(f'Jaw closure at {opening:.4f} m would hit non-contact geometry: {contacts}')
        retreat_trajectory = None
        if retreat:
            after_grasp.joint_state.position[after_grasp.joint_state.name.index('6')] = 0.
            # Reverse the actual complete approach, not the tolerance region
            # requested for pregrasp. Re-check the path with CLOSED jaws.
            retreat_trajectory = copy.deepcopy(approach)
            path = retreat_trajectory.joint_trajectory
            total = path.points[-1].time_from_start
            total = total.sec + total.nanosec*1e-9
            path.points = list(reversed(path.points))
            for point in path.points:
                seconds = total-(point.time_from_start.sec+point.time_from_start.nanosec*1e-9)
                point.time_from_start = Duration(sec=int(seconds), nanosec=int(seconds % 1 * 1e9))
                point.velocities = [-v for v in point.velocities]
                state = copy.deepcopy(after_grasp)
                values = dict(zip(state.joint_state.name, state.joint_state.position))
                values.update(zip(path.joint_names, point.positions))
                state.joint_state.position = [values[n] for n in state.joint_state.name]
                response = self.call(self.validity_service, GetStateValidity.Request(robot_state=state))
                if not response.valid:
                    raise RuntimeError('Closed-jaw retreat collides with the current scene')
            self.check_trajectory(retreat_trajectory)
            self.check_collision_path(retreat_trajectory, after_grasp)
        display = DisplayTrajectory(trajectory_start=start, trajectory=[pre, approach])
        if retreat_trajectory:
            display.trajectory.append(retreat_trajectory)
        self.display.publish(display)
        return start, pre, approach, retreat_trajectory

    def execute(self, trajectory, expected_start):
        self.check_start(expected_start)
        # Revalidate against the current scene immediately before sending it.
        self.check_trajectory(trajectory)
        self.check_collision_path(trajectory, self.state())
        goal = ExecuteTrajectory.Goal(trajectory=trajectory)
        # Jazzy's execution manager compares this vector with std::includes,
        # which requires sorted names when controller management is disabled.
        goal.controller_names = sorted(['six_motor_controller', 'rail_controller'])
        end = trajectory.joint_trajectory.points[-1].time_from_start
        result = self.run_action(self.execute_client, goal, end.sec+end.nanosec*1e-9+20)
        if result.error_code.val != 1:
            raise RuntimeError(f'MoveIt execution failed: {result.error_code.val}')
        expected = self.endpoint(expected_start, trajectory)
        self.check_start(expected)
        return expected

    def check_start(self, expected):
        actual = self.state()
        current = dict(zip(actual.joint_state.name, actual.joint_state.position))
        for name, value in zip(expected.joint_state.name, expected.joint_state.position):
            tolerance = .003 if name in ('rail_joint', '6') else .035
            if abs(current[name]-value) > tolerance:
                raise RuntimeError(f'Joint {name} deviates from planned state')

    def jaw(self, opening):
        if not 0 <= opening <= .017:
            raise ValueError('Jaw opening outside current model range')
        start = self.state()
        current = dict(zip(start.joint_state.name, start.joint_state.position))
        for values in joint_samples(current, ['6'], [[opening]]):
            state = copy.deepcopy(start)
            state.joint_state.position = [values[n] for n in state.joint_state.name]
            response = self.call(self.validity_service, GetStateValidity.Request(robot_state=state))
            if not response.valid:
                raise RuntimeError('Jaw sweep collides with the current scene')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['6']
        goal.trajectory.points = [JointTrajectoryPoint(positions=[opening], time_from_start=Duration(sec=2))]
        result = self.run_action(self.jaw_client, goal, 20)
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError(f'Jaw motion failed: {result.error_string}')
        actual = self.state()
        if abs(actual.joint_state.position[-1]-opening) > .002:
            raise RuntimeError('Jaw feedback does not match requested opening')

    def arrival(self, target_pose, contact_pose=None, contact_depth=.015, tolerance=.002):
        request = GetPositionFK.Request()
        request.header.frame_id = 'world'
        request.fk_link_names = ['tcp']
        request.robot_state = self.state()
        response = self.call(self.fk_service, request)
        if response.error_code.val != 1 or not response.pose_stamped:
            raise RuntimeError('Cannot verify TCP arrival with FK')
        actual = response.pose_stamped[0]
        v = lambda p: np.array([p.position.x, p.position.y, p.position.z])
        q = lambda p: Rotation.from_quat([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
        if np.linalg.norm(v(actual.pose)-v(target_pose)) > tolerance or (q(actual.pose).inv()*q(target_pose)).magnitude() > np.deg2rad(2):
            raise RuntimeError('TCP is outside the task arrival tolerance')
        if contact_pose is not None:
            actual_contact = v(actual.pose)-q(actual.pose).as_matrix()[:, 2]*contact_depth
            if np.linalg.norm(actual_contact-v(contact_pose)) > tolerance:
                raise RuntimeError('15 mm contact zone is outside arrival tolerance')
        return actual
