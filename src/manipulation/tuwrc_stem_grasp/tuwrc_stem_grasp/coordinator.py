"""Plant ID → planned observation travel → fresh scan → above-N2 grasp."""
import copy
from pathlib import Path
import threading
import time
import uuid

import numpy as np
import yaml
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tuwrc_interfaces.action import GraspStem, HarvestPlant
from tuwrc_interfaces.srv import CapturePlant, DetectStemTarget, VerifyGrasp
from tuwrc_stem_targets.ros_support import point, ros_pose
from tuwrc_stem_grasp_planner.moveit_client import Cancelled, MoveItClient
from tuwrc_stem_grasp_planner.stations import station_table
from tuwrc_stem_grasp_planner.contracts import validate_capture_response


class HarvestCoordinator(Node):
    def __init__(self):
        super().__init__('tuwrc_harvest_coordinator')
        share = Path(get_package_share_directory('tuwrc_stem_grasp'))
        self.declare_parameter('station_config', str(share/'config/plant_stations.yaml'))
        self.declare_parameter('farm_layout', str(share/'config/farm_layout.yaml'))
        self.declare_parameter('allow_hardware', False)
        self.planner = MoveItClient(self); self.busy = threading.Lock()
        group = ReentrantCallbackGroup()
        self.capture_client = self.create_client(CapturePlant, '/harvest/capture', callback_group=group)
        self.detect_client = self.create_client(DetectStemTarget, '/harvest/detect', callback_group=group)
        self.verify_client = self.create_client(VerifyGrasp, '/harvest/verify_grasp', callback_group=group)
        self.grasp_client = ActionClient(self, GraspStem, '/grasp_stem', callback_group=group)
        self.action = ActionServer(self, HarvestPlant, '/harvest_plant',
            execute_callback=self.execute, goal_callback=self.accept,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)

    def accept(self, goal):
        if goal.mode not in ('plan', 'mock', 'hardware') or not goal.station_id:
            return GoalResponse.REJECT
        if goal.mode == 'hardware' and not self.get_parameter('allow_hardware').value:
            return GoalResponse.REJECT
        if not self.busy.acquire(blocking=False):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def settle(self, seconds):
        if not .2 <= seconds <= 5:
            raise ValueError('Settle time must be 0.2–5 seconds')
        deadline = time.monotonic()+10
        stable_since = time.monotonic()
        previous = np.array(self.planner.state().joint_state.position)
        while time.monotonic()-stable_since < seconds:
            if self.planner.cancelled():
                raise Cancelled('Harvest cancelled while settling')
            if time.monotonic() > deadline:
                raise RuntimeError('Robot did not settle')
            time.sleep(.05)
            current = np.array(self.planner.state().joint_state.position)
            if np.max(np.abs(current-previous)) > .0005:
                stable_since = time.monotonic()
            previous = current

    def execute(self, handle):
        result = HarvestPlant.Result(); terminal = 'aborted'; stage = 'validate'
        self.planner.cancelled = lambda: handle.is_cancel_requested
        def feedback(name, view=0, progress=0.):
            nonlocal stage
            stage = name
            handle.publish_feedback(HarvestPlant.Feedback(stage=name, view_index=view, progress=float(progress)))
            if handle.is_cancel_requested:
                raise Cancelled('Harvest cancelled')
        try:
            feedback('validate')
            settings = yaml.safe_load(Path(self.get_parameter('station_config').value).read_text())
            layout = yaml.safe_load(Path(self.get_parameter('farm_layout').value).read_text())
            if (not np.isclose(settings['above_node_clearance_m'], .005)
                    or not np.isclose(settings['grasp_contact_depth_m'], .015)):
                raise ValueError('Station task settings must agree with the 5 mm / 15 mm target policy')
            mode = handle.request.mode
            if mode != 'plan':
                for client in (self.capture_client, self.detect_client, self.verify_client):
                    if not client.wait_for_service(timeout_sec=3):
                        raise RuntimeError(f'Missing workflow service: {client.srv_name}')
            self.planner.initialise(mode)
            stations = station_table(self.planner.urdf, layout, settings)
            if handle.request.station_id not in stations:
                raise ValueError('Unknown plant station')
            station = stations[handle.request.station_id]
            # Optional overrides are for controlled fixture/commissioning configs;
            # defaults always derive station positions from docs + current model.
            override = settings.get('overrides', {}).get(handle.request.station_id, {})
            station = {**station, **override}
            result.scan_id = 'scan_'+uuid.uuid4().hex
            max_views = min(settings['max_views'], len(station['views']))
            if not 1 <= max_views <= 6:
                raise ValueError('Need 1–6 observation views')
            first_capture_after = None
            for view in range(max_views):
                feedback('plan_observation', view, .05+.15*view)
                observation = ros_pose(station['views'][view])
                start = self.planner.state(opening=.017)
                trajectory = self.planner.plan_pregrasp(observation, start)
                if mode == 'plan':
                    result.success, result.outcome = True, 'observation_plan_ready'
                    result.message = 'Observation travel planned; no motion or capture requested'
                    terminal = 'succeeded'; break
                feedback('move_to_observe', view, .10+.15*view)
                self.planner.jaw(.017)
                self.planner.execute(trajectory, start)
                self.planner.arrival(observation, tolerance=.005)
                feedback('settle', view, .15+.15*view)
                self.settle(settings['settle_seconds'])
                not_before = self.get_clock().now().to_msg()
                if first_capture_after is None:
                    first_capture_after = not_before.sec*1_000_000_000+not_before.nanosec
                feedback('capture', view, .18+.15*view)
                capture = self.planner.call(self.capture_client, CapturePlant.Request(
                    station_id=handle.request.station_id, scan_id=result.scan_id,
                    not_before=not_before, reset=view == 0,
                    roi_min=point(station['roi_min']), roi_max=point(station['roi_max'])), timeout=20)
                validate_capture_response(capture, handle.request.station_id, result.scan_id, view+1,
                    first_capture_after, self.get_clock().now().nanoseconds, mode)
                feedback('analyse', view, .22+.15*view)
                request = DetectStemTarget.Request(station_id=capture.station_id, scan_id=capture.scan_id,
                    cloud=capture.cloud, simulated=capture.simulated,
                    registration_verified=capture.registration_verified, depth_error_bound_m=capture.depth_error_bound_m,
                    registration_error_bound_m=capture.registration_error_bound_m)
                request.up_axis.z = 1.
                detection = self.planner.call(self.detect_client, request, timeout=30)
                if not detection.success:
                    result.message = detection.outcome+': '+detection.message
                    feedback('rescan_required', view, .25+.15*view)
                    continue
                target = detection.target
                if target.station_id != handle.request.station_id or target.scan_id != result.scan_id:
                    raise ValueError('Detector returned a target for another plant/scan')
                result.target = target
                feedback('grasp', view, .70)
                grasp = self.planner.run_action(self.grasp_client, GraspStem.Goal(
                    target=target, mode=mode, retreat=handle.request.retreat, require_verification=True), timeout=240)
                result.success, result.outcome, result.message = grasp.success, grasp.outcome, grasp.message
                result.grasp_verified = grasp.grasp_verified
                result.verification_evidence = grasp.verification_evidence
                if not result.success or not result.grasp_verified:
                    raise RuntimeError('Grasp was not verified: '+result.message)
                terminal = 'succeeded'; break
            else:
                result.outcome = 'insufficient_scan'
                result.message = 'No supported above-N2 target after all configured views: '+result.message
            if terminal == 'succeeded':
                feedback('done', progress=1.)
        except Cancelled as exc:
            result.success = False
            terminal = 'canceled'; result.outcome, result.message = 'cancelled', str(exc)
        except Exception as exc:
            result.success = False
            result.outcome, result.message = stage+'_failed', str(exc)
            self.get_logger().error(result.message)
        finally:
            self.planner.cancelled = lambda: False
            if terminal == 'succeeded': handle.succeed()
            elif terminal == 'canceled': handle.canceled()
            else: handle.abort()
            self.busy.release()
        return result


def main(args=None):
    rclpy.init(args=args); node = HarvestCoordinator(); executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
