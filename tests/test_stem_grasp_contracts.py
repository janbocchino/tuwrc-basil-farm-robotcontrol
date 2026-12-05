"""Execution gates and target geometry checked without a ROS installation."""
import copy
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/robot_control/tuwrc_stem_grasp_planner'))
from tuwrc_stem_grasp_planner.contracts import validate_target, validate_capture_response


def pose(z):
    # TCP +Y follows world +Z and TCP +Z approaches world -Y.
    return NS(position=NS(x=0., y=0., z=z),
              orientation=NS(x=2**-.5, y=0., z=0., w=2**-.5))


def target():
    contact = pose(.15)
    grasp, pre = pose(.15), pose(.15)
    grasp.position.y = -.015
    pre.position.y = .035
    return NS(header=NS(frame_id='test', stamp=NS(sec=100, nanosec=0)),
              target_id='one', source_id='fixture', station_id='plant_00', scan_id='test_scan',
              selection_rule='above_second_node_v1', selection_mode='automatic', top_observed=True, position_uncertainty_m=.0005,
              above_node_clearance_m=.005, grasp_contact_depth_m=.015, replay=True, registration_verified=False,
              confidence=.8, stem_diameter_m=.004, jaw_opening_m=.017,
              stem_tangent=NS(x=0., y=0., z=1.), node_pose=pose(.145), first_node_pose=pose(.20),
              cut_pose=pose(.15), contact_poses=[contact],
              grasp_poses=[grasp], pregrasp_poses=[pre])


def test_recorded_targets_remain_plan_or_mock_only():
    value = target()
    validate_target(value, 'plan', 100)
    validate_target(value, 'mock', 100)
    with pytest.raises(ValueError, match='disabled'):
        validate_target(value, 'hardware', 100)
    with pytest.raises(ValueError, match='live'):
        validate_target(value, 'hardware', 100, allow_hardware=True)


def test_live_target_freshness_and_registration():
    value = target(); value.replay = False; value.registration_verified = True
    validate_target(value, 'hardware', 101, allow_hardware=True)
    for now in [99, 110]:
        with pytest.raises(ValueError, match='stale|future'):
            validate_target(value, 'hardware', now, allow_hardware=True)


@pytest.mark.parametrize('bad', ['station', 'scan', 'view', 'stale', 'future', 'frame', 'mode', 'uncertainty'])
def test_capture_cannot_cross_task_or_time_boundaries(bad):
    capture = NS(success=True, message='', station_id='plant_00', scan_id='scan_one', view_count=1,
        simulated=True, registration_verified=False, depth_error_bound_m=.0005, registration_error_bound_m=0.,
        cloud=NS(header=NS(frame_id='world', stamp=NS(sec=100, nanosec=1))))
    validate_capture_response(capture, 'plant_00','scan_one',1,100_000_000_000,101_000_000_000,'mock')
    if bad == 'station': capture.station_id='plant_01'
    if bad == 'scan': capture.scan_id='previous_scan'
    if bad == 'view': capture.view_count=2
    if bad == 'stale': capture.cloud.header.stamp.sec=99
    if bad == 'future': capture.cloud.header.stamp.sec=110
    if bad == 'frame': capture.cloud.header.frame_id='unregistered'
    if bad == 'mode': capture.simulated=False
    if bad == 'uncertainty': capture.depth_error_bound_m=float('nan')
    with pytest.raises(ValueError):
        validate_capture_response(capture,'plant_00','scan_one',1,100_000_000_000,101_000_000_000,'mock')


@pytest.mark.parametrize('bad', ['units', 'quaternion', 'opening', 'nan', 'approach', 'above_node', 'different_centres'])
def test_invalid_target_cannot_reach_execution(bad):
    value = target()
    if bad == 'units': value.stem_diameter_m = 4.
    if bad == 'quaternion': value.grasp_poses[0].orientation.w = 9.
    if bad == 'opening': value.jaw_opening_m = .034
    if bad == 'nan': value.grasp_poses[0].position.x = float('nan')
    if bad == 'approach': value.pregrasp_poses[0].position.y = -.05
    if bad == 'above_node': value.node_pose.position.z = .17
    if bad == 'different_centres':
        second, pre = copy.deepcopy(value.grasp_poses[0]), copy.deepcopy(value.pregrasp_poses[0])
        second.position.x = pre.position.x = .02
        value.grasp_poses.append(second); value.pregrasp_poses.append(pre); value.contact_poses.append(copy.deepcopy(value.contact_poses[0]))
    with pytest.raises(ValueError):
        validate_target(value, 'mock', 100)
