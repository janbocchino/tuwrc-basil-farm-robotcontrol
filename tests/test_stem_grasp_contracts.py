"""Execution gates and target geometry checked without a ROS installation."""
import copy
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/robot_control/tuwrc_stem_grasp_planner'))
from tuwrc_stem_grasp_planner.contracts import validate_target


def pose(z):
    # TCP +Y follows world +Z and TCP +Z approaches world -Y.
    return NS(position=NS(x=0., y=0., z=z),
              orientation=NS(x=2**-.5, y=0., z=0., w=2**-.5))


def target():
    grasp, pre = pose(.15), pose(.15)
    pre.position.y = .05
    return NS(header=NS(frame_id='test', stamp=NS(sec=100, nanosec=0)),
              target_id='one', source_id='fixture', replay=True, registration_verified=False,
              confidence=.8, stem_diameter_m=.004, jaw_opening_m=.017,
              stem_tangent=NS(x=0., y=0., z=1.), node_pose=pose(.17),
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


@pytest.mark.parametrize('bad', ['units', 'quaternion', 'opening', 'nan', 'approach', 'above_node', 'different_centres'])
def test_invalid_target_cannot_reach_execution(bad):
    value = target()
    if bad == 'units': value.stem_diameter_m = 4.
    if bad == 'quaternion': value.grasp_poses[0].orientation.w = 9.
    if bad == 'opening': value.jaw_opening_m = .034
    if bad == 'nan': value.grasp_poses[0].position.x = float('nan')
    if bad == 'approach': value.pregrasp_poses[0].position.y = -.05
    if bad == 'above_node': value.node_pose.position.z = .13
    if bad == 'different_centres':
        second, pre = copy.deepcopy(value.grasp_poses[0]), copy.deepcopy(value.pregrasp_poses[0])
        second.position.x = pre.position.x = .02
        value.grasp_poses.append(second); value.pregrasp_poses.append(pre)
    with pytest.raises(ValueError):
        validate_target(value, 'mock', 100)
