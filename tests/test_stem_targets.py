"""Meaningful geometry tests; private PLY data and ROS are not required."""
from pathlib import Path
import sys
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/perception/tuwrc_stem_targets'))
sys.path.insert(0, str(ROOT/'src/robot_control/tuwrc_stem_grasp_planner'))
from tuwrc_stem_targets.cloud_io import load_ply
from tuwrc_stem_targets.detector import detect
from tuwrc_stem_targets.geometry import grasp_rotation, jaw_collision, transform_pose, validate_transform
from tuwrc_stem_grasp_planner.scene import farm_primitives


def plant(leaves=True, inclined=False, gap=False):
    theta, z = np.meshgrid(np.linspace(0, 2*np.pi, 16, endpoint=False), np.arange(.10, .225, .001))
    stem = np.column_stack((.002*np.cos(theta).ravel(), .002*np.sin(theta).ravel(), z.ravel()))
    if gap:
        stem = stem[(stem[:, 2] < .16) | (stem[:, 2] > .195)]
    points = stem
    if leaves:
        x, y = np.meshgrid(np.arange(.002, .055, .001), np.arange(-.012, .013, .001))
        leaves_at_nodes = []
        for height in (.14, .20):
            leaf = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, height)))
            leaves_at_nodes.extend((leaf, leaf*[-1, 1, 1]))
        points = np.vstack((points, *leaves_at_nodes))
    rotation = Rotation.from_euler('y', 20 if inclined else 0, degrees=True).as_matrix()
    points = points @ rotation.T
    return points, np.tile([.3, .7, .2], (len(points), 1)), rotation


def config(**extra):
    return dict(units='m', frame_id='test', up_axis=[0, 0, 1], **extra)


@pytest.mark.parametrize('inclined', [False, True])
def test_automatic_above_second_node_grasp(inclined):
    xyz, rgb, rotation = plant(inclined=inclined)
    result, _ = detect(xyz, rgb, config())
    assert result['status'] == 'ok', result['reason']
    candidate = result['candidates'][0]
    centre = rotation @ np.array([0, 0, .145])
    assert np.linalg.norm(np.array(candidate['point'])-centre) < .005
    assert abs(np.dot(np.array(candidate['point'])-candidate['node'], rotation[:, 2])-.005) < .001
    assert candidate['selection_mode'] == 'automatic'
    assert candidate['poses']


def test_no_leaf_is_not_an_automatic_target():
    xyz, rgb, _ = plant(leaves=False)
    result, _ = detect(xyz, rgb, config())
    assert result['status'] == 'insufficient_nodes'
    assert not result['candidates']


def test_flat_leaf_boundary_is_not_a_stem_grasp():
    y, z = np.meshgrid(np.arange(-.025, .026, .001), np.arange(.10, .225, .001))
    points = np.column_stack((np.zeros(y.size), y.ravel(), z.ravel()))
    result, _ = detect(points, np.tile([.3, .7, .2], (len(points), 1)), config())
    assert not result['candidates']


def test_manual_node_is_explicit_and_needs_stem():
    xyz, rgb, _ = plant(leaves=False)
    result, _ = detect(xyz, rgb, config(node_hints_m=[[0, 0, .14], [0, 0, .20]]))
    assert result['status'] == 'ok'
    assert all(c['selection_mode'] == 'annotated' for c in result['candidates'])
    empty, _ = detect(xyz[:0], rgb[:0], config(node_hints_m=[[0, 0, .14], [0, 0, .20]]))
    assert empty['status'] != 'ok'


def test_occlusion_does_not_create_a_supported_cut():
    xyz, rgb, _ = plant(gap=True)
    result, _ = detect(xyz, rgb, config(node_hints_m=[[0, 0, .14], [0, 0, .20]]))
    assert not result['candidates']


def test_units_and_orientation_are_explicit():
    xyz, rgb, _ = plant()
    with pytest.raises(ValueError):
        detect(xyz, rgb, dict(frame_id='test', up_axis=[0, 0, 1]))
    with pytest.raises(ValueError):
        detect(xyz, rgb, config(jaw_opening_m=.034))
    metres, _ = detect(xyz, rgb, config())
    millimetres, _ = detect(xyz*1000, rgb, {**config(), 'units': 'mm'})
    assert metres['status'] == millimetres['status']
    np.testing.assert_allclose(metres['candidates'][0]['point'], millimetres['candidates'][0]['point'], atol=.001)


def test_gripper_axes_and_box_clearance():
    rotation = grasp_rotation([0, 0, 1], [0, -1, 0])
    np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-12)
    assert np.isclose(np.linalg.det(rotation), 1)
    point_on_jaw = rotation @ [.023, 0, -.05]
    assert jaw_collision(np.array([point_on_jaw]), np.zeros(3), rotation, .017)
    assert not jaw_collision(np.zeros((1, 3)), np.zeros(3), rotation, .017)


def test_known_rigid_transform_and_invalid_scale():
    matrix = np.eye(4); matrix[:3, :3] = Rotation.from_euler('z', 90, degrees=True).as_matrix()
    matrix[:3, 3] = [1, 2, 3]
    transformed = transform_pose(dict(position=[1, 0, 0], orientation_xyzw=[0, 0, 0, 1]), validate_transform(matrix))
    np.testing.assert_allclose(transformed['position'], [1, 3, 3])
    matrix[0, 0] = 2
    with pytest.raises(ValueError):
        validate_transform(matrix)


def test_ply_validates_header_and_data(tmp_path):
    path = tmp_path/'cloud.ply'
    header = 'ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\nend_header\n'
    path.write_text(header+'0 0 0\n1 2 3\n')
    xyz, rgb = load_ply(path)
    assert xyz.shape == rgb.shape == (2, 3)
    path.write_text(header+'0 0 0\n')
    with pytest.raises(ValueError):
        load_ply(path)
    path.write_text(header+'0 0 0\nnan 2 3\n')
    with pytest.raises(ValueError):
        load_ply(path)


def test_farm_collision_geometry_comes_from_model():
    xml = '''<robot><link name="farm"><visual><origin xyz="1 0 0"/><geometry><box size="1 2 3"/></geometry></visual>
    <visual><geometry><cylinder length="0.006" radius="0.026"/></geometry></visual></link>
    <joint name="world_to_farm"><parent link="world"/><origin xyz="0 2 0"/></joint></robot>'''
    primitives = farm_primitives(xml)
    assert len(primitives) == 1  # Hole markers do not become solids.
    assert primitives[0][1] == [1, 2, 3]
    np.testing.assert_allclose(primitives[0][2][:3, 3], [1, 2, 0])
