"""Capture timing, image geometry, sparse stems, and scan identity without ROS."""
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/perception/tuwrc_stem_targets'))
sys.path.insert(0, str(ROOT/'src/robot_control/tuwrc_stem_grasp_planner'))
from tuwrc_stem_targets.rgbd import image_array, camera_matrix, unproject, Frame, ScanAccumulator, check_motion, temporal_median, check_depth_stability
from tuwrc_stem_targets.geometry import contact_to_tip, grasp_rotation
from tuwrc_stem_targets.skeleton import principal_path
from tuwrc_stem_grasp_planner.stations import station_table


def test_image_stride_endianness_and_units():
    raw = np.array([[1000, 2000, 0], [3000, 4000, 0]], dtype='>u2')
    msg = NS(encoding='16UC1', height=2, width=2, step=6, is_bigendian=True, data=raw.tobytes())
    np.testing.assert_allclose(image_array(msg), [[1, 2], [3, 4]])
    msg.step = 2
    with pytest.raises(ValueError): image_array(msg)


def test_geometry_mismatch_is_not_resized_or_assumed_registered():
    info = NS(height=2, width=2, header=NS(frame_id='optical'), d=[0.]*5,
              k=[2., 0, 1, 0, 2, 1, 0, 0, 1])
    camera_matrix(info, (2, 2), 'optical')
    with pytest.raises(ValueError): camera_matrix(info, (4, 4), 'optical')
    with pytest.raises(ValueError): camera_matrix(info, (2, 2), 'depth_unaligned')
    info.d[0] = .1
    with pytest.raises(ValueError): camera_matrix(info, (2, 2), 'optical')


def test_known_depth_unprojects_to_world():
    depth = np.full((2, 2), .2); rgb = np.zeros((2, 2, 3), dtype=np.uint8)
    transform = np.eye(4); transform[:3, 3] = [1, 2, 3]
    xyz, _ = unproject(depth, rgb, np.eye(3), transform)
    np.testing.assert_allclose(xyz[0], [1, 2, 3.2])


def frame(stamp=200):
    return Frame(np.full((2, 2), .2), np.zeros((2, 2, 3), dtype=np.uint8),
                 np.eye(3), np.eye(4), stamp, stamp+1, 'optical')


def test_scan_identity_freshness_and_transactional_validation():
    scan = ScanAccumulator(); scan.add('plant_00', 'scan_one', [frame()], 100, reset=True)
    with pytest.raises(ValueError, match='Wrong station'):
        scan.add('plant_01', 'scan_two', [frame(300)], 250)
    with pytest.raises(ValueError, match='stale'):
        scan.add('plant_00', 'scan_one', [frame(200)], 250)
    with pytest.raises(ValueError, match='new scan'):
        scan.add('plant_00', 'scan_one', [frame(300)], 250, reset=True)
    assert scan.views == 1 and len(scan.frames) == 1
    scan.add('plant_01', 'scan_two', [frame(400)], 350, reset=True)
    assert scan.station_id == 'plant_01' and len(scan.frames) == 1


def test_intermediate_motion_cannot_hide_behind_equal_endpoints():
    middle = np.eye(4); middle[0, 3] = .01
    with pytest.raises(ValueError, match='moved'):
        check_motion([np.eye(4), middle, np.eye(4)])


def test_large_depth_changes_require_a_new_scan():
    frames = [frame(200+i*100) for i in range(3)]
    for f in frames:
        f.depth = np.full((20, 20), .2, dtype=np.float32)
    frames[1].depth[:, :10] = .21
    with pytest.raises(ValueError, match='changed'):
        check_depth_stability(frames)


def test_union_keeps_foreground_lost_by_median():
    # A thin stem occupies a pixel in one frame; valid background wins median.
    one, two, three = frame(200), frame(300), frame(400)
    one.depth[0, 0] = .18
    assert temporal_median([one.depth, two.depth, three.depth])[0, 0] == pytest.approx(.2)
    scan = ScanAccumulator(); scan.add('plant', 'scan', [one, two, three], 100, reset=True)
    xyz, _ = scan.union([-1, -1, 0], [1, 1, 1])
    assert np.any(np.isclose(xyz[:, 2], .18))


@pytest.mark.parametrize('angle', [0, 35, 90])
def test_contact_zone_is_fifteen_mm_behind_rotated_tips(angle):
    rotation = Rotation.from_euler('xyz', [angle, 20, -40], degrees=True).as_matrix()
    contact = np.array([.1, -.3, .25]); tip = contact_to_tip(contact, rotation)
    np.testing.assert_allclose(tip-rotation[:, 2]*.015, contact)


def test_skeleton_exposes_gaps_instead_of_fabricating_observations():
    z = np.r_[np.arange(.1, .14, .001), np.arange(.147, .22, .001)]
    points = np.vstack([np.c_[np.full(len(z), x), np.zeros(len(z)), z] for x in [-.001, 0, .001]])
    path = principal_path(points, np.array([0, 0, 1]))
    assert not path['observed'].all()


@pytest.mark.parametrize('direction', [1, -1])
def test_station_positions_use_documented_holes_and_pipe_direction(direction):
    black, white = (1-direction)/2, (1+direction)/2
    xml = f'''<robot><link name="farm"><visual><origin xyz="0.5 0 0.3" rpy="0 1.57079632679 0"/>
    <geometry><cylinder length="1" radius=".055"/></geometry></visual>
    <visual name="black_cap"><origin xyz="{black} 0 .3"/></visual>
    <visual name="white_cap"><origin xyz="{white} 0 .3"/></visual></link>
    <joint name="world_to_farm"><parent link="world"/><origin xyz="0 -0.3 0"/></joint></robot>'''
    layout = dict(pipe=dict(length_mm=1000), holes=dict(holders=[dict(id=0,x_from_black_cap_mm=200),
                  dict(id=1,x_from_black_cap_mm=400)]), cup=dict(rim_above_tube_mm=2))
    settings = dict(view_offsets_m=[[0,.18,0]], look_height_m=.16,
                    roi_min_offset_m=[-.1,-.1,0], roi_max_offset_m=[.1,.1,.4])
    stations = station_table(xml, layout, settings)
    np.testing.assert_allclose(stations['plant_00']['plant'], [black+direction*.2,-.3,.357], atol=1e-8)
    assert stations['plant_01']['plant'][0]-stations['plant_00']['plant'][0] == pytest.approx(direction*.2)
