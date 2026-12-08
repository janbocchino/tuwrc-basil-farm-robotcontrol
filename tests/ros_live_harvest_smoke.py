#!/usr/bin/env python3
"""Full workflow using rendered fresh RGB-D, actual adapters and MoveIt mocks.

Refuses to run without mock hardware. The synthetic leaf strips deliberately
fit the requested grip envelope; they are not a claim about real basil leaves.
Fixture station overrides and simulated verification are explicitly labelled.
"""
import argparse
import copy
import json
from pathlib import Path
import threading
import time

import numpy as np
import yaml
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TransformStamped
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetPositionFK
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from trajectory_msgs.msg import JointTrajectoryPoint
from tuwrc_interfaces.action import GraspStem, HarvestPlant
from tuwrc_interfaces.srv import VerifyGrasp
from tuwrc_stem_targets.capture_node import PlantCapture
from tuwrc_stem_targets.detector_node import StemDetector
from tuwrc_stem_targets.geometry import contact_to_tip, pose
from tuwrc_stem_grasp.server import StemGraspServer
from tuwrc_stem_grasp.coordinator import HarvestCoordinator
from tuwrc_stem_grasp_planner.stations import station_table
from tuwrc_stem_grasp_planner.scene import farm_primitives
from harvest_fixture import plant_geometry, camera_at, render
from farm_model_checks import check_farm_model


def wait(future, timeout=300):
    ready = threading.Event(); future.add_done_callback(lambda _: ready.set())
    if not ready.wait(timeout): raise TimeoutError('ROS test timed out')
    return future.result()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--demo-only', action='store_true', help='Run one successful mock cycle only')
    parser.add_argument('--record', type=Path, help='Save mock joint states and stage times as JSON')
    parser.add_argument('--upright', action='store_true', help='Use a vertical stem centred in physical hole 3')
    args = parser.parse_args()
    rclpy.init(); node = Node('synthetic_harvest_fixture'); executor = MultiThreadedExecutor(num_threads=12)
    executor.add_node(node); threading.Thread(target=executor.spin, daemon=True).start()
    mock = node.create_client(GetParameters, '/tuwrc_mock_hardware/get_parameters')
    assert mock.wait_for_service(timeout_sec=5), 'Refusing to run without mock hardware'
    state = {}
    recording = {'start': None, 'frames': [], 'events': []}
    def joints(message):
        state.update(zip(message.name, message.position))
        if args.record and recording['start'] is not None:
            recording['frames'].append(dict(t=time.monotonic()-recording['start'], joints=dict(state)))
    def event(stage):
        if args.record and recording['start'] is not None:
            recording['events'].append(dict(t=time.monotonic()-recording['start'], stage=stage))
    node.create_subscription(JointState, '/joint_states', joints, 10)
    node.create_subscription(GraspStem.Impl.FeedbackMessage, '/grasp_stem/_action/feedback',
        lambda message: event('grasp/'+message.feedback.stage), 10)
    fk = node.create_client(GetPositionFK, '/compute_fk', callback_group=ReentrantCallbackGroup())
    assert fk.wait_for_service(timeout_sec=5)
    arm = ActionClient(node, FollowJointTrajectory, '/six_motor_controller/follow_joint_trajectory')
    assert arm.wait_for_server(timeout_sec=5)
    seed = FollowJointTrajectory.Goal(); seed.trajectory.joint_names = ['1','2','3','4','5','6']
    seed.trajectory.points = [JointTrajectoryPoint(positions=[.0107,-1.5616,1.5447,.0123,2.3363,.017],time_from_start=Duration(sec=1))]
    handle = wait(arm.send_goal_async(seed)); assert handle.accepted
    assert wait(handle.get_result_async()).result.error_code == 0
    names = ['rail_joint','1','2','3','4','5','6']
    def fk_at(values):
        robot = RobotState(); robot.joint_state.name = names; robot.joint_state.position = [float(v) for v in values]
        result = wait(fk.call_async(GetPositionFK.Request(fk_link_names=['tcp'],robot_state=robot)))
        assert result.error_code.val == 1
        return result.pose_stamped[0].pose
    # This fixture has a reachable 50 mm pregrasp as well as a reachable tip.
    # The earlier -1.5/1.0 pose had an unreachable 50 mm pregrasp (IK -31).
    # Upright demo FK fixture for the CURRENT geometry: contact is 100 mm
    # above hole 3, with world +Z as the stem direction. This is a mock target,
    # not calibration. Check it against the live model before any task motion.
    goal_values = ([.1832541592579974, .000007346389669057741,
        -.1441335913740194, -.653566625411782, .7977102167955479,
        .0000010196018189712598, .017] if args.upright else [.2,0,-1.1,.6,0,0,.017])
    goal_pose = fk_at(goal_values); q = goal_pose.orientation
    rotation = Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
    tip = np.array([goal_pose.position.x,goal_pose.position.y,goal_pose.position.z])
    contact = tip-rotation[:,2]*.015
    points, colors = plant_geometry(contact, rotation, leaf_half_width=.0003)
    optical = camera_at(contact)
    depth, rgb, k = render(points,colors,optical,size=640,focal=600)
    camera = StaticTransformBroadcaster(node); tf = TransformStamped()
    tf.header.frame_id='world'; tf.child_frame_id='harvest_fixture_optical';tf.header.stamp=node.get_clock().now().to_msg()
    tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z=optical[:3,3].tolist()
    values=Rotation.from_matrix(optical[:3,:3]).as_quat().tolist()
    tf.transform.rotation.x,tf.transform.rotation.y,tf.transform.rotation.z,tf.transform.rotation.w=values
    camera.sendTransform(tf)
    dpub=node.create_publisher(Image,'/camera/depth/image_raw',qos_profile_sensor_data)
    cpub=node.create_publisher(Image,'/camera/color/image_raw',qos_profile_sensor_data)
    ipub=node.create_publisher(CameraInfo,'/camera/color/camera_info',qos_profile_sensor_data)
    publish_state={'empty':False,'stale':False,'capture':None}
    def publish():
        stamp=node.get_clock().now().to_msg()
        if publish_state['stale']: stamp.sec-=60
        info=CameraInfo();info.header.frame_id=tf.child_frame_id;info.header.stamp=stamp
        info.height,info.width=depth.shape;info.k=k.ravel().tolist();info.d=[0.]*5;ipub.publish(info)
        # A Python image fixture in the same executor need not flood DDS while
        # MoveIt is running. It still generates NEW stamps after each settle.
        if publish_state['capture'] is None or publish_state['capture'].collect is None:
            return
        for array,encoding,publisher in [(np.zeros_like(depth) if publish_state['empty'] else depth,'32FC1',dpub),(rgb,'rgb8',cpub)]:
            message=Image();message.header.frame_id=tf.child_frame_id;message.header.stamp=stamp
            message.height,message.width=array.shape[:2];message.encoding=encoding;message.is_bigendian=False
            message.step=array.strides[0];message.data=array.tobytes();publisher.publish(message)
    node.create_timer(.25,publish)
    capture=PlantCapture();capture.set_parameters([Parameter('simulated',value=True),
        Parameter('n_frames',value=3),Parameter('depth_error_bound_m',value=.00025)])
    publish_state['capture']=capture
    detector=StemDetector();grasp=StemGraspServer();coordinator=HarvestCoordinator()
    for item in (capture,detector,grasp,coordinator): executor.add_node(item)
    config=yaml.safe_load(Path('config/plant_stations.yaml').read_text());config['settle_seconds']=.3;config['max_views']=2
    station_id = 'plant_03' if args.upright else 'plant_00'
    observation=fk_at([.2,0,-1.7,1,.2,0,.017])
    data=dict(position=[observation.position.x,observation.position.y,observation.position.z],
        orientation_xyzw=[observation.orientation.x,observation.orientation.y,observation.orientation.z,observation.orientation.w])
    config['overrides']={station_id:dict(views=[data,data],roi_min=(contact-.13).tolist(),roi_max=(contact+.13).tolist())}
    config_path=Path('artifacts/live_harvest/synthetic_stations.yaml');config_path.write_text(yaml.safe_dump(config))
    coordinator.set_parameters([Parameter('station_config',value=str(config_path.resolve()))])
    verification={'enabled':True}
    def verify(request,response):
        # Independent analytic fixture check, not just echoing closed-jaw feedback.
        robot=RobotState();robot.joint_state.name=names;robot.joint_state.position=[state[n] for n in names]
        observed=wait(fk.call_async(GetPositionFK.Request(fk_link_names=['tcp'],robot_state=robot)),5).pose_stamped[0].pose
        qa=observed.orientation;rot=Rotation.from_quat([qa.x,qa.y,qa.z,qa.w]).as_matrix()
        actual=np.array([observed.position.x,observed.position.y,observed.position.z])-rot[:,2]*.015
        error=np.linalg.norm(actual-contact)
        response.verified=bool(verification['enabled'] and request.simulated and state['6']<.001 and error<.002)
        response.simulated=True;response.target_id=request.target.target_id;response.scan_id=request.target.scan_id
        response.observed_at=node.get_clock().now().to_msg()
        response.evidence=f'SIMULATION ONLY: independent analytic plant fixture/contact error {error:.6f} m'
        return response
    node.create_service(VerifyGrasp,'/harvest/verify_grasp',verify,callback_group=ReentrantCallbackGroup())
    client=ActionClient(node,HarvestPlant,'/harvest_plant');assert client.wait_for_server(timeout_sec=5)
    def run(mode='mock',cancel=False):
        stages=[];local={'handle':None}
        def feedback(msg):
            event(msg.feedback.stage)
            stages.append(msg.feedback.stage);print(msg.feedback.stage,flush=True)
            if cancel and msg.feedback.stage=='settle' and local['handle']:local['handle'].cancel_goal_async()
        h=wait(client.send_goal_async(HarvestPlant.Goal(station_id=station_id,mode=mode,retreat=True),feedback_callback=feedback),10)
        assert h.accepted;local['handle']=h
        try: result=wait(h.get_result_async(),300).result
        except BaseException:
            wait(h.cancel_goal_async(),5);raise
        print(json.dumps(dict(success=result.success,outcome=result.outcome,message=result.message)),flush=True)
        return result,stages
    try:
        time.sleep(1)
        before=dict(state);result,_=run('plan')
        assert result.success and result.outcome=='observation_plan_ready',result.message
        assert capture.scan.views==0 and all(abs(state[n]-v)<1e-8 for n,v in before.items())
        layout=yaml.safe_load(Path('docs/farm_layout.yaml').read_text())
        check_farm_model(coordinator.planner.urdf, layout, config)
        if args.upright:
            import xml.etree.ElementTree as ET
            from tuwrc_stem_grasp_planner.scene import origin_matrix
            root = ET.fromstring(coordinator.planner.urdf)
            farm = origin_matrix(root.find("joint[@name='world_to_farm']/origin"))
            hole = (farm @ origin_matrix(root.find("link[@name='farm']/visual[@name='plant_hole_3']/origin")))[:3, 3]
            np.testing.assert_allclose(rotation[:,1], [0,0,1], atol=1e-6)
            np.testing.assert_allclose(contact, hole+[0,0,.10], atol=1e-6)
        recording['start'] = time.monotonic()
        result,stages=run()
        assert result.success and result.grasp_verified,result.message
        assert result.target.selection_rule=='above_second_node_v1'
        assert abs(result.target.above_node_clearance_m-.005)<1e-8 and abs(result.target.grasp_contact_depth_m-.015)<1e-8
        assert stages.index('move_to_observe')<stages.index('capture')<stages.index('analyse')<stages.index('grasp')
        if args.record:
            from rosidl_runtime_py.convert import message_to_ordereddict
            args.record.parent.mkdir(parents=True, exist_ok=True)
            args.record.write_text(json.dumps(dict(simulated=True, frames=recording['frames'],
                events=recording['events'], target=message_to_ordereddict(result.target),
                contact=contact.tolist(), rotation=rotation.tolist(),
                upright=args.upright,
                verification=result.verification_evidence, success=result.success,
                urdf=coordinator.planner.urdf), indent=2))
            recording['start'] = None
            print(f'MOCK TRACE: {args.record}', flush=True)
        if args.demo_only:
            return
        first_scan=result.scan_id
        nominal=station_table(coordinator.planner.urdf,layout,config)
        assert len(nominal)==5 and nominal['plant_04']['plant'][2]>nominal['plant_00']['plant'][2]
        pipes=[(dims,m) for kind,dims,m in farm_primitives(coordinator.planner.urdf) if kind=='cylinder' and dims[0]>.5]
        (length,radius),matrix=pipes[0];axis=matrix[:3,2]
        if axis[0]>0:axis=-axis
        endpoints=np.array([matrix[:3,3]-axis*length/2,matrix[:3,3]+axis*length/2])
        assert abs(endpoints[1,2]-endpoints[0,2]-.055)<.0001,'Model must rise 55 mm toward the white end'
        result,_=run(cancel=True);assert result.outcome=='cancelled' and result.scan_id!=first_scan
        # Missing geometry causes explicit capture rejection, never blind closure.
        publish_state['empty']=True
        result,stages=run();assert not result.success and 'grasp' not in stages
        publish_state['empty']=False;publish_state['stale']=True
        result,stages=run();assert not result.success and 'grasp' not in stages
        print('PASS: fresh rendered RGB-D → node ordering → 5 mm target → 15 mm contact → verified mock grasp/retreat; model slope, cancellation, empty and stale scan rejection',flush=True)
    finally:
        executor.shutdown(timeout_sec=10)
        for item in (coordinator,grasp,detector,capture,node):item.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
