"""Live-cloud adapter for the same above-N2 detector used by offline reports."""
import hashlib
import math
import json
from pathlib import Path
import threading
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from tuwrc_interfaces.srv import DetectStemTarget
from .detector import detect
from .ros_support import target_from_detection, unpack_cloud


class StemDetector(Node):
    def __init__(self):
        super().__init__('tuwrc_live_stem_detector')
        for key, value in dict(above_node_clearance_m=.005, grasp_contact_depth_m=.015,
                               output_dir='artifacts/live_harvest/detections').items():
            self.declare_parameter(key, value)
        self.lock = threading.Lock()
        self.create_service(DetectStemTarget, '/harvest/detect', self.analyse,
                            callback_group=ReentrantCallbackGroup())

    def analyse(self, request, response):
        if not self.lock.acquire(blocking=False):
            response.outcome = 'busy'; return response
        try:
            if not request.station_id or not request.scan_id or request.cloud.header.frame_id != 'world':
                raise ValueError('Live detection needs station/scan identity and a world-registered cloud')
            errors = [request.depth_error_bound_m, request.registration_error_bound_m]
            if not all(math.isfinite(e) for e in errors):
                raise ValueError('Capture error bounds are nonfinite')
            if request.registration_verified and min(errors) < 0 and not request.simulated:
                raise ValueError('Real registered scans need depth AND registration error bounds')
            xyz, rgb = unpack_cloud(request.cloud)
            up = request.up_axis
            settings = dict(units='m', frame_id='world', up_axis=[up.x, up.y, up.z],
                above_node_clearance_m=self.get_parameter('above_node_clearance_m').value,
                grasp_contact_depth_m=self.get_parameter('grasp_contact_depth_m').value,
                min_stem_length_m=.016, min_stem_points=6, attachment_distance_m=.010,
                preferred_approach=[0., -1., 0.], depth_error_bound_m=sum(max(0., e) for e in errors))
            result, _ = detect(xyz, rgb, settings)
            result['station_id'], result['scan_id'] = request.station_id, request.scan_id
            result['capture_stamp'] = dict(sec=request.cloud.header.stamp.sec, nanosec=request.cloud.header.stamp.nanosec)
            response.outcome, response.message = result['status'], result['reason']
            destination = Path(self.get_parameter('output_dir').value)
            destination.mkdir(parents=True, exist_ok=True)
            # Scan IDs are supplied by the coordinator; hash them before using
            # them as filenames so arbitrary clients cannot escape this folder.
            digest = hashlib.sha256((request.station_id+request.scan_id).encode()).hexdigest()
            (destination/(digest+'.json')).write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
            if result['status'] != 'ok':
                return response
            source = hashlib.sha256(bytes(request.cloud.data)).hexdigest()
            response.target = target_from_detection(result, xyz, request.cloud.header,
                request.station_id, request.scan_id, source, request.simulated, request.registration_verified)
            response.success = True
        except Exception as exc:
            response.outcome, response.message = 'invalid_scan', str(exc)
        finally:
            self.lock.release()
        return response


def main(args=None):
    rclpy.init(args=args); node = StemDetector(); executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
