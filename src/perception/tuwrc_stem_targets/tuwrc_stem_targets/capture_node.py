"""Fresh RGB-D capture, raw-view union and optional TSDF; no motion commands.

Adapted from the user's teammate pcl_tsdf_capture.py (source reviewed in
docs/tsdf_capture_review.md). Timestamp fallbacks/resizing are intentionally
removed. Capture transactions are serialized and originals are archived.
"""
import copy
import json
from pathlib import Path
import re
import shutil
import tempfile
import threading
import time

import numpy as np
import rclpy
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener
from scipy.spatial.transform import Rotation
from tuwrc_interfaces.srv import CapturePlant
from .cloud_io import voxel_downsample
from .rgbd import Frame, ScanAccumulator, camera_matrix, image_array, temporal_median, check_depth_stability
from .ros_support import pack_cloud


def stamp_ns(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec


class PlantCapture(Node):
    def __init__(self):
        super().__init__('tuwrc_plant_capture')
        for key, default in dict(depth_topic='/camera/depth/image_raw', color_topic='/camera/color/image_raw',
            info_topic='/camera/color/camera_info', archive_root='artifacts/live_harvest/scans',
            n_frames=5, registration_verified=False, simulated=False, enable_tsdf=False,
            depth_error_bound_m=-1.0, registration_error_bound_m=-1.0,
            union_voxel_m=.00075, tsdf_voxel_m=.001).items():
            self.declare_parameter(key, default)
        self.operation = threading.Lock(); self.buffer_lock = threading.Lock()
        self.ready = threading.Event(); self.collect = None; self.scan = ScanAccumulator()
        self.info = None; self.not_before = 0
        self.tf = Buffer(); self.listener = TransformListener(self.tf, self)
        self.create_subscription(CameraInfo, self.get_parameter('info_topic').value,
                                 self.on_info, qos_profile_sensor_data)
        self.depth_sub = Subscriber(self, Image, self.get_parameter('depth_topic').value, qos_profile=qos_profile_sensor_data)
        self.color_sub = Subscriber(self, Image, self.get_parameter('color_topic').value, qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([self.depth_sub, self.color_sub], queue_size=10, slop=.015)
        self.sync.registerCallback(self.on_images)
        self.create_service(CapturePlant, '/harvest/capture', self.capture, callback_group=ReentrantCallbackGroup())
        self.publisher = self.create_publisher(PointCloud2, '/harvest/cloud', 1)

    def on_info(self, message):
        self.info = copy.deepcopy(message)

    def on_images(self, depth, color):
        with self.buffer_lock:
            if self.collect is None or len(self.collect) >= self.get_parameter('n_frames').value:
                return
            if min(stamp_ns(depth.header.stamp), stamp_ns(color.header.stamp)) <= self.not_before:
                return
            if self.collect and stamp_ns(depth.header.stamp) <= stamp_ns(self.collect[-1][0].header.stamp):
                return
            self.collect.append((depth, color, copy.deepcopy(self.info)))
            if len(self.collect) >= self.get_parameter('n_frames').value:
                self.ready.set()

    def frame(self, depth, color, info):
        if info is None:
            raise ValueError('No camera info')
        if depth.header.frame_id != color.header.frame_id:
            raise ValueError('Use registered depth and colour in the SAME optical frame')
        d, rgb = image_array(depth), image_array(color)
        if rgb.shape != d.shape+(3,):
            raise ValueError('Depth/colour resolution mismatch; resizing is not registration')
        k = camera_matrix(info, d.shape, depth.header.frame_id)
        timestamp = Time.from_msg(depth.header.stamp)
        if timestamp.nanoseconds > self.get_clock().now().nanoseconds+50_000_000:
            raise ValueError('Image timestamp is in the future')
        tf = self.tf.lookup_transform('world', depth.header.frame_id, timestamp, timeout=Duration(seconds=1))
        q, t = tf.transform.rotation, tf.transform.translation
        matrix = np.eye(4); matrix[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        matrix[:3, 3] = [t.x, t.y, t.z]
        return Frame(d, rgb, k, matrix, stamp_ns(depth.header.stamp), stamp_ns(color.header.stamp), depth.header.frame_id)

    def capture(self, request, response):
        if not self.operation.acquire(blocking=False):
            response.message = 'Capture already in progress'; return response
        temporary = None
        try:
            for value in (request.station_id, request.scan_id):
                if not re.fullmatch(r'[A-Za-z0-9_-]{1,80}', value):
                    raise ValueError('Invalid station/scan ID')
            n = self.get_parameter('n_frames').value
            if not 1 <= n <= 30:
                raise ValueError('n_frames must be 1–30')
            error = self.get_parameter('depth_error_bound_m').value
            registration_error = self.get_parameter('registration_error_bound_m').value
            if (not np.isfinite([error, registration_error]).all()
                    or (self.get_parameter('registration_verified').value and min(error, registration_error) < 0)):
                raise ValueError('Verified capture needs finite, nonnegative depth AND registration error bounds')
            not_before = stamp_ns(request.not_before)
            now = self.get_clock().now().nanoseconds
            if not 0 <= now-not_before <= 5_000_000_000:
                raise ValueError('Capture needs a recent post-settle timestamp')
            with self.buffer_lock:
                self.not_before = not_before; self.collect = []; self.ready.clear()
            if not self.ready.wait(10):
                raise ValueError('Fresh synchronized RGB-D frames did not arrive')
            with self.buffer_lock:
                pairs = self.collect; self.collect = None
            frames = [self.frame(*pair) for pair in pairs]
            changed_fraction = check_depth_stability(frames)
            if any(not np.allclose(f.k, frames[0].k) for f in frames):
                raise ValueError('Camera model changed during capture')
            candidate = copy.deepcopy(self.scan)
            candidate.add(request.station_id, request.scan_id, frames, not_before, request.reset)
            low = [request.roi_min.x, request.roi_min.y, request.roi_min.z]
            high = [request.roi_max.x, request.roi_max.y, request.roi_max.z]
            xyz, rgb = candidate.union(low, high)
            if len(xyz) < 20:
                raise ValueError('insufficient_scan: too few valid points in plant ROI')
            voxel = self.get_parameter('union_voxel_m').value
            if not 0 < voxel <= .002:
                raise ValueError('union_voxel_m must be in (0, 0.002]')
            xyz, rgb = voxel_downsample(xyz, rgb, voxel)
            if len(xyz) > 250000:
                raise ValueError('Scan exceeds 250000 points; reduce the station ROI')
            root = Path(self.get_parameter('archive_root').value)/request.station_id/request.scan_id
            root.mkdir(parents=True, exist_ok=True)
            view_name = f'view_{candidate.views:03d}'
            if (root/view_name).exists():
                raise ValueError('Refusing to overwrite an existing capture')
            temporary = Path(tempfile.mkdtemp(prefix='.capture_', dir=root))
            metadata = dict(station_id=request.station_id, scan_id=request.scan_id, view=candidate.views,
                            frame_count=len(frames), roi_min=low, roi_max=high, changed_depth_fraction=changed_fraction, registration_verified=
                            self.get_parameter('registration_verified').value)
            metadata.update(requested_not_before_ns=not_before, union_voxel_m=voxel,
                            enable_tsdf=self.get_parameter('enable_tsdf').value,
                            tsdf_voxel_m=self.get_parameter('tsdf_voxel_m').value,
                            depth_error_bound_m=error, registration_error_bound_m=registration_error,
                            simulated=self.get_parameter('simulated').value)
            for i, (frame, pair) in enumerate(zip(frames, pairs)):
                np.savez_compressed(temporary/f'raw_{i:03d}.npz', depth_m=frame.depth, rgb=frame.rgb,
                    K=frame.k, T_world_camera=frame.world_from_camera,
                    depth_stamp_ns=frame.depth_stamp_ns, color_stamp_ns=frame.color_stamp_ns,
                    frame_id=frame.frame_id, camera_d=np.array(pair[2].d), camera_p=np.array(pair[2].p),
                    camera_r=np.array(pair[2].r), depth_bytes=np.frombuffer(bytes(pair[0].data), dtype=np.uint8),
                    color_bytes=np.frombuffer(bytes(pair[1].data), dtype=np.uint8),
                    depth_encoding=pair[0].encoding, color_encoding=pair[1].encoding,
                    depth_step=pair[0].step, color_step=pair[1].step,
                    depth_bigendian=pair[0].is_bigendian, color_bigendian=pair[1].is_bigendian)
            np.savez_compressed(temporary/'union.npz', xyz=xyz, rgb=rgb)
            np.save(temporary/'median_depth_m.npy', temporal_median([f.depth for f in frames]))
            if self.get_parameter('enable_tsdf').value:
                self.save_tsdf(candidate.frames, temporary/'tsdf.ply')
            (temporary/'manifest.json').write_text(json.dumps(metadata, indent=2)+'\n')
            temporary.rename(root/view_name); temporary = None
            self.scan = candidate
            oldest = min(f.depth_stamp_ns for f in candidate.frames)
            header = Header(frame_id='world'); header.stamp = Time(nanoseconds=oldest).to_msg()
            response.cloud = pack_cloud(xyz, rgb, header)
            response.station_id, response.scan_id = request.station_id, request.scan_id
            response.registration_verified = self.get_parameter('registration_verified').value
            response.simulated = self.get_parameter('simulated').value
            response.depth_error_bound_m = self.get_parameter('depth_error_bound_m').value
            response.registration_error_bound_m = registration_error
            response.view_count = candidate.views; response.archive_dir = str(root)
            response.success, response.message = True, f'Captured {len(xyz)} union points; original frames archived'
            self.publisher.publish(response.cloud)
        except Exception as exc:
            response.message = str(exc); self.get_logger().warn(response.message)
        finally:
            with self.buffer_lock:
                self.collect = None
            if temporary is not None:
                shutil.rmtree(temporary, ignore_errors=True)
            self.operation.release()
        return response

    def save_tsdf(self, frames, destination):
        import open3d as o3d
        voxel = self.get_parameter('tsdf_voxel_m').value
        if not .0005 <= voxel <= .004:
            raise ValueError('tsdf_voxel_m must be 0.5–4 mm')
        volume = o3d.pipelines.integration.ScalableTSDFVolume(voxel_length=voxel,
            sdf_trunc=voxel*5, color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8)
        for f in frames:
            h, w = f.depth.shape
            intr = o3d.camera.PinholeCameraIntrinsic(w, h, f.k[0, 0], f.k[1, 1], f.k[0, 2], f.k[1, 2])
            rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(o3d.geometry.Image(f.rgb),
                o3d.geometry.Image(f.depth), depth_scale=1., depth_trunc=.8, convert_rgb_to_intensity=False)
            volume.integrate(rgbd, intr, np.linalg.inv(f.world_from_camera))
        if not o3d.io.write_point_cloud(str(destination), volume.extract_point_cloud()):
            raise OSError('TSDF output write failed')


def main(args=None):
    rclpy.init(args=args); node = PlantCapture(); executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
