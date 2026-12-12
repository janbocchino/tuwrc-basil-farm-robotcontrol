#!/usr/bin/env python3
"""
Multi-view fuser that works on raw depth + colour images instead of the
camera's PointCloud2 topic.

Per /capture call:
  1. collects n_frames consecutive depth/colour frames (camera must be still)
  2. takes the per-pixel temporal median of the depth (less noise, fewer holes,
     thin structures like stems survive better than in a single frame)
  3. looks up the camera pose from TF (no ICP)
  4. integrates the frame into an Open3D TSDF volume AND keeps an un-fused
     "union" cloud (every view unprojected to world)
  5. optionally saves depth/colour/K/pose to disk for offline stem segmentation

/save writes two clouds:
  <out>_tsdf.ply   TSDF result (smooth, but can carve away thin structures)
  <out>_union.ply  union of all views (keeps everything any view saw)
Compare them on your stems.

Same service names as before: capture, save, clear.
"""
import os
import threading
import warnings

import numpy as np
import open3d as o3d
import rclpy
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener


def quat_to_matrix(x, y, z, w):
    n = x * x + y * y + z * z + w * w
    s = 2.0 / n
    xx, yy, zz = x * x * s, y * y * s, z * z * s
    xy, xz, yz = x * y * s, x * z * s, y * z * s
    wx, wy, wz = w * x * s, w * y * s, w * z * s
    return np.array([
        [1 - (yy + zz), xy - wz, xz + wy],
        [xy + wz, 1 - (xx + zz), yz - wx],
        [xz - wy, yz + wx, 1 - (xx + yy)],
    ])


def tf_to_matrix(t):
    q = t.transform.rotation
    p = t.transform.translation
    T = np.eye(4)
    T[:3, :3] = quat_to_matrix(q.x, q.y, q.z, q.w)
    T[:3, 3] = [p.x, p.y, p.z]
    return T


def rot_angle_deg(R):
    c = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.degrees(np.arccos(c)))


def depth_to_m(msg):
    h, w = msg.height, msg.width
    if msg.encoding in ("16UC1", "mono16"):
        a = np.frombuffer(msg.data, np.uint16).reshape(h, msg.step // 2)[:, :w]
        return a.astype(np.float32) * 0.001
    if msg.encoding == "32FC1":
        a = np.frombuffer(msg.data, np.float32).reshape(h, msg.step // 4)[:, :w]
        return np.nan_to_num(a, nan=0.0, posinf=0.0, neginf=0.0).astype(np.float32)
    raise ValueError(f"unsupported depth encoding {msg.encoding}")


def color_to_rgb(msg):
    h, w = msg.height, msg.width
    if msg.encoding not in ("rgb8", "bgr8"):
        raise ValueError(f"unsupported colour encoding {msg.encoding}")
    a = np.frombuffer(msg.data, np.uint8).reshape(h, msg.step)[:, : w * 3].reshape(h, w, 3)
    if msg.encoding == "bgr8":
        a = a[..., ::-1]
    return np.ascontiguousarray(a)


class Fuse(Node):
    def __init__(self):
        super().__init__("pointcloud_fuser")
        # --- topics: depth must be aligned to colour (same size/geometry) and
        # info_topic must be the camera_info that matches that geometry.
        # Check with `ros2 topic list` and adjust.
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("color_topic", "/camera/color/image_raw")
        self.declare_parameter("info_topic", "/camera/color/camera_info")
        self.declare_parameter("target_frame", "world")
        self.declare_parameter("out", "/workspace/scan/fused.ply")
        # capture
        self.declare_parameter("n_frames", 5)            # frames per capture
        self.declare_parameter("min_valid_frac", 0.4)    # pixel needs depth in >= this fraction of frames
        self.declare_parameter("max_motion_mm", 2.0)     # reject capture if the camera moved
        self.declare_parameter("min_range", 0.15)        # z-depth limits (m)
        self.declare_parameter("max_range", 0.6)
        # TSDF
        self.declare_parameter("voxel", 0.002)
        self.declare_parameter("sdf_trunc", 0.01)
        # post-processing
        self.declare_parameter("use_roi", True)          # [xmin, ymin, zmin, xmax, ymax, zmax] in target frame
        self.declare_parameter("roi", [-0.5, -0.5, 0.0, 0.5, 0.5, 0.6])
        self.declare_parameter("outlier_min_points", 5)  # radius outlier filter, 0 = off
        # raw frames for offline segmentation (SAM etc.)
        self.declare_parameter("save_frames", True)
        self.declare_parameter("frames_dir", "/workspace/scan/frames")

        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.K_msg = None
        self._lock = threading.Lock()
        self._done = threading.Event()
        self._collect = None
        self._want = 0
        self._warned_resize = False
        self.idx = 0
        self._new_volume()
        self.union = []

        self.create_subscription(CameraInfo, self.get_parameter("info_topic").value,
                                 self._on_info, qos_profile_sensor_data)
        d = Subscriber(self, Image, self.get_parameter("depth_topic").value,
                       qos_profile=qos_profile_sensor_data)
        c = Subscriber(self, Image, self.get_parameter("color_topic").value,
                       qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([d, c], queue_size=10, slop=0.05)
        self.sync.registerCallback(self._on_frames)

        # reentrant group so the service can block while frames keep arriving
        cb = ReentrantCallbackGroup()
        self.create_service(Trigger, "capture", self.capture, callback_group=cb)
        self.create_service(Trigger, "save", self.save, callback_group=cb)
        self.create_service(Trigger, "clear", self.clear, callback_group=cb)

    # ---------------------------------------------------------------- helpers
    def _new_volume(self):
        self.vol = o3d.pipelines.integration.ScalableTSDFVolume(
            voxel_length=self.get_parameter("voxel").value,
            sdf_trunc=self.get_parameter("sdf_trunc").value,
            color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8)

    def _on_info(self, msg):
        self.K_msg = msg

    def _on_frames(self, d_msg, c_msg):
        with self._lock:
            if self._collect is None or len(self._collect) >= self._want:
                return
            try:
                self._collect.append((depth_to_m(d_msg), color_to_rgb(c_msg),
                                      d_msg.header.frame_id, d_msg.header.stamp))
            except Exception as e:
                self.get_logger().error(f"image decode failed: {e}")
                return
            if len(self._collect) >= self._want:
                self._done.set()

    def _lookup(self, frame, stamp):
        target = self.get_parameter("target_frame").value
        try:
            tf = self.buf.lookup_transform(target, frame, Time.from_msg(stamp),
                                           timeout=Duration(seconds=1.0))
        except Exception as e:
            self.get_logger().warn(f"TF at image stamp failed ({e}); using latest TF")
            tf = self.buf.lookup_transform(target, frame, Time(),
                                           timeout=Duration(seconds=1.0))
        return tf_to_matrix(tf)

    def _intrinsics(self, h, w):
        k = self.K_msg
        sx, sy = w / k.width, h / k.height
        fx, fy, cx, cy = k.k[0] * sx, k.k[4] * sy, k.k[2] * sx, k.k[5] * sy
        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
        return K, o3d.camera.PinholeCameraIntrinsic(w, h, fx, fy, cx, cy)

    def _roi_box(self):
        r = self.get_parameter("roi").value
        return o3d.geometry.AxisAlignedBoundingBox(np.array(r[:3]), np.array(r[3:]))

    def _post(self, pc):
        if self.get_parameter("use_roi").value:
            pc = pc.crop(self._roi_box())
        k = int(self.get_parameter("outlier_min_points").value)
        if k > 0 and len(pc.points) > 0:
            pc, _ = pc.remove_radius_outlier(
                nb_points=k, radius=4 * self.get_parameter("voxel").value)
        return pc

    # --------------------------------------------------------------- services
    def capture(self, _, res):
        if self.K_msg is None:
            res.success, res.message = False, "no camera_info received yet"
            return res
        n = int(self.get_parameter("n_frames").value)
        with self._lock:
            self._collect, self._want = [], n
            self._done.clear()
        got = self._done.wait(timeout=10.0)
        with self._lock:
            frames, self._collect = self._collect, None
        if not got or len(frames) < n:
            res.success, res.message = False, f"only {len(frames)}/{n} frames received"
            return res

        frame_id = frames[0][2]
        try:
            T0 = self._lookup(frame_id, frames[0][3])
            T1 = self._lookup(frame_id, frames[-1][3])
        except Exception as e:
            res.success, res.message = False, f"tf failed: {e}"
            return res
        move_mm = float(np.linalg.norm(T1[:3, 3] - T0[:3, 3]) * 1000)
        rot = rot_angle_deg(T0[:3, :3].T @ T1[:3, :3])
        if move_mm > self.get_parameter("max_motion_mm").value or rot > 0.2:
            res.success = False
            res.message = f"camera moved during capture ({move_mm:.1f} mm, {rot:.2f} deg); retry"
            return res
        T = T1

        # temporal median over valid depth samples
        stack = np.stack([f[0] for f in frames])
        lo = self.get_parameter("min_range").value
        hi = self.get_parameter("max_range").value
        stack[(stack < lo) | (stack > hi)] = np.nan
        valid = np.isfinite(stack).sum(axis=0)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            med = np.nanmedian(stack, axis=0)
        need = max(1, int(np.ceil(self.get_parameter("min_valid_frac").value * n)))
        med[valid < need] = np.nan
        depth = np.ascontiguousarray(np.nan_to_num(med, nan=0.0).astype(np.float32))

        rgb = frames[len(frames) // 2][1]
        if rgb.shape[:2] != depth.shape:
            if not self._warned_resize:
                self.get_logger().warn("colour and depth sizes differ; resizing colour "
                                       "(only valid if depth is aligned to colour)")
                self._warned_resize = True
            ys = np.linspace(0, rgb.shape[0] - 1, depth.shape[0]).astype(int)
            xs = np.linspace(0, rgb.shape[1] - 1, depth.shape[1]).astype(int)
            rgb = np.ascontiguousarray(rgb[ys][:, xs])

        K, intr = self._intrinsics(*depth.shape)
        extr = np.linalg.inv(T)
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
            o3d.geometry.Image(rgb), o3d.geometry.Image(depth),
            depth_scale=1.0, depth_trunc=hi, convert_rgb_to_intensity=False)

        self.vol.integrate(rgbd, intr, extr)
        pc = o3d.geometry.PointCloud.create_from_rgbd_image(rgbd, intr, extr)  # world frame
        if self.get_parameter("use_roi").value:
            pc = pc.crop(self._roi_box())
        self.union.append(pc)

        if self.get_parameter("save_frames").value:
            d = self.get_parameter("frames_dir").value
            os.makedirs(d, exist_ok=True)
            np.savez_compressed(f"{d}/frame_{self.idx:03d}.npz",
                                depth_mm=np.round(depth * 1000).astype(np.uint16),
                                rgb=rgb, K=K, T_world_cam=T)
            o3d.io.write_image(f"{d}/frame_{self.idx:03d}_color.png", o3d.geometry.Image(rgb))

        self.idx += 1
        npx = int((depth > 0).sum())
        res.success = True
        res.message = (f"capture {self.idx}: {npx} valid depth px "
                       f"({100 * npx / depth.size:.0f}%), {len(pc.points)} pts in ROI, "
                       f"motion {move_mm:.1f} mm")
        self.get_logger().info(res.message)
        return res

    def save(self, _, res):
        if self.idx == 0:
            res.success, res.message = False, "nothing captured"
            return res
        out = self.get_parameter("out").value
        base = out[:-4] if out.endswith(".ply") else out
        tsdf = self._post(self.vol.extract_point_cloud())

        union = o3d.geometry.PointCloud()
        for p in self.union:
            union += p
        union = self._post(union.voxel_down_sample(self.get_parameter("voxel").value))

        os.makedirs(os.path.dirname(base) or ".", exist_ok=True)
        o3d.io.write_point_cloud(f"{base}_tsdf.ply", tsdf)
        o3d.io.write_point_cloud(f"{base}_union.ply", union)
        res.success = True
        res.message = (f"wrote {len(tsdf.points)} pts to {base}_tsdf.ply and "
                       f"{len(union.points)} pts to {base}_union.ply")
        return res

    def clear(self, _, res):
        self._new_volume()
        self.union.clear()
        self.idx = 0   # note: frame files are overwritten; change frames_dir per plant
        res.success, res.message = True, "cleared"
        return res


def main():
    rclpy.init()
    node = Fuse()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    ex.spin()


if __name__ == "__main__":
    main()
