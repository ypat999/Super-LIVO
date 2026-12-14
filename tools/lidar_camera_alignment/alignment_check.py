#!/usr/bin/env python3
"""Publish image/LiDAR alignment visualizations without running SLAM.

The input extrinsic follows Super-LIVO/FAST-Calib:
    p_cam = Rcl * p_lidar + Pcl

Outputs:
    /alignment/overlay       Image with projected LiDAR points.
    /alignment/colored_cloud XYZRGB cloud in the camera frame.
    /alignment/camera_info   Camera intrinsics used by the projection node.

This node deliberately pairs the latest image with each cloud instead of using
message timestamps: Livox and camera clocks often use different epochs.  For
motion verification, keep the rig and scene static.
"""

import math
import re
import threading
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointField, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster


def _matrix_from_values(values, rows, cols, name):
    arr = np.asarray(values, dtype=np.float64)
    if arr.size != rows * cols:
        raise ValueError(f"{name}: expected {rows * cols} values, got {arr.size}")
    return arr.reshape(rows, cols)


def load_fast_calib(path):
    """Read the simple FAST-LIVO2 key: value / multiline Rcl/Pcl format."""
    text = Path(path).read_text(encoding="utf-8")
    scalars = {}
    arrays = {}
    for match in re.finditer(
        r"(?m)^\s*([A-Za-z_][A-Za-z0-9_]*)\s*:\s*\[([^\]]*)\]", text
    ):
        key = match.group(1)
        vals = [float(x) for x in re.findall(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?", match.group(2))]
        arrays[key] = vals
    for line in text.splitlines():
        m = re.match(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*:\s*([^#\[\]]+?)\s*(?:#.*)?$", line)
        if not m:
            continue
        value = m.group(2).strip()
        try:
            scalars[m.group(1)] = float(value)
        except ValueError:
            pass

    required = ["cam_fx", "cam_fy", "cam_cx", "cam_cy", "Rcl", "Pcl"]
    missing = [k for k in required if k not in scalars and k not in arrays]
    if missing:
        raise ValueError(f"{path}: missing calibration keys: {', '.join(missing)}")

    k = np.array(
        [
            [scalars["cam_fx"], 0.0, scalars["cam_cx"]],
            [0.0, scalars["cam_fy"], scalars["cam_cy"]],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    d = np.array(
        [
            scalars.get("cam_d0", 0.0),
            scalars.get("cam_d1", 0.0),
            scalars.get("cam_d2", 0.0),
            scalars.get("cam_d3", 0.0),
            scalars.get("cam_d4", 0.0),
        ],
        dtype=np.float64,
    )
    r = _matrix_from_values(arrays["Rcl"], 3, 3, "Rcl")
    t = _matrix_from_values(arrays["Pcl"], 3, 1, "Pcl")
    return k, d, r, t, scalars


def scale_camera_matrix(k, sx, sy):
    out = k.copy()
    out[0, 0] *= sx
    out[0, 2] *= sx
    out[1, 1] *= sy
    out[1, 2] *= sy
    return out


def parse_cloud(msg):
    """Return xyz and optional intensity for common float32 Livox/PCD clouds."""
    names = {f.name for f in msg.fields}
    if not {"x", "y", "z"}.issubset(names):
        raise ValueError("cloud has no x/y/z fields")
    intensity_name = "intensity" if "intensity" in names else None
    fields = ["x", "y", "z"] + ([intensity_name] if intensity_name else [])
    try:
        arr = point_cloud2.read_points_numpy(msg, field_names=fields, reshape_organized_cloud=False)
    except (TypeError, AssertionError):
        gen = point_cloud2.read_points(msg, field_names=fields, skip_nans=True)
        arr = np.array(list(gen))
    if arr.size == 0:
        return np.empty((0, 3), np.float64), np.empty(0, np.float32)
    if arr.dtype.names:
        xyz = np.column_stack([arr[n] for n in ("x", "y", "z")])
        intensity = arr[intensity_name] if intensity_name else np.zeros(len(arr))
    else:
        arr = np.asarray(arr).reshape(-1, len(fields))
        xyz = arr[:, :3]
        intensity = arr[:, 3] if intensity_name else np.zeros(len(arr))
    xyz = np.asarray(xyz, dtype=np.float64)
    valid = np.isfinite(xyz).all(axis=1)
    return xyz[valid], np.asarray(intensity)[valid]


def make_xyzrgb(cloud_in_cam, colors, stamp, frame_id):
    n = len(cloud_in_cam)
    dtype = np.dtype(
        [
            ("x", "<f4"),
            ("y", "<f4"),
            ("z", "<f4"),
            # PCL/RViz convention: RGB8 packed in the bits of a FLOAT32 field.
            ("rgb", "<f4"),
        ],
        align=False,
    )
    data = np.zeros(n, dtype=dtype)
    data["x"] = cloud_in_cam[:, 0]
    data["y"] = cloud_in_cam[:, 1]
    data["z"] = cloud_in_cam[:, 2]
    rgb = (
        (colors[:, 2].astype(np.uint32) << 16)
        | (colors[:, 1].astype(np.uint32) << 8)
        | colors[:, 0].astype(np.uint32)
    )
    data["rgb"].view("<u4")[:] = rgb
    fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    header = Header(stamp=stamp, frame_id=frame_id)
    return point_cloud2.create_cloud(header, fields, data)


class AlignmentCheck(Node):
    def __init__(self):
        super().__init__("lidar_camera_alignment")
        self.declare_parameter("calib_file", "")
        self.declare_parameter("image_topic", "/left_camera/image")
        self.declare_parameter("camera_info_topic", "")
        self.declare_parameter("auto_resolution", True)
        self.declare_parameter("cloud_topic", "/livox/lidar")
        self.declare_parameter("lidar_frame", "livox_frame")
        self.declare_parameter("camera_frame", "left_camera")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("intrinsic_scale", 1.0)
        self.declare_parameter("max_range", 30.0)
        self.declare_parameter("point_size", 2)
        self.declare_parameter("max_cloud_points", 60000)
        self.declare_parameter("overlay_every_n", 1)

        calib_file = self.get_parameter("calib_file").value
        if not calib_file:
            raise RuntimeError("calib_file is required")
        k, d, rcl, pcl, scalars = load_fast_calib(calib_file)
        scale = float(self.get_parameter("intrinsic_scale").value)
        if not math.isfinite(scale) or scale <= 0:
            raise RuntimeError("intrinsic_scale must be positive")
        self.k = scale_camera_matrix(k, scale, scale)
        self.base_k = self.k.copy()
        self.calib_width = int(scalars.get("cam_width", 0))
        self.calib_height = int(scalars.get("cam_height", 0))
        # An explicit non-unit intrinsic_scale takes precedence; otherwise K is
        # adapted from the calibration image size to the actual image size.
        self.auto_resolution = bool(self.get_parameter("auto_resolution").value) and abs(scale - 1.0) < 1e-9
        self.resolution_adapted = False
        self.d = d
        self.rcl = rcl
        self.pcl = pcl.reshape(3)
        self.camera_frame = str(self.get_parameter("camera_frame").value)
        self.lidar_frame = str(self.get_parameter("lidar_frame").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.max_range = float(self.get_parameter("max_range").value)
        self.point_size = max(1, int(self.get_parameter("point_size").value))
        self.max_cloud_points = max(1000, int(self.get_parameter("max_cloud_points").value))
        self.overlay_every_n = max(1, int(self.get_parameter("overlay_every_n").value))

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.latest_image = None
        self.image_count = 0
        self.cloud_count = 0
        self.last_log_ns = 0

        self.overlay_pub = self.create_publisher(Image, "/alignment/overlay", 1)
        self.cloud_pub = self.create_publisher(PointCloud2, "/alignment/colored_cloud", 1)
        self.info_pub = self.create_publisher(CameraInfo, "/alignment/camera_info", 1)
        info_topic = str(self.get_parameter("camera_info_topic").value)
        if not info_topic:
            image_topic = str(self.get_parameter("image_topic").value)
            info_topic = image_topic.rsplit("/", 1)[0] + "/camera_info" if "/" in image_topic else "/camera_info"
        self.camera_info_pub = self.create_publisher(CameraInfo, info_topic, 1)
        self.tf_broadcaster = StaticTransformBroadcaster(self)

        self.image_sub = self.create_subscription(
            Image, str(self.get_parameter("image_topic").value), self.on_image, qos_profile_sensor_data
        )
        self.cloud_sub = self.create_subscription(
            PointCloud2, str(self.get_parameter("cloud_topic").value), self.on_cloud, qos_profile_sensor_data
        )
        if self.publish_tf:
            self.publish_static_tf()
        self.get_logger().info(
            f"loaded {calib_file}; p_cam = Rcl*p_lidar + Pcl; intrinsic_scale={scale:g}; "
            f"distortion={self.d[:4].tolist()}"
        )

    def publish_static_tf(self):
        # Parent: LiDAR; child: camera optical frame (x right, y down, z forward).
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.lidar_frame
        t.child_frame_id = self.camera_frame
        # Inverse of p_cam = Rcl*p_lidar + Pcl:
        # p_lidar = Rcl^T*p_cam - Rcl^T*Pcl.
        r = self.rcl.T
        p = -r @ self.pcl
        q = rotation_to_quaternion(r)
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
        self.tf_broadcaster.sendTransform(t)

    def publish_camera_info(self, stamp, width, height):
        msg = CameraInfo()
        msg.header = Header(stamp=stamp, frame_id=self.camera_frame)
        msg.width = width
        msg.height = height
        msg.distortion_model = "plumb_bob"
        msg.d = [float(x) for x in self.d]
        msg.k = [float(x) for x in self.k.reshape(9)]
        msg.r[0] = msg.r[4] = msg.r[8] = 1.0
        msg.p[0] = self.k[0, 0]
        msg.p[2] = self.k[0, 2]
        msg.p[5] = self.k[1, 1]
        msg.p[6] = self.k[1, 2]
        msg.p[10] = 1.0
        self.info_pub.publish(msg)
        self.camera_info_pub.publish(msg)

    def on_image(self, msg):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warning(f"image conversion failed: {exc}", throttle_duration_sec=5.0)
            return
        with self.lock:
            self.latest_image = bgr.copy()
            self.image_count += 1

    def on_cloud(self, msg):
        with self.lock:
            image = None if self.latest_image is None else self.latest_image.copy()
        if image is None:
            return
        try:
            xyz, intensity = parse_cloud(msg)
        except Exception as exc:
            self.get_logger().warning(f"cloud parse failed: {exc}", throttle_duration_sec=5.0)
            return
        if len(xyz) == 0:
            return
        if len(xyz) > self.max_cloud_points:
            indices = np.linspace(0, len(xyz) - 1, self.max_cloud_points).astype(np.int64)
            xyz = xyz[indices]
            intensity = intensity[indices]

        cam = xyz @ self.rcl.T + self.pcl
        z = cam[:, 2]
        valid = np.isfinite(cam).all(axis=1) & (z > 0.05) & (z < self.max_range)
        cam = cam[valid]
        xyz = xyz[valid]
        intensity = intensity[valid]
        if len(cam) == 0:
            return

        h, w = image.shape[:2]
        if self.auto_resolution and not self.resolution_adapted:
            if self.calib_width > 0 and self.calib_height > 0:
                sx = w / float(self.calib_width)
                sy = h / float(self.calib_height)
                if abs(sx - 1.0) > 1e-3 or abs(sy - 1.0) > 1e-3:
                    self.k = scale_camera_matrix(self.base_k, sx, sy)
                    self.get_logger().warning(
                        f"image {w}x{h} differs from calibration "
                        f"{self.calib_width}x{self.calib_height}; scale K by ({sx:.6f}, {sy:.6f})"
                    )
            self.resolution_adapted = True
        # cv::projectPoints applies the supplied distortion to the original image.
        rvec = np.zeros((3, 1), np.float64)
        tvec = np.zeros((3, 1), np.float64)
        uv, _ = cv2.projectPoints(cam, rvec, tvec, self.k, self.d)
        uv = uv.reshape(-1, 2)
        in_image = (
            np.isfinite(uv).all(axis=1)
            & (uv[:, 0] >= 0)
            & (uv[:, 0] < w - 1)
            & (uv[:, 1] >= 0)
            & (uv[:, 1] < h - 1)
        )

        colors = np.zeros((len(cam), 3), np.uint8)
        if in_image.any():
            u = np.clip(np.rint(uv[in_image, 0]).astype(int), 0, w - 1)
            v = np.clip(np.rint(uv[in_image, 1]).astype(int), 0, h - 1)
            colors[in_image] = image[v, u]

        stamp = msg.header.stamp
        self.cloud_pub.publish(make_xyzrgb(cam, colors, stamp, self.camera_frame))
        self.publish_camera_info(stamp, w, h)

        self.cloud_count += 1
        if self.cloud_count % self.overlay_every_n == 0:
            overlay = image.copy()
            u = np.rint(uv[in_image, 0]).astype(int)
            v = np.rint(uv[in_image, 1]).astype(int)
            depth = cam[in_image, 2]
            # Near points green/yellow; far points cyan. Bright enough on dark images.
            near = np.clip(1.0 - depth / min(self.max_range, 20.0), 0.0, 1.0)
            for uu, vv, nn in zip(u, v, near):
                color = (int(40 + 180 * (1 - nn)), 255, int(40 + 120 * nn))
                cv2.circle(overlay, (int(uu), int(vv)), self.point_size, color, -1, lineType=cv2.LINE_AA)
            cv2.putText(
                overlay,
                f"LiDAR in camera FoV: {int(in_image.sum())}/{len(cam)}  "
                f"Rcl/Pcl: {Path(str(self.get_parameter('calib_file').value)).name}",
                (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                (0, 0, 0),
                3,
                cv2.LINE_AA,
            )
            cv2.putText(
                overlay,
                "green=near, blue=far | static scene only",
                (12, 52),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 0, 0),
                2,
                cv2.LINE_AA,
            )
            out = self.bridge.cv2_to_imgmsg(overlay, encoding="bgr8")
            out.header.stamp = stamp
            out.header.frame_id = self.camera_frame
            self.overlay_pub.publish(out)

        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self.last_log_ns > 5_000_000_000:
            self.last_log_ns = now_ns
            self.get_logger().info(
                f"image={self.image_count} cloud={self.cloud_count}; "
                f"projected {int(in_image.sum())} points inside {w}x{h}"
            )


def rotation_to_quaternion(r):
    """Return x,y,z,w for a proper rotation matrix."""
    tr = np.trace(r)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=np.float64)
    return q / np.linalg.norm(q)


def main():
    from rclpy.executors import ExternalShutdownException

    rclpy.init()
    node = None
    try:
        node = AlignmentCheck()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
