"""Read aligned color and depth with a shared simulation timestamp."""

from dataclasses import dataclass
import time

import message_filters
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from .geometry import Camera, RigidTransform

RGB_TOPIC = "/cell/camera/rgb/image_raw"
DEPTH_TOPIC = "/cell/camera/depth/image_raw"
INFO_TOPIC = "/cell/camera/camera_info"


def rgb_array(message):
    if message.encoding.lower() not in ("rgb8", "bgr8"):
        raise ValueError(f"Unsupported color encoding {message.encoding}")
    rgb = np.ndarray(
        (message.height, message.width, 3),
        dtype=np.uint8,
        buffer=message.data,
        strides=(message.step, 3, 1),
    )
    return rgb if message.encoding.lower() == "rgb8" else rgb[..., ::-1]


def depth_array(message):
    """Read a strided ROS depth image and return metres, preserving invalid values."""
    encoding = message.encoding.upper()
    byte_order = ">" if message.is_bigendian else "<"
    if encoding == "32FC1":
        dtype, scale = np.dtype(byte_order + "f4"), 1.0
    elif encoding == "16UC1":
        dtype, scale = np.dtype(byte_order + "u2"), 0.001
    else:
        raise ValueError(f"Unsupported depth encoding {message.encoding}")
    array = np.ndarray(
        (message.height, message.width),
        dtype=dtype,
        buffer=message.data,
        strides=(message.step, dtype.itemsize),
    )
    return array.astype(np.float32, copy=False) * scale


@dataclass
class Frame:
    rgb: np.ndarray
    depth: np.ndarray
    camera: Camera
    transform: RigidTransform
    stamp: Time
    frame_id: str
    depth_encoding: str


class RgbdStream:
    """Keep the newest RGB-depth pair with matching calibration and timestamped TF."""

    def __init__(self, node, world_frame="world"):
        self.node = node
        self.world_frame = world_frame
        self.info = None
        self.latest = None
        self.pairs = 0
        self.buffer = Buffer(node=node)
        self.tf_listener = TransformListener(self.buffer, node)
        self.info_subscription = node.create_subscription(
            CameraInfo,
            INFO_TOPIC,
            self.on_info,
            qos_profile_sensor_data,
        )
        self.rgb = message_filters.Subscriber(
            node, Image, RGB_TOPIC, qos_profile=qos_profile_sensor_data
        )
        self.depth = message_filters.Subscriber(
            node, Image, DEPTH_TOPIC, qos_profile=qos_profile_sensor_data
        )
        self.sync = message_filters.TimeSynchronizer([self.rgb, self.depth], queue_size=8)
        self.sync.registerCallback(self.on_pair)

    def on_info(self, info):
        self.info = info

    def on_pair(self, rgb, depth):
        if self.info is None:
            return
        try:
            camera = Camera.from_info(self.info)
            frame_id = rgb.header.frame_id
            if (
                not frame_id
                or frame_id != depth.header.frame_id
                or frame_id != self.info.header.frame_id
            ):
                raise ValueError(
                    "Color, depth, and CameraInfo must identify the same optical frame"
                )
            dimensions = (camera.width, camera.height)
            if dimensions != (rgb.width, rgb.height) or dimensions != (depth.width, depth.height):
                raise ValueError("Color, depth, and CameraInfo resolutions differ")
            stamp = Time.from_msg(rgb.header.stamp)
            tf = self.buffer.lookup_transform(self.world_frame, frame_id, stamp)
            self.latest = Frame(
                rgb_array(rgb),
                depth_array(depth),
                camera,
                RigidTransform.from_message(tf.transform),
                stamp,
                frame_id,
                depth.encoding,
            )
            self.pairs += 1
        except (TransformException, ValueError) as exc:
            self.node.get_logger().warning(str(exc), throttle_duration_sec=5.0)

    def wait(self, timeout=20.0, after_ns=-1):
        """Spin until a frame newer than after_ns arrives, with a wall-clock timeout."""
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if self.latest is not None and self.latest.stamp.nanoseconds > after_ns:
                return self.latest
            rclpy.spin_once(self.node, timeout_sec=0.1)
        raise TimeoutError("No synchronized RGB-D frame with CameraInfo and TF")
