"""Publish live product detections in the robot's planning frame."""

from pathlib import Path
import time

from builtin_interfaces.msg import Duration
import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray

from .detector import ProductDetector, overlay
from .geometry import DepthProjector
from .rgbd import RgbdStream

DETECTIONS_TOPIC = "/cell/detections"
OVERLAY_TOPIC = "/cell/camera/detections_overlay"


class PerceptionNode(Node):
    """Process each camera timestamp once and publish world-frame carton estimates."""

    def __init__(self):
        super().__init__("shelf_perception")
        self.declare_parameter("model_path", Parameter.Type.STRING)
        self.declare_parameter("item_names", Parameter.Type.STRING_ARRAY)
        self.declare_parameter("item_sizes", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("workspace_min", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("workspace_max", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("max_rate_hz", 4.0)
        names = self.get_parameter("item_names").value
        sizes = self.get_parameter("item_sizes").value
        if len(sizes) != 3 * len(names) or len(set(names)) != len(names):
            raise ValueError("Expected one size triple per unique product ID")
        catalog = {name: sizes[3 * i : 3 * i + 3] for i, name in enumerate(names)}
        model_path = Path(self.get_parameter("model_path").value)
        self.detector = ProductDetector.load(
            model_path,
            catalog,
            self.get_parameter("workspace_min").value,
            self.get_parameter("workspace_max").value,
        )
        self.world = self.get_parameter("world_frame").value
        self.stream = RgbdStream(self, self.world)
        self.projector = None
        self.last_stamp_ns = -1
        self.detections = self.create_publisher(Detection3DArray, DETECTIONS_TOPIC, 5)
        self.images = self.create_publisher(Image, OVERLAY_TOPIC, qos_profile_sensor_data)
        self.markers = self.create_publisher(MarkerArray, "/cell/perception_markers", 5)
        self.timer = self.create_timer(
            1 / self.get_parameter("max_rate_hz").value, self.process_frame
        )
        self.get_logger().info(
            f"Loaded {model_path.name} for {', '.join(self.detector.class_names)}"
        )

    def process_frame(self):
        frame = self.stream.latest
        if frame is None or frame.stamp.nanoseconds <= self.last_stamp_ns:
            return
        self.last_stamp_ns = frame.stamp.nanoseconds
        if self.projector is None or self.projector.camera != frame.camera:
            self.projector = DepthProjector(frame.camera, frame.transform)
        start = time.perf_counter()
        products = self.detector.detect(frame.rgb, self.projector.world_points(frame.depth))
        processing_ms = (time.perf_counter() - start) * 1e3
        message = Detection3DArray()
        message.header.frame_id = self.world
        message.header.stamp = frame.stamp.to_msg()
        markers = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for index, product in enumerate(products):
            detection = Detection3D(header=message.header, id=product.name)
            center = detection.bbox.center
            center.position.x, center.position.y, center.position.z = map(
                float, product.object_center
            )
            # The task assumes upright, shelf-aligned cartons; rotation is known.
            center.orientation.w = 1.0
            size = detection.bbox.size
            size.x, size.y, size.z = map(float, product.size)
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = product.name
            hypothesis.hypothesis.score = product.score
            hypothesis.pose.pose = center
            detection.results = [hypothesis]
            message.detections.append(detection)
            marker = Marker(
                header=message.header,
                ns="product_front",
                id=index,
                type=Marker.SPHERE,
                action=Marker.ADD,
                lifetime=Duration(sec=1),
            )
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(
                float, product.front_center
            )
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = 0.018
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.2, 0.9, 0.8, 1.0
            markers.markers.append(marker)
        self.detections.publish(message)
        self.markers.publish(markers)
        if self.images.get_subscription_count():
            annotated = overlay(frame.rgb, products, processing_ms)
            image = Image(
                height=frame.camera.height,
                width=frame.camera.width,
                encoding="bgr8",
                step=3 * frame.camera.width,
                data=annotated.tobytes(),
            )
            image.header.stamp = message.header.stamp
            image.header.frame_id = frame.frame_id
            self.images.publish(image)


def main():
    cv2.setNumThreads(2)
    rclpy.init()
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
