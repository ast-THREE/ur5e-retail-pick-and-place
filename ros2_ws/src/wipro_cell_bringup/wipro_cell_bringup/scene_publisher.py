"""Apply the configured commissioning scene to MoveIt, with explicit readiness.

Only applies at startup or through /cell/reapply_scene. Continually overwriting
items would later undo perception updates or reinsert an already picked item.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, ObjectColor, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool, ColorRGBA
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from .scene import load_scene


def collision_object(obj, frame):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = obj["position"]
    pose.orientation.w = 1.0
    result = CollisionObject(id=obj["id"])
    result.header.frame_id = frame
    result.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=obj["size"])]
    result.primitive_poses = [pose]
    result.operation = CollisionObject.ADD
    return result


class ScenePublisher(Node):
    def __init__(self):
        super().__init__("cell_scene")
        default = Path(get_package_share_directory("wipro_cell_bringup")) / "config/cell.yaml"
        self.declare_parameter("scene_config", str(default))
        self.scene = load_scene(self.get_parameter("scene_config").value)
        self.client = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ready_pub = self.create_publisher(Bool, "/cell/scene_ready", durable)
        self.labels_pub = self.create_publisher(MarkerArray, "/cell/labels", durable)
        self.ready_pub.publish(Bool(data=False))
        self.pending = None
        self.applied = False
        self.timer = self.create_timer(0.5, self.try_apply)
        self.service = self.create_service(Trigger, "/cell/reapply_scene", self.reapply)

    def try_apply(self):
        if self.applied or self.pending is not None or not self.client.service_is_ready():
            return
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        for obj in self.scene["static_boxes"] + self.scene["items"]:
            scene.world.collision_objects.append(collision_object(obj, self.scene["frame_id"]))
            r, g, b, a = obj["color"]
            scene.object_colors.append(ObjectColor(id=obj["id"], color=ColorRGBA(r=r, g=g, b=b, a=a)))
        self.pending = self.client.call_async(ApplyPlanningScene.Request(scene=scene))
        self.pending.add_done_callback(self.applied_callback)

    def applied_callback(self, future):
        self.pending = None
        try:
            if not future.result().success:
                raise RuntimeError("MoveIt rejected scene")
            self.applied = True
            self.ready_pub.publish(Bool(data=True))
            labels = MarkerArray()
            for index, obj in enumerate(self.scene["items"]):
                marker = Marker()
                marker.header.frame_id = self.scene["frame_id"]
                marker.ns, marker.id = "products", index
                marker.type = Marker.TEXT_VIEW_FACING
                marker.action = Marker.ADD
                marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = obj["position"]
                marker.pose.position.z += obj["size"][2]/2 + 0.035
                marker.pose.orientation.w = 1.0
                marker.scale.z = 0.035
                marker.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
                marker.text = obj["id"]
                labels.markers.append(marker)
            self.labels_pub.publish(labels)
            self.get_logger().info(f"Applied {len(self.scene['static_boxes'])} fixed and {len(self.scene['items'])} item collision objects; cell scene ready")
        except Exception as exc:
            self.get_logger().error(f"Scene application failed: {exc}; retrying")

    def reapply(self, request, response):
        # Explicit commissioning reset. This does NOT reset Gazebo product poses.
        self.applied = False
        self.ready_pub.publish(Bool(data=False))
        response.success = True
        response.message = "Configured scene scheduled for reapplication; this does not reset Gazebo"
        return response


def main():
    rclpy.init()
    node = ScenePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
