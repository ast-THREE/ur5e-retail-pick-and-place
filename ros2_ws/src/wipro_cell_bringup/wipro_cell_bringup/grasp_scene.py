"""Keep the MoveIt world and attached body in step with the suction sequence."""

from copy import deepcopy

from geometry_msgs.msg import Pose
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    AttachedCollisionObject,
    CollisionObject,
    ObjectColor,
    PlanningScene,
    PlanningSceneComponents,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from scipy.spatial.transform import Rotation
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA

CUP_LINK = "wipro_suction_cup"


def xyz(pose):
    return [pose.position.x, pose.position.y, pose.position.z]


def quat(pose):
    q = pose.orientation
    return [q.x, q.y, q.z, q.w]


def pose_at(position, orientation=(0.0, 0.0, 0.0, 1.0)):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, position)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(
        float, orientation
    )
    return pose


def relative_pose(reference, obj):
    """Express obj in reference's frame, given both poses in the same world frame."""
    inverse = Rotation.from_quat(quat(reference)).inv()
    world_offset = [
        object_coord - reference_coord
        for reference_coord, object_coord in zip(xyz(reference), xyz(obj))
    ]
    offset = inverse.apply(world_offset)
    rotation = inverse * Rotation.from_quat(quat(obj))
    return pose_at(offset, rotation.as_quat())


def collision_box(name, pose, size, frame):
    obj = CollisionObject(id=name, pose=pose, operation=CollisionObject.ADD)
    obj.header.frame_id = frame
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
    obj.primitive_poses = [pose_at([0.0, 0.0, 0.0])]
    return obj


def allow_contact(matrix, name, fixture):
    """Permit only the named object's existing support contact."""
    result = deepcopy(matrix)
    for entry in (name, fixture):
        if entry not in result.entry_names:
            result.entry_names.append(entry)
            for row in result.entry_values:
                row.enabled.append(False)
            result.entry_values.append(
                AllowedCollisionEntry(enabled=[False] * len(result.entry_names))
            )
    first = result.entry_names.index(name)
    second = result.entry_names.index(fixture)
    result.entry_values[first].enabled[second] = True
    result.entry_values[second].enabled[first] = True
    return result


class GraspScene:
    """Update product collision geometry as vision, grasp, and placement change it."""

    def __init__(self, node, items, carry_margin):
        self.node = node
        self.items = {item["id"]: {"size": item["size"], "color": item["color"]} for item in items}
        self.carry_margin = carry_margin
        self.apply_client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.get_client = node.create_client(GetPlanningScene, "/get_planning_scene")

    def apply(self, world=(), attached=(), matrix=None, colors=()):
        """Apply a scene diff while keeping unrelated robot and fixture state."""
        update = PlanningScene(is_diff=True)
        update.world.collision_objects = list(world)
        update.robot_state.is_diff = True
        update.robot_state.attached_collision_objects = list(attached)
        update.object_colors = list(colors)
        if matrix is not None:
            update.allowed_collision_matrix = matrix
        response = self.node.service(
            self.apply_client, ApplyPlanningScene.Request(scene=update), "scene update"
        )
        if not response.success:
            raise RuntimeError("MoveIt rejected the scene update")

    def matrix(self):
        request = GetPlanningScene.Request(
            components=PlanningSceneComponents(
                components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
            )
        )
        return self.node.service(
            self.get_client, request, "read allowed collisions"
        ).scene.allowed_collision_matrix

    def world_box(self, name, pose):
        return collision_box(name, pose, self.items[name]["size"], "world")

    def color(self, name):
        r, g, b, a = map(float, self.items[name]["color"])
        return ObjectColor(id=name, color=ColorRGBA(r=r, g=g, b=b, a=a))

    def refresh(self, poses):
        if poses:
            self.apply(
                world=[self.world_box(name, pose) for name, pose in poses.items()],
                colors=[self.color(name) for name in poses],
            )

    def attach(self, name, pose_in_cup, matrix):
        """Move a carton from the world scene to the cup and add carry clearance."""
        size = [length + 2 * self.carry_margin for length in self.items[name]["size"]]
        carried = AttachedCollisionObject(
            link_name=CUP_LINK,
            touch_links=[CUP_LINK],
            object=collision_box(name, pose_in_cup, size, CUP_LINK),
        )
        # MoveIt removes a same-ID world body when it attaches the object.
        self.apply(attached=[carried], matrix=matrix, colors=[self.color(name)])

    def place(self, name, resting_pose):
        """Return a released carton to the world scene at its expected resting pose."""
        remove = AttachedCollisionObject(
            link_name=CUP_LINK, object=CollisionObject(id=name, operation=CollisionObject.REMOVE)
        )
        self.apply(
            world=[self.world_box(name, resting_pose)], attached=[remove], colors=[self.color(name)]
        )
