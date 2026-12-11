"""Read cell geometry and generate the Gazebo world from the shared configuration."""

import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


def load_scene(path):
    data = yaml.safe_load(Path(path).read_text())
    seen = set()
    for obj in data["static_boxes"] + data["items"]:
        if obj["id"] in seen:
            raise ValueError(f"Duplicate collision ID: {obj['id']}")
        seen.add(obj["id"])
        if len(obj["size"]) != 3 or min(obj["size"]) <= 0:
            raise ValueError(f"Invalid dimensions: {obj['id']}")
        if len(obj["position"]) != 3 or not all(math.isfinite(v) for v in obj["position"]):
            raise ValueError(f"Invalid position: {obj['id']}")
    for obj in data["items"]:
        if obj["mass"] <= 0:
            raise ValueError(f"Invalid mass: {obj['id']}")
    return data


def add(parent, tag, text=None, **attrs):
    elem = ET.SubElement(parent, tag, attrs)
    if text is not None:
        elem.text = str(text)
    return elem


def numbers(values):
    return " ".join(f"{v:.9g}" for v in values)


def box_visual(link, name, size, color, position=None):
    visual = add(link, "visual", name=name)
    if position is not None:
        add(visual, "pose", numbers(position + [0, 0, 0]))
    box = add(add(visual, "geometry"), "box")
    add(box, "size", numbers(size))
    mat = add(visual, "material")
    add(mat, "ambient", numbers(color))
    add(mat, "diffuse", numbers(color))
    add(mat, "specular", "0.15 0.15 0.15 1")


def add_body(world, obj, dynamic=False):
    """Add a fixed obstacle or a carton with mass, inertia, and friction."""
    model = add(world, "model", name=obj["id"])
    add(model, "static", "false" if dynamic else "true")
    # Start products just above their supporting shelf so physics settles them.
    position = list(obj["position"])
    if dynamic:
        position[2] += 0.001
    add(model, "pose", numbers(position + [0, 0, 0]))
    link = add(model, "link", name="body")
    if dynamic:
        mass = obj["mass"]
        x, y, z = obj["size"]
        inertial = add(link, "inertial")
        add(inertial, "mass", mass)
        inertia = add(inertial, "inertia")
        for tag, value in [
            ("ixx", mass * (y * y + z * z) / 12),
            ("iyy", mass * (x * x + z * z) / 12),
            ("izz", mass * (x * x + y * y) / 12),
            ("ixy", 0),
            ("ixz", 0),
            ("iyz", 0),
        ]:
            add(inertia, tag, value)
    collision = add(link, "collision", name="collision")
    box = add(add(collision, "geometry"), "box")
    add(box, "size", numbers(obj["size"]))
    ode = add(add(add(collision, "surface"), "friction"), "ode")
    add(ode, "mu", 0.8)
    add(ode, "mu2", 0.8)
    box_visual(link, "package" if dynamic else "visual", obj["size"], obj["color"])
    if dynamic:
        # Visual-only package bands; collision remains the exact bounding box.
        x, y, z = obj["size"]
        box_visual(
            link,
            "label_panel",
            [0.0005, y * 0.82, z * 0.53],
            [0.96, 0.95, 0.89, 1],
            [-x / 2 - 0.0003, 0, -z * 0.05],
        )
        box_visual(
            link,
            "brand_stripe",
            [0.0006, y * 0.82, z * 0.09],
            obj["color"],
            [-x / 2 - 0.0006, 0, z * 0.02],
        )


def world_xml(scene, suction=None):
    """Build the SDF text used by the official UR simulation launch."""
    root = ET.Element("sdf", version="1.9")
    world = add(root, "world", name=scene["world_name"])
    physics = add(world, "physics", name="1ms", type="ignored")
    add(physics, "max_step_size", 0.001)
    add(physics, "real_time_factor", 1.0)
    add(world, "gravity", "0 0 -9.81")
    for suffix, system in [
        ("physics", "Physics"),
        ("user-commands", "UserCommands"),
        ("scene-broadcaster", "SceneBroadcaster"),
        ("contact", "Contact"),
    ]:
        add(world, "plugin", filename=f"gz-sim-{suffix}-system", name=f"gz::sim::systems::{system}")
    light = add(world, "light", name="workcell_light", type="directional")
    add(light, "pose", "0 0 4 0 0 0")
    add(light, "diffuse", "0.85 0.85 0.85 1")
    add(light, "specular", "0.2 0.2 0.2 1")
    add(light, "direction", "-0.3 0.4 -0.9")
    add(light, "cast_shadows", "true")
    atten = add(light, "attenuation")
    add(atten, "range", 20)
    add(atten, "constant", 0.9)
    render_scene = add(world, "scene")
    add(render_scene, "ambient", "0.5 0.5 0.5 1")
    add(render_scene, "background", "0.82 0.85 0.88 1")
    for obj in scene["static_boxes"]:
        add_body(world, obj)
    for obj in scene["items"]:
        add_body(world, obj, dynamic=True)
    if "camera" in scene:
        add_camera(world, scene["camera"])
    if suction is not None:
        system = add(
            world, "plugin", filename="libwipro_suction_system.so", name="wipro::SuctionSystem"
        )
        for key, value in suction.items():
            add(system, key, value)
        for item in scene["items"]:
            product = add(system, "product")
            add(product, "id", item["id"])
            add(product, "size", numbers(item["size"]))
    ET.indent(root, space="  ")
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode") + "\n"


def add_camera(world, config):
    sensors = add(
        world, "plugin", filename="gz-sim-sensors-system", name="gz::sim::systems::Sensors"
    )
    add(sensors, "render_engine", "ogre2")
    model = add(world, "model", name="shelf_camera")
    add(model, "static", "true")
    add(model, "pose", numbers(config["pose"]))
    link = add(model, "link", name="camera_link")
    sensor = add(link, "sensor", name="rgbd", type="rgbd_camera")
    add(sensor, "always_on", "true")
    add(sensor, "update_rate", config["rate_hz"])
    add(sensor, "topic", "/shelf_camera")
    camera = add(sensor, "camera")
    add(camera, "horizontal_fov", config["horizontal_fov"])
    image = add(camera, "image")
    add(image, "width", config["width"])
    add(image, "height", config["height"])
    add(image, "format", "R8G8B8")
    clip = add(camera, "clip")
    add(clip, "near", 0.12)
    add(clip, "far", 3.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(world_xml(load_scene(args.config)))
    print(args.output)
