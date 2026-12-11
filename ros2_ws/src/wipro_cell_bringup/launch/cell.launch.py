"""Compose official UR launches with a generated retail world and collision node."""

from pathlib import Path
import math
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParametersFromFile

from wipro_cell_bringup.scene import load_scene, world_xml


def launch_setup(context):
    share = Path(get_package_share_directory("wipro_cell_bringup"))
    scene_path = LaunchConfiguration("scene_config").perform(context)
    rviz_enabled = LaunchConfiguration("launch_rviz").perform(context)
    gazebo_enabled = LaunchConfiguration("gazebo_gui").perform(context)
    generated = Path.home() / ".ros/wipro_cell/retail_cell.sdf"
    generated.parent.mkdir(parents=True, exist_ok=True)
    config = load_scene(scene_path)
    suction_path = Path(get_package_share_directory("wipro_suction")) / "config/suction.yaml"
    suction = yaml.safe_load(suction_path.read_text())
    generated.write_text(world_xml(config, suction))
    ur_share = Path(get_package_share_directory("ur_simulation_gz"))
    moveit_share = Path(get_package_share_directory("ur_moveit_config"))
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(ur_share / "launch/ur_sim_control.launch.py")),
        launch_arguments={
            "ur_type": "ur5e",
            "description_file": str(share / "urdf/ur5e.urdf.xacro"),
            "world_file": str(generated),
            "launch_rviz": "false",
            "gazebo_gui": gazebo_enabled,
        }.items(),
    )
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(moveit_share / "launch/ur_moveit.launch.py")),
        launch_arguments={
            "ur_type": "ur5e",
            "use_sim_time": "true",
            "launch_servo": "false",
            "launch_rviz": rviz_enabled,
        }.items(),
    )
    scene = Node(
        package="wipro_cell_bringup",
        executable="scene_publisher",
        output="screen",
        parameters=[{"scene_config": scene_path, "use_sim_time": True}],
    )
    # Capture display options before the first include changes shared launch
    # arguments. Keep the shared context for UR's deferred OnProcessExit actions.
    suction_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="suction_bridge",
        arguments=[
            "/cell/suction/command@std_msgs/msg/String]gz.msgs.StringMsg",
            "/cell/suction/state@std_msgs/msg/String[gz.msgs.StringMsg",
        ],
        output="screen",
    )
    actions = [
        simulation,
        SetParametersFromFile(str(share / "config/moveit_cell.yaml")),
        moveit,
        scene,
        suction_bridge,
    ]
    if "camera" in config:
        actions.extend(camera_actions(context, share, config))
    if "task" in config and LaunchConfiguration("start_orders").perform(context).lower() == "true":
        actions.append(
            Node(
                package="wipro_cell_bringup",
                executable="execute_orders",
                output="screen",
                parameters=[{"scene_config": scene_path, "use_sim_time": True}],
            )
        )
    return actions


def camera_actions(context, share, config):
    camera = config["camera"]
    x, y, z, roll, pitch, yaw = map(str, camera["pose"])
    link = "shelf_camera_link"
    optical = "shelf_camera_optical_frame"
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="shelf_camera_bridge",
        parameters=[
            {
                "config_file": str(share / "config/camera_bridge.yaml"),
                "override_frame_id": optical,
                "use_sim_time": True,
            }
        ],
        output="screen",
    )
    mount_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="shelf_camera_mount_tf",
        arguments=[
            "--x",
            x,
            "--y",
            y,
            "--z",
            z,
            "--roll",
            roll,
            "--pitch",
            pitch,
            "--yaw",
            yaw,
            "--frame-id",
            config["frame_id"],
            "--child-frame-id",
            link,
        ],
    )
    optical_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="shelf_camera_optical_tf",
        arguments=[
            "--roll",
            str(-math.pi / 2),
            "--yaw",
            str(-math.pi / 2),
            "--frame-id",
            link,
            "--child-frame-id",
            optical,
        ],
    )
    actions = [bridge, mount_tf, optical_tf]
    if LaunchConfiguration("start_detector").perform(context).lower() == "true":
        perception_share = Path(get_package_share_directory("wipro_perception"))
        override = LaunchConfiguration("detector_model").perform(context)
        model = Path(override) if override else perception_share / "models/shelf_forest.xml.gz"
        if model.is_file():
            actions.append(
                Node(
                    package="wipro_perception",
                    executable="detect_products",
                    output="screen",
                    parameters=[
                        {
                            "use_sim_time": True,
                            "world_frame": config["frame_id"],
                            "model_path": str(model),
                            "workspace_min": camera["workspace_min"],
                            "workspace_max": camera["workspace_max"],
                            "item_names": [item["id"] for item in config["items"]],
                            "item_sizes": [
                                value for item in config["items"] for value in item["size"]
                            ],
                        }
                    ],
                )
            )
        else:
            actions.append(
                LogInfo(msg=f"Camera enabled. Train the product detector to create {model}.")
            )
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory("wipro_cell_bringup"))
    return LaunchDescription(
        [
            DeclareLaunchArgument("scene_config", default_value=str(share / "config/cell.yaml")),
            DeclareLaunchArgument("gazebo_gui", default_value="true"),
            DeclareLaunchArgument("launch_rviz", default_value="true"),
            DeclareLaunchArgument("start_detector", default_value="true"),
            DeclareLaunchArgument("start_orders", default_value="true"),
            DeclareLaunchArgument("detector_model", default_value=""),
            OpaqueFunction(function=launch_setup),
        ]
    )
