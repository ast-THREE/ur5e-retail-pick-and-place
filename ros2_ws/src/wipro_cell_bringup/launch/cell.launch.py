"""Compose official UR launches with a generated retail world and collision node."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from wipro_cell_bringup.scene import load_scene, world_xml


def launch_setup(context):
    share = Path(get_package_share_directory("wipro_cell_bringup"))
    scene_path = LaunchConfiguration("scene_config").perform(context)
    rviz_enabled = LaunchConfiguration("launch_rviz").perform(context)
    gazebo_enabled = LaunchConfiguration("gazebo_gui").perform(context)
    generated = Path.home() / ".ros/wipro_cell/retail_cell.sdf"
    generated.parent.mkdir(parents=True, exist_ok=True)
    generated.write_text(world_xml(load_scene(scene_path)))
    ur_share = Path(get_package_share_directory("ur_simulation_gz"))
    moveit_share = Path(get_package_share_directory("ur_moveit_config"))
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(ur_share / "launch/ur_sim_control.launch.py")),
        launch_arguments={
            "ur_type": "ur5e", "description_file": str(share / "urdf/ur5e.urdf.xacro"),
            "world_file": str(generated), "launch_rviz": "false",
            "gazebo_gui": gazebo_enabled,
        }.items(),
    )
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(moveit_share / "launch/ur_moveit.launch.py")),
        launch_arguments={
            "ur_type": "ur5e", "use_sim_time": "true", "launch_servo": "false",
            "launch_rviz": rviz_enabled,
        }.items(),
    )
    scene = Node(
        package="wipro_cell_bringup", executable="scene_publisher", output="screen",
        parameters=[{"scene_config": scene_path, "use_sim_time": True}],
    )
    # Capture display options before the first include changes shared launch
    # arguments. Keep the shared context for UR's deferred OnProcessExit actions.
    return [simulation, moveit, scene]


def generate_launch_description():
    share = Path(get_package_share_directory("wipro_cell_bringup"))
    return LaunchDescription([
        DeclareLaunchArgument("scene_config", default_value=str(share / "config/cell.yaml")),
        DeclareLaunchArgument("gazebo_gui", default_value="true"),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        OpaqueFunction(function=launch_setup),
    ])
