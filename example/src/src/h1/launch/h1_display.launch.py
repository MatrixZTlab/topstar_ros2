"""h1_display.launch.py — show H1 v1 or v2 in RViz (robot_state_publisher + TF).

Usage:
  ros2 launch topstar_ros2_example h1_display.launch.py                   # v2, zero pose
  ros2 launch topstar_ros2_example h1_display.launch.py source:=lowstate  # follow /lowstate
  ros2 launch topstar_ros2_example h1_display.launch.py variant:=v1
  ros2 launch topstar_ros2_example h1_display.launch.py gui:=true         # sliders (needs
        ros-humble-joint-state-publisher-gui)
  ros2 launch topstar_ros2_example h1_display.launch.py rviz:=false       # TF only

Arguments:
  variant  v1 | v2 (default v2)
  source   static | lowstate (default static): where /joint_states comes from
  gui      true -> joint_state_publisher_gui instead of the bridge
  rviz     true | false
"""
from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_PKG = "topstar_ros2_example"
_URDF = {"v1": ("h1", "Topstar.urdf"), "v2": ("h1_v2", "h1_v2.urdf")}


def _robot_description(share: str, variant: str) -> str:
    sub, fname = _URDF[variant]
    with open(os.path.join(share, "urdf", sub, fname)) as f:
        text = f.read()
    # Topstar.urdf (v1) points at a non-existent "Topstar" package.
    return text.replace("package://Topstar/meshes/", f"package://{_PKG}/urdf/h1/meshes/")


def _setup(context):
    share = get_package_share_directory(_PKG)
    variant = LaunchConfiguration("variant").perform(context).lower()
    if variant not in _URDF:
        raise RuntimeError(f"variant must be v1 or v2, got {variant!r}")
    source = LaunchConfiguration("source").perform(context).lower()
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": _robot_description(share, variant)}],
            output="screen",
        ),
    ]
    if gui:
        nodes.append(Node(package="joint_state_publisher_gui",
                          executable="joint_state_publisher_gui", output="screen"))
    else:
        nodes.append(Node(
            package=_PKG, executable="h1_joint_state_bridge", output="screen",
            parameters=[{"variant": variant, "source": source}],
        ))
    return nodes


def generate_launch_description() -> LaunchDescription:
    rviz_cfg = os.path.join(get_package_share_directory(_PKG), "config", "h1", "h1_display.rviz")
    return LaunchDescription([
        DeclareLaunchArgument("variant", default_value="v2", description="v1 or v2"),
        DeclareLaunchArgument("source", default_value="static", description="static or lowstate"),
        DeclareLaunchArgument("gui", default_value="false", description="joint_state_publisher_gui"),
        DeclareLaunchArgument("rviz", default_value="true", description="start rviz2"),
        OpaqueFunction(function=_setup),
        Node(
            package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg],
            output="screen", condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
