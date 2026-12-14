# SPDX-License-Identifier: MIT
"""RC2-D11: start RViz for a running Build 1 scene, with the Build 1 configuration or the combined one.

    ros2 launch openamrobot_build1_scene build1.launch.py profile:=fast rviz:=false     # the scene, as always
    ros2 launch tools/d11_rviz_camera_check/launch/d11_rviz.launch.py [rviz_config:=build1|combined|/path/to.rviz] [moveit:=true|false]

`rviz_config` defaults to `build1`: the installed `rviz/build1.rviz` of openamrobot_build1_scene, with the same parameters as
build1.launch.py gives its own `rviz:=true`. `combined` is tools/d11_rviz_camera_check/rc2_combined.rviz. Nothing of the Build 1 scene
changes: build1.launch.py, build1.rviz and the scene package are not edited. Simulation only.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
COMBINED = os.path.join(HERE, "..", "rc2_combined.rviz")


def rviz_config_path(name: str, build1_share: str) -> str:
    """`build1` -> the installed Build 1 configuration, `combined` -> this folder's, anything else is a path."""
    if name == "build1":
        return os.path.join(build1_share, "rviz", "build1.rviz")
    if name == "combined":
        return os.path.normpath(COMBINED)
    return name


def launch_setup(context):
    share = get_package_share_directory("openamrobot_build1_scene")
    path = rviz_config_path(LaunchConfiguration("rviz_config").perform(context), share)
    if not os.path.isfile(path):
        raise RuntimeError(f"rviz_config: {path} is not a file")
    parameters = [{"use_sim_time": True}]
    if LaunchConfiguration("moveit").perform(context) == "true":
        from openamrobot_upperbody_moveit.moveit_config import moveit_config
        config = moveit_config(hardware_profile="gazebo")
        parameters += [config.robot_description, config.robot_description_semantic, config.robot_description_kinematics,
                       config.planning_pipelines, config.joint_limits]
    return [Node(package="rviz2", executable="rviz2", output="log", arguments=["-d", path], parameters=parameters)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rviz_config", default_value="build1",
                              description="build1 (default: Build 1's own file) | combined (RC2-D11) | path to an .rviz file"),
        DeclareLaunchArgument("moveit", default_value="true", choices=["true", "false"],
                              description="give RViz the MoveIt parameters; use the same value as the scene's moveit argument"),
        OpaqueFunction(function=launch_setup),
    ])
