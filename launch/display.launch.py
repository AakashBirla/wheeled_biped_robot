"""Visualise WB-8 in RViz with joint sliders.
   ros2 launch wheeled_biped_description display.launch.py [gui:=true]"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("wheeled_biped_description")
    xacro_file = os.path.join(share, "urdf", "wheeled_biped.urdf.xacro")
    rviz_cfg = os.path.join(share, "config", "display.rviz")
    gui = LaunchConfiguration("gui")
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " use_ros2_control:=false"]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui", condition=IfCondition(gui)),
        Node(package="joint_state_publisher", executable="joint_state_publisher", condition=UnlessCondition(gui)),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg]),
    ])
