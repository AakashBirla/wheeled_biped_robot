"""ros2_control with mock hardware (no robot needed): exercises the controller configuration.
   ros2 launch wheeled_biped_description mock_control.launch.py"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("wheeled_biped_description")
    xacro_file = os.path.join(share, "urdf", "wheeled_biped.urdf.xacro")
    controllers = os.path.join(share, "config", "ros2_controllers.yaml")
    robot_description = ParameterValue(Command(["xacro ", xacro_file, " use_ros2_control:=true"]), value_type=str)
    spawn = lambda name: Node(package="controller_manager", executable="spawner", arguments=[name])  # noqa: E731
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="controller_manager", executable="ros2_control_node", parameters=[controllers], output="screen"),
        spawn("joint_state_broadcaster"),
        spawn("leg_position_controller"),
        spawn("wheel_velocity_controller"),
    ])
