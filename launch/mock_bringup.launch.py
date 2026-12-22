"""Launch the kokalos ros2_control plugin against the mock buses (no hardware).

  ros2 launch kokalos mock_bringup.launch.py

Starts robot_state_publisher (it publishes /robot_description, which
controller_manager reads in Jazzy), ros2_control_node, joint_state_broadcaster
and a position ForwardCommandController for all 43 actuators. Then try:

  ros2 topic echo /joint_states --once
  ros2 topic pub --once /position_controller/commands std_msgs/msg/Float64MultiArray \
      "{data: [0.1, 0, 0, 0.3, 0, 0, 0.1, 0, 0, 0.3, 0, 0, 0, 0, 0, 0, 0.2, 0, -0.4, 0, -0.2, 0, -0.4, \
               0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("kokalos")
    with open(os.path.join(share, "urdf", "kokalos_mock_demo.urdf")) as f:
        robot_description = f.read()
    controllers = os.path.join(share, "config", "mock_controllers.yaml")

    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[controllers], output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "position_controller"]),
    ])
