"""AEB de El Fantástico: aeb_node. Arranca en modo sombra (/aeb/accel_cmd = 0; lo que mandaría va en /aeb/accel_shadow).

    ros2 launch aeb_ros aeb.launch.py
    ros2 launch aeb_ros aeb.launch.py can:=true enable_output:=true   # frena: trama 0xD2 a la Speedgoat
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("aeb_ros"), "config", "aeb_fantastico.yaml")
    a = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("params", default_value=cfg),
        DeclareLaunchArgument("enable_output", default_value="false"),
        DeclareLaunchArgument("limits_required", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("can", default_value="false",
                              description="true: aeb_can manda la trama 0xD2 a la Speedgoat por /to_can_bus"),
        Node(package="aeb_ros", executable="aeb_node", name="aeb_node", output="screen",
             parameters=[a("params"), {
                 "enable_output": ParameterValue(a("enable_output"), value_type=bool),
                 "limits_required": ParameterValue(a("limits_required"), value_type=bool),
                 "use_sim_time": ParameterValue(a("use_sim_time"), value_type=bool)}]),
        Node(package="aeb_ros", executable="aeb_can", name="aeb_can", output="screen",
             condition=IfCondition(a("can")),
             parameters=[{"use_sim_time": ParameterValue(a("use_sim_time"), value_type=bool)}]),
    ])
