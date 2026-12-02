"""AEB de El Fantástico: aeb_node. Arranca en modo sombra (/aeb/accel_cmd = 0; lo que mandaría va en /aeb/accel_shadow).

    ros2 launch aeb_ros aeb.launch.py
    ros2 launch aeb_ros aeb.launch.py can:=true enable_output:=true   # frena: trama 0xD2 a la Speedgoat
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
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
        DeclareLaunchArgument("cancelar_con_freno", default_value="false",
                              description="true: /spdg/driver_braking cancela el pedido de freno (en el vehículo se "
                                          "activa con el propio frenado del AEB: dejar en false)"),
        DeclareLaunchArgument("prueba_decel", default_value="0.0",
                              description="PRUEBA: != 0 -> la trama 0xD2 manda siempre este DecelReq [m/s²], sin el AEB"),
        DeclareLaunchArgument("prueba_brake", default_value="false",
                              description="PRUEBA: BrakeReq que acompaña a prueba_decel"),
        Node(package="aeb_ros", executable="aeb_node", name="aeb_node", output="screen",
             condition=UnlessCondition(a("can")),
             parameters=[a("params"), {
                 "enable_output": ParameterValue(a("enable_output"), value_type=bool),
                 "limits_required": ParameterValue(a("limits_required"), value_type=bool),
                 "use_sim_time": ParameterValue(a("use_sim_time"), value_type=bool)}]),
        # can:=true -> aeb_node y aeb_can en UN proceso (un solo participante DDS; en el vehículo no caben dos).
        # Sin name=: renombraría a los dos nodos. El YAML va por nombre de nodo (aeb_node:).
        Node(package="aeb_ros", executable="aeb_node_can", output="screen",
             condition=IfCondition(a("can")),
             parameters=[a("params"), {
                 "cancelar_con_freno": ParameterValue(a("cancelar_con_freno"), value_type=bool),
                 "prueba_decel": ParameterValue(a("prueba_decel"), value_type=float),
                 "prueba_brake": ParameterValue(a("prueba_brake"), value_type=bool),
                 "enable_output": ParameterValue(a("enable_output"), value_type=bool),
                 "limits_required": ParameterValue(a("limits_required"), value_type=bool),
                 "use_sim_time": ParameterValue(a("use_sim_time"), value_type=bool)}]),
    ])
