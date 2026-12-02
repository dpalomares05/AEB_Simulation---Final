#!/usr/bin/env python3
"""aeb_can: manda la desaceleración del AEB a la Speedgoat por CAN (ID 0xD2, 50 Hz).

Entradas:
  /aeb/accel_cmd          std_msgs/Float32   de aeb_node (0 en modo sombra: con enable_output false no frena)
  /aeb/state              std_msgs/String    de aeb_node
  /spdg/driver_braking    std_msgs/Float64   0/1: solo con cancelar_con_freno:=true cancela el pedido
Salida:
  /to_can_bus             can_msgs/Frame     ID 0xD2, 4 bytes (formato en aeb_ros/can_frame.py)

    ros2 launch aeb_ros aeb.launch.py can:=true enable_output:=true
    ros2 launch aeb_ros aeb.launch.py can:=true prueba_decel:=-1.0                       # prueba: fijo, BrakeReq 0
    ros2 launch aeb_ros aeb.launch.py can:=true prueba_decel:=-1.0 prueba_brake:=true    # prueba: fijo, BrakeReq 1

aeb_node_can corre aeb_node y aeb_can en UN solo proceso: en ROS 2 Humble eso es un solo participante DDS. En el
vehículo CycloneDDS tiene pocos lugares libres (Failed to find a free participant index) y con dos procesos el
segundo no arrancaba. aeb.launch.py lo usa con can:=true.
"""
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32, Float64, String

from can_msgs.msg import Frame

from aeb_ros.can_frame import CAN_ID, DLC, AebCan


class AebCanNode(Node):
    def __init__(self):
        super().__init__("aeb_can")
        P = lambda k, v: self.declare_parameter(k, v).value
        self.can_id = P("can_id", CAN_ID)
        rate = P("rate_hz", 50.0)
        # cancelar_con_freno: apagado por defecto. En el vehículo /spdg/driver_braking se pone en 1 con el PROPIO
        # frenado del AEB (el actuador pisa el pedal), y cancelaba el pedido a media frenada. El conductor sigue
        # pudiendo anular: la Speedgoat le da prioridad a su pedal.
        cancelar = P("cancelar_con_freno", False)
        self.aeb = AebCan(timeout=P("timeout_s", 0.2), cancelar_con_freno=cancelar)
        # Modo de prueba: prueba_decel != 0 -> manda siempre ese DecelReq (y BrakeReq = prueba_brake), sin el AEB
        prueba_decel, prueba_brake = P("prueba_decel", 0.0), P("prueba_brake", False)
        if prueba_decel != 0.0:
            self.aeb.fijo = (float(prueba_decel), bool(prueba_brake))
            self.get_logger().warning(f"MODO PRUEBA: la trama manda SIEMPRE DecelReq {prueba_decel:.3f} m/s², "
                                      f"BrakeReq {int(bool(prueba_brake))}. El AEB no se usa.")
        self.create_subscription(Float32, P("topics.accel_cmd", "/aeb/accel_cmd"),
                                 lambda m: self.aeb.on_accel_cmd(self.now_s(), m.data), 10)
        self.create_subscription(String, P("topics.state", "/aeb/state"),
                                 lambda m: self.aeb.on_state(self.now_s(), m.data), 10)
        self.create_subscription(Float64, P("topics.driver_braking", "/spdg/driver_braking"),
                                 lambda m: self.aeb.on_driver_braking(self.now_s(), m.data), qos_profile_sensor_data)
        self.pub = self.create_publisher(Frame, P("topics.can_out", "/to_can_bus"), 10)
        self._ultimo = None
        self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info(f"aeb_can listo: ID 0x{self.can_id:X}, {rate:.0f} Hz -> "
                               f"{self.get_parameter('topics.can_out').value}; cancelar con /spdg/driver_braking: "
                               f"{'SÍ' if cancelar else 'no'}")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_timer(self):
        data, decel, brake, motivo = self.aeb.tick(self.now_s())
        m = Frame()
        m.header.stamp = self.get_clock().now().to_msg()
        m.id = self.can_id
        m.is_rtr = m.is_extended = m.is_error = False
        m.dlc = DLC
        m.data = list(data)
        self.pub.publish(m)
        if (brake, motivo) != self._ultimo:
            texto = f"BrakeReq {int(brake)}, DecelReq {decel:.3f} m/s²" + (f" ({motivo})" if motivo else "")
            # rclpy (Humble) no deja cambiar el nivel de una misma línea de log entre llamadas: dos llamadas
            if brake:
                self.get_logger().warning(texto)
            else:
                self.get_logger().info(texto)
            self._ultimo = (brake, motivo)


def main():
    rclpy.init()
    node = AebCanNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main_juntos():
    """aeb_node + aeb_can en un solo proceso (un solo participante DDS)."""
    from aeb_ros.aeb_node import AebNode
    rclpy.init()
    nodos = [AebNode(), AebCanNode()]
    ex = SingleThreadedExecutor()
    for n in nodos:
        ex.add_node(n)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for n in nodos:
            n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
