#!/usr/bin/env python3
"""Nodo ROS 2 del AEB ("El Fantástico"): señales del vehículo -> aeb_core -> /aeb/accel_cmd.

Entradas (tópicos de los bags del 2026-10-30, ver ros2/BTN_D_MAX_3.md). El objetivo sale de UNA fuente
(objects.source):
  /tracking/fastpoly_smart/tracks   autoware_perception_msgs/TrackedObjects  tracks del stack (LiDAR + radar) [tracks]
  /radar_front/PointCloudObject     sensor_msgs/PointCloud2   objetos del ARS548 (x, y, z, vx, vy)   [objetos]
  /radar_front/PointCloudDetection  sensor_msgs/PointCloud2   detecciones crudas (solo objects.source=detecciones)
  /spdg/vehicle_speed               std_msgs/Float64          km/h
  /spdg/accel_long                  std_msgs/Float64          m/s²
  /spdg/yaw_rate                    std_msgs/Float64          deg/s, positivo a la izquierda
  /spdg/throttle                    std_msgs/Float64          crudo; libera la retención en parada
  /spdg/driver_braking              std_msgs/Float64          0/1 (diagnóstico)
  /vehicle/slope                    geometry_msgs/Vector3Stamped (solo con inputs.use_slope_pitch)
  /supervisor/limits                av_msgs/CommandLimits     tope de frenado y autoridad (si av_msgs está)
  /aeb/override                     std_msgs/Bool             anula el AEB mientras sea true (opcional)
Salidas:
  /aeb/accel_cmd     std_msgs/Float32  m/s², NEGATIVO al frenar, 0 sin frenar (0 en modo sombra)
  /aeb/accel_shadow  std_msgs/Float32  lo que mandaría aunque esté en modo sombra o sin autoridad
  /aeb/state         std_msgs/String   INACTIVO / ALERTA / FRENANDO / DETENIDO
  /aeb/fault         std_msgs/String   "" / "ego" / "lider" (entrada vencida)
  /aeb/debug         std_msgs/String   JSON con BTN, d_req, TTC, distancia, velocidades, tope...

Arranca en modo sombra (enable_output: false). Parámetros: config/aeb_fantastico.yaml.
"""

import json
import math

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Float32, Float64, String

from aeb_ros import conversions as cv
from aeb_ros.params import DEFAULTS
from aeb_ros.runner import AebRunner

try:
    from autoware_perception_msgs.msg import TrackedObjects
except ImportError:          # solo hace falta con objects.source = tracks
    TrackedObjects = None

try:
    from av_msgs.msg import CommandLimits
except ImportError:          # sin av_msgs compilado: el nodo funciona sin /supervisor/limits
    CommandLimits = None

TOPICS = {
    "tracks": "/tracking/fastpoly_smart/tracks",
    "objects": "/radar_front/PointCloudObject",
    "detections": "/radar_front/PointCloudDetection",
    "speed": "/spdg/vehicle_speed",
    "accel": "/spdg/accel_long",
    "yaw_rate": "/spdg/yaw_rate",
    "throttle": "/spdg/throttle",
    "driver_braking": "/spdg/driver_braking",
    "slope": "/vehicle/slope",
    "limits": "/supervisor/limits",
    "override": "/aeb/override",
}


def _ros_value(v):
    """Valor de DEFAULTS -> valor declarable como parámetro (None -> -1.0: "sin límite")."""
    if v is None:
        return -1.0
    if isinstance(v, (list, tuple)):
        return [float(x) for x in v]
    if isinstance(v, bool) or isinstance(v, str):
        return v
    return float(v)


def _finite(x):
    return round(float(x), 3) if x is not None and math.isfinite(x) else None


class AebNode(Node):
    def __init__(self):
        super().__init__("aeb_node")
        self.declare_parameter("enable_output", False)
        self.declare_parameter("limits_required", False)
        self.declare_parameter("rate_hz", 20.0)
        for k, v in TOPICS.items():
            self.declare_parameter(f"topics.{k}", v)
        for sec, vals in DEFAULTS.items():
            for k, v in vals.items():
                self.declare_parameter(f"{sec}.{k}", _ros_value(v))

        overrides = {}
        for sec, vals in DEFAULTS.items():
            for k, v in vals.items():
                val = self.get_parameter(f"{sec}.{k}").value
                if k == "yaw_rate_max_brake" and val < 0:
                    val = None                  # -1: sin restricción por giro
                overrides[f"{sec}.{k}"] = val
        self.run = AebRunner(overrides, enable_output=self.get_parameter("enable_output").value,
                             limits_required=self.get_parameter("limits_required").value)
        topic = lambda k: self.get_parameter(f"topics.{k}").value
        sd = qos_profile_sensor_data

        fuente = {"tracks": "tracks", "objetos": "objects"}.get(self.run.source, "detections")
        if self.run.source == "tracks":
            if TrackedObjects is None:
                raise RuntimeError("objects.source = tracks necesita autoware_perception_msgs (bdi_interfaces): "
                                   "compílalo y haz source de su install, o usa objects.source:=objetos")
            self.create_subscription(TrackedObjects, topic("tracks"), self.on_tracks, sd)
        elif self.run.source == "objetos":
            self.create_subscription(PointCloud2, topic("objects"), self.on_objects, sd)
        else:
            self.create_subscription(PointCloud2, topic("detections"), self.on_detections, sd)
        f64 = [("speed", self.run.on_speed_kmh), ("accel", self.run.on_accel), ("yaw_rate", self.run.on_yaw_rate_deg),
               ("throttle", self.run.on_throttle), ("driver_braking", self.run.on_driver_braking)]
        for key, fn in f64:
            self.create_subscription(Float64, topic(key), lambda m, fn=fn: fn(self.now_s(), m.data), sd)
        self.create_subscription(Vector3Stamped, topic("slope"), lambda m: self.run.on_slope(self.now_s(), m.vector.x),
                                 sd)
        self.create_subscription(Bool, topic("override"), lambda m: self.run.on_override(self.now_s(), m.data), 10)
        if CommandLimits is not None:
            self.create_subscription(CommandLimits, topic("limits"), self.on_limits, 10)
        elif self.run.limits_required:
            self.get_logger().error("limits_required = true pero av_msgs no está disponible: el AEB nunca mandará "
                                    "freno. Compila bdi_interfaces/av_msgs y haz source de su install.")

        self.pub_cmd = self.create_publisher(Float32, "/aeb/accel_cmd", 10)
        self.pub_shadow = self.create_publisher(Float32, "/aeb/accel_shadow", 10)
        self.pub_state = self.create_publisher(String, "/aeb/state", 10)
        self.pub_fault = self.create_publisher(String, "/aeb/fault", 10)
        self.pub_debug = self.create_publisher(String, "/aeb/debug", 10)
        self._last_state = self._last_fault = None
        self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.on_timer)
        p = self.run.p
        self.get_logger().info(
            f"AEB listo. Fuente: {self.run.source} ({topic(fuente)}). "
            f"D_max {p['aeb']['d_max']} m/s², btn_on {p['aeb']['btn_on']} (≈ {p['aeb']['btn_on'] * p['aeb']['d_max']:.2f}"
            f" m/s²), tau {p['aeb']['tau']} s, d0 {p['aeb']['d0']} m. "
            f"{'SALIDA ACTIVA' if self.run.enable_output else 'MODO SOMBRA (/aeb/accel_cmd = 0)'}; "
            f"/supervisor/limits {'obligatorio' if self.run.limits_required else 'opcional'}"
            f"{'' if CommandLimits else ' (av_msgs no disponible)'}.")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_tracks(self, msg):
        st = msg.header.stamp
        self.run.on_tracks(self.now_s(), st.sec + st.nanosec * 1e-9, cv.tracked_objects_array(msg))

    def on_objects(self, msg):
        x, y, z, vx, vy = cv.pointcloud2_fields(msg, ("x", "y", "z", "vx", "vy"))
        self.run.on_radar_objects(self.now_s(), x, y, z, vx, vy)

    def on_detections(self, msg):
        x, y, z, v = cv.pointcloud2_fields(msg)
        self.run.on_radar_points(self.now_s(), x, y, z, v)

    def on_limits(self, msg):
        self.run.on_limits(self.now_s(), msg.min_accel, msg.longitudinal_authority)

    def on_timer(self):
        t = self.now_s()
        s = self.run.tick(t)
        o = s.out
        self.pub_cmd.publish(Float32(data=float(s.accel_cmd)))
        self.pub_shadow.publish(Float32(data=float(s.accel_shadow)))
        self.pub_state.publish(String(data=o.state))
        self.pub_fault.publish(String(data=o.fault))
        lead = self.run.lead_raw
        dbg = {"t": round(t, 3), "state": o.state, "fault": o.fault, "accel_cmd": round(s.accel_cmd, 3),
               "accel_shadow": round(s.accel_shadow, 3), "limit": round(s.limit, 2), "btn": _finite(o.btn),
               "d_req": _finite(o.d_req), "ttc": _finite(o.ttc), "dist": _finite(o.distance),
               "closing": _finite(o.closing_speed), "v_obj": _finite(o.target_speed),
               "v_ego": _finite(self.run.speed), "a_ego": _finite(self.run.accel),
               "yaw_rate_deg": _finite(-math.degrees(self.run.yaw)), "driver_braking": self.run.driver_braking,
               "throttle": _finite(self.run.throttle), "candidato": _finite(lead.distance) if lead else None,
               "confirm": (self.run.track_confirm.count if self.run.source == "tracks" else self.run.confirm.count),
               "latencia": _finite(self.run.latency), "fuente": self.run.source,
               "released": s.released, "enable_output": self.run.enable_output}
        self.pub_debug.publish(String(data=json.dumps(dbg)))
        self._log_changes(o, s, dbg)

    def _log_changes(self, o, s, dbg):
        log = self.get_logger()
        if o.state != self._last_state:
            msg = (f"estado {self._last_state} -> {o.state} | v_ego {dbg['v_ego']} m/s, dist {dbg['dist']} m, "
                   f"cierre {dbg['closing']} m/s, d_req {dbg['d_req']} m/s², TTC {dbg['ttc']} s, "
                   f"mando {s.accel_shadow:.2f} m/s²{'' if self.run.enable_output else ' (sombra)'}")
            if o.state in ("FRENANDO", "DETENIDO"):     # rclpy: una severidad fija por línea de llamada
                log.warning(msg)
            else:
                log.info(msg)
            self._last_state = o.state
        if s.released:
            log.info(f"retención en parada liberada ({s.released})")
        if o.fault != self._last_fault:
            if o.fault:
                log.warning(f"falla de entrada: {o.fault} (sin datos recientes)")
            elif self._last_fault:
                log.info("entradas recuperadas")
            self._last_fault = o.fault


def main():
    rclpy.init()
    node = AebNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Humble: Ctrl+C llega como ExternalShutdownException
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
