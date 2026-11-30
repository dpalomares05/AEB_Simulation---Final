"""Conversión entre los mensajes del vehículo y las entradas/salidas de aeb_core. Sin ROS: se prueba con unittest.

Convenciones verificadas en los bags del 2026-10-30 (contra /lio/odometry, ros2/BTN_D_MAX_3.md):
  /spdg/vehicle_speed   km/h
  /spdg/yaw_rate        deg/s, positivo a la izquierda (antihorario)
  radar `v`             m/s, negativo al acercarse (igual que aeb_core)
  radar x, y, azimuth   x adelante, y a la IZQUIERDA (ROS, REP-103)

aeb_core usa y a la DERECHA y yaw_rate positivo a la derecha (convención heredada de CARLA).
"""

import math

import numpy as np

from aeb_core.interfaces import Detections

KMH = 1 / 3.6


def radar_points_to_detections(x, y, z, v, yaw_deg=0.0, lateral_offset=0.0, to_bumper=0.0):
    """Detecciones del radar (marco del sensor, ROS) -> Detections del núcleo (marco del auto, y a la derecha).

    yaw_deg:        yaw de montaje del radar respecto del auto [°]
    lateral_offset: y del radar respecto del eje del auto [m], positivo a la izquierda
    to_bumper:      el radar está esto detrás de la defensa delantera [m]: la distancia queda de defensa a objeto
    El Doppler se usa tal cual (la traslación de unos centímetros cambia muy poco la línea de vista).
    """
    x, y, z, v = (np.asarray(a, dtype=float) for a in (x, y, z, v))
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    xv = c * x - s * y - to_bumper
    yv = s * x + c * y + lateral_offset
    y_core = -yv                                   # núcleo: y a la derecha
    rh = np.hypot(xv, y_core)
    return Detections(depth=np.hypot(rh, z), azimuth=np.arctan2(y_core, xv), altitude=np.arctan2(z, rh),
                      velocity=v)


def pointcloud2_fields(msg, names=("x", "y", "z", "v")):
    """Columnas de un sensor_msgs/PointCloud2 como arrays float (sin depender de sensor_msgs_py)."""
    dtypes = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}
    order = ">" if msg.is_bigendian else "<"
    fields = {f.name: f for f in msg.fields}
    missing = [n for n in names if n not in fields]
    if missing:
        raise KeyError(f"PointCloud2 sin los campos {missing}; tiene {sorted(fields)}")
    n = msg.width * msg.height
    dt = np.dtype({"names": list(names),
                   "formats": [order + dtypes[fields[k].datatype] for k in names],
                   "offsets": [fields[k].offset for k in names],
                   "itemsize": msg.point_step})
    arr = np.frombuffer(bytes(msg.data), dtype=dt, count=n)
    return [arr[k].astype(float) for k in names]


def speed_kmh_to_mps(kmh):
    return float(kmh) * KMH


def yaw_rate_deg_left_to_rad_right(deg_s):
    return -math.radians(float(deg_s))


def slope_to_pitch(grade):
    """/vehicle/slope (pendiente, positiva subiendo) -> cabeceo [rad], negativo con la nariz abajo."""
    return math.atan(float(grade))


def brake_limit(d_max, supervisor_min_accel=None):
    """Tope del mando [m/s², positivo]: min(D_max, |min_accel| del supervisor) si llega."""
    if supervisor_min_accel is None or not math.isfinite(supervisor_min_accel):
        return d_max
    return max(0.0, min(d_max, -supervisor_min_accel))


def accel_command(out, limit, enabled=True, longitudinal_authority=True):
    """AebOutput -> aceleración [m/s²] para /aeb/accel_cmd: negativa al frenar, 0 si no frena."""
    if not enabled or not longitudinal_authority:
        return 0.0
    d = min(out.d_cmd, limit) if math.isfinite(out.d_cmd) else 0.0
    return -d if d > 0.0 else 0.0
