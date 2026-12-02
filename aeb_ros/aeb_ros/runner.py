"""AebRunner experimental: solo validación en modo sombra, sin actuación física.

Entradas crudas -> conversions -> AebPipeline -> demanda virtual [m/s²].
Mantiene la lógica original de liberación en parada. El comando físico es cero.
Vigencia independiente para velocidad y aceleración del ego.
La autoridad del supervisor y la retención física aún requieren validación HIL.
"""

import math
from dataclasses import dataclass, replace

import numpy as np

from aeb_core.interfaces import EgoState
from aeb_core.logic import DETENIDO
from aeb_ros import conversions as cv
from aeb_ros.objects import LeadConfirm, ObjectTracks, TrackConfirm, select_lead, select_lead_tracks
from aeb_ros.params import build_pipeline, merged

NAN = float("nan")


@dataclass
class Salida:
    out: object
    accel_cmd: float
    accel_shadow: float
    limit: float
    released: str


class AebRunner:
    def __init__(self, overrides=None, enable_output=False, limits_required=False):
        if enable_output:
            raise RuntimeError("Experimental AEB latch: shadow mode only")

        self.p = merged(overrides)
        self.pipe = build_pipeline(self.p)
        self.pipe.logic.allow_virtual_evaluation()
        o = self.p["objects"]
        self.confirm = LeadConfirm(o["n_confirm"], o["confirm_gate"])
        self.tracks = ObjectTracks()
        self.track_confirm = TrackConfirm(self.p["tracks"]["n_confirm"])
        self.latency = NAN
        self.lead_raw = None
        self.enable_output = False
        self.limits_required = limits_required
        self.speed = self.accel = NAN
        self.yaw = 0.0
        self.pitch = 0.0
        self.throttle = NAN
        self.driver_braking = False
        self.override = False
        self.min_accel = None
        self.authority = None
        self.limits_stamp = None
        self._ego_stamp = None
        self._speed_stamp = None
        self._accel_stamp = None

    # ---------- entradas (t en s, unidades del vehículo) ----------
    def on_speed_kmh(self, t, kmh):
        self.speed = cv.speed_kmh_to_mps(kmh)
        self._speed_stamp = t
        self._send_ego(t)

    def on_accel(self, t, a):
        self.accel = float(a)
        self._accel_stamp = t
        self._send_ego(t)

    def on_yaw_rate_deg(self, t, deg_s):
        self.yaw = cv.yaw_rate_deg_left_to_rad_right(deg_s)

    def on_slope(self, t, grade):
        if self.p["inputs"].get("use_slope_pitch", False):
            self.pitch = cv.slope_to_pitch(grade)

    def on_throttle(self, t, raw):
        self.throttle = float(raw)

    def on_driver_braking(self, t, flag):
        self.driver_braking = bool(flag > 0.5)

    def on_override(self, t, flag):
        self.override = bool(flag)
        self._send_ego(t)

    def on_limits(self, t, min_accel, longitudinal_authority):
        self.min_accel, self.authority, self.limits_stamp = float(min_accel), bool(longitudinal_authority), t

    @property
    def source(self):
        return self.p["objects"]["source"]

    def on_radar_objects(self, t, x, y, z, vx, vy):
        """/radar_front/PointCloudObject. Devuelve el LeadState elegido (o None)."""
        if self.source != "objetos":
            return None
        v = self.speed if math.isfinite(self.speed) else 0.0
        first_x = self.tracks.update(t, x, y, vx)
        o = self.p["objects"]
        self.lead_raw = select_lead(x, y, vx, v, -self.yaw, o, z=z, first_gap=np.asarray(first_x) - o["x_to_gap"])
        lead = self.confirm.update(t, self.lead_raw, v)
        self.pipe.on_lead(t, lead)
        return lead

    def on_tracks(self, t, stamp, arr):
        """/tracking/fastpoly_smart/tracks como array."""
        if self.source != "tracks":
            return None
        p = self.p["tracks"]
        v = self.speed if math.isfinite(self.speed) else 0.0
        lat = t - stamp
        self.latency = lat
        if lat > p["latencia_max"]:
            return None
        lead_raw, tid = select_lead_tracks(arr, v, -self.yaw, p)
        if lead_raw is not None and p["compensar_latencia"] and lat > 0.0:
            lead_raw = replace(lead_raw, distance=max(lead_raw.distance - (v - lead_raw.speed) * lat, 0.0))
        self.lead_raw = lead_raw
        lead = self.track_confirm.update(lead_raw, tid)
        self.pipe.on_lead(t, lead)
        return lead

    def on_radar_points(self, t, x, y, z, v):
        """/radar_front/PointCloudDetection (solo con objects.source = detecciones)."""
        if self.source != "detecciones":
            return
        r = self.p["radar"]
        self.pipe.on_radar(t, cv.radar_points_to_detections(x, y, z, v, r["yaw_deg"], r["lateral_offset"],
                                                            r["to_bumper"]))

    def _send_ego(self, t):
        # La vigencia del ego depende de ambas señales, no del último callback.
        if self._speed_stamp is None or self._accel_stamp is None:
            return

        stamp = min(self._speed_stamp, self._accel_stamp)
        self.pipe.on_ego(
            stamp,
            EgoState(speed=self.speed, accel=self.accel, pitch=self.pitch,
                     driver_override=self.override, yaw_rate=self.yaw)
        )
        self._ego_stamp = stamp

    # ---------- ciclo ----------
    def limits_ok(self, t):
        if self.limits_stamp is None:
            return False
        return t - self.limits_stamp <= self.p["inputs"].get("limits_timeout", 0.5)

    def tick(self, t):
        released = self._release_hold()
        out = self.pipe.tick(t)
        lim_fresh = self.limits_ok(t)
        limit = cv.brake_limit(self.p["aeb"]["d_max"], self.min_accel if lim_fresh else None)
        shadow = cv.accel_command(out, limit)
        # Esta referencia experimental nunca solicita actuación física.
        cmd = 0.0
        return Salida(out, cmd, shadow, limit, released)

    def _release_hold(self):
        logic = self.pipe.logic
        if logic.state != DETENIDO:
            return ""
        thr = self.p["inputs"].get("throttle_override", 16.0)
        if math.isfinite(self.throttle) and self.throttle > thr:
            logic.reset()
            return "acelerador"
        if math.isfinite(self.speed) and self.speed > self.p["aeb"].get("release_hold_speed", 1.0):
            logic.reset()
            return "ego_en_movimiento"
        return ""
