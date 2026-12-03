"""AebRunner: aeb_core con las señales del vehículo, sin ROS. Lo usan el nodo (aeb_node.py) y el replay (offline.py).

Entradas crudas (unidades del vehículo) -> conversions -> AebPipeline -> mando [m/s²] recortado.

Además del núcleo:
- Retención en parada (DETENIDO): el núcleo la mantiene hasta un reset. Aquí se libera cuando el conductor pisa el
  acelerador (throttle > throttle_override) o si el ego vuelve a moverse (> release_hold_speed: la retención ya no
  está actuando, p. ej. en modo sombra o con el conductor manejando), o tras hold_stop_s completamente detenido.
- driver_override del núcleo (anula el AEB mientras dure) queda para una señal explícita (`on_override`); el freno
  del conductor no anula el AEB.
- Tope: min(d_max, |min_accel| de /supervisor/limits) y sin autoridad longitudinal -> 0.
"""

import math
from dataclasses import dataclass, replace

import numpy as np

from aeb_core.interfaces import EgoState
from aeb_core.logic import DETENIDO, FRENANDO
from aeb_ros import conversions as cv
from aeb_ros.objects import LeadConfirm, ObjectTracks, TrackConfirm, select_lead, select_lead_tracks
from aeb_ros.params import build_pipeline, merged

NAN = float("nan")


@dataclass
class Salida:
    out: object                 # aeb_core AebOutput
    accel_cmd: float            # [m/s²] lo que va a /aeb/accel_cmd (negativo al frenar)
    accel_shadow: float         # [m/s²] lo mismo sin enable_output ni autoridad (modo sombra)
    limit: float                # [m/s²] tope en vigor
    released: str               # "" o motivo de liberación de la retención en este ciclo


class AebRunner:
    def __init__(self, overrides=None, enable_output=False, limits_required=False):
        self.p = merged(overrides)
        self.pipe = build_pipeline(self.p)
        o = self.p["objects"]
        self.confirm = LeadConfirm(o["n_confirm"], o["confirm_gate"])
        self.tracks = ObjectTracks()
        self.track_confirm = TrackConfirm(self.p["tracks"]["n_confirm"])
        self.latency = NAN          # latencia del último mensaje de tracks [s] (diagnóstico)
        self.lead_raw = None        # candidato antes de confirmar (diagnóstico)
        self.enable_output = enable_output
        self.limits_required = limits_required
        self.speed = self.accel = NAN
        self.yaw = 0.0
        self.pitch = 0.0
        self.throttle = NAN
        self.driver_braking = False
        self.override = False
        self.min_accel = None
        self.authority = None       # None: no ha llegado /supervisor/limits
        self.limits_stamp = None
        self._ego_stamp = None
        self._t_quieto = None       # desde cuándo el ego está completamente detenido en DETENIDO (hold_stop_s)

    # ---------- entradas (t en s, unidades del vehículo) ----------
    def on_speed_kmh(self, t, kmh):
        self.speed = cv.speed_kmh_to_mps(kmh)
        self._send_ego(t)

    def on_accel(self, t, a):
        self.accel = float(a)
        self._send_ego(t)

    def on_yaw_rate_deg(self, t, deg_s):
        self.yaw = cv.yaw_rate_deg_left_to_rad_right(deg_s)     # núcleo: positivo a la derecha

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
        """/tracking/fastpoly_smart/tracks como array (conversions.tracked_objects_array). t: llegada; stamp:
        header.stamp (el instante que describe). Devuelve el LeadState elegido (o None)."""
        if self.source != "tracks":
            return None
        p = self.p["tracks"]
        v = self.speed if math.isfinite(self.speed) else 0.0
        lat = t - stamp
        self.latency = lat
        if lat > p["latencia_max"]:
            return None                 # demasiado viejo: no se usa (si no llegan nuevos, salta el timeout)
        lead_raw, tid = select_lead_tracks(arr, v, -self.yaw, p)
        if lead_raw is not None and p["compensar_latencia"] and lat > 0.0:
            # la distancia describe el instante stamp: se proyecta con la velocidad de cierre hasta ahora
            lead_raw = replace(lead_raw, distance=max(lead_raw.distance - (v - lead_raw.speed) * lat, 0.0))
        self.lead_raw = lead_raw
        lead = self.track_confirm.update(lead_raw, tid)
        self.pipe.on_lead(t, lead)
        return lead

    def on_radar_points(self, t, x, y, z, v):
        """/radar_front/PointCloudDetection (solo con objects.source = "detecciones")."""
        if self.source != "detecciones":
            return
        r = self.p["radar"]
        self.pipe.on_radar(t, cv.radar_points_to_detections(x, y, z, v, r["yaw_deg"], r["lateral_offset"],
                                                            r["to_bumper"]))

    def _send_ego(self, t):
        if math.isfinite(self.speed):
            self.pipe.on_ego(t, EgoState(speed=self.speed, accel=self.accel, pitch=self.pitch,
                                         driver_override=self.override, yaw_rate=self.yaw))
            self._ego_stamp = t

    # ---------- ciclo ----------
    def limits_ok(self, t):
        if self.limits_stamp is None:
            return False
        return t - self.limits_stamp <= self.p["inputs"].get("limits_timeout", 0.5)

    def tick(self, t):
        released = self._release_hold(t)
        out = self.pipe.tick(t)
        lim_fresh = self.limits_ok(t)
        limit = cv.brake_limit(self.p["aeb"]["d_max"], self.min_accel if lim_fresh else None)
        authority = (self.authority if lim_fresh else False) if self.limits_required else \
            (self.authority if lim_fresh else True)
        shadow = cv.accel_command(out, limit)
        cmd = cv.accel_command(out, limit, enabled=self.enable_output, longitudinal_authority=authority)
        return Salida(out, cmd, shadow, limit, released)

    def _release_hold(self, t=None):
        logic = self.pipe.logic
        frenando_retenido = logic.state == FRENANDO and self.p["aeb"].get("hold_until_stop", False)
        if logic.state != DETENIDO:
            self._t_quieto = None
        if logic.state != DETENIDO and not frenando_retenido:
            return ""
        thr = self.p["inputs"].get("throttle_override", 16.0)
        if math.isfinite(self.throttle) and self.throttle > thr:
            logic.reset()                    # el conductor acelera: suelta la frenada retenida o la parada
            return "acelerador"
        if frenando_retenido:
            return ""
        if math.isfinite(self.speed) and self.speed > self.p["aeb"].get("release_hold_speed", 1.0):
            logic.reset()
            return "ego_en_movimiento"
        # Parada cumplida: tras hold_stop_s completamente detenido (< stop_speed) suelta. El tiempo vuelve a contar
        # si el ego se mueve. hold_stop_s <= 0: retiene hasta acelerador / movimiento, como antes.
        espera = self.p["aeb"].get("hold_stop_s", 0.0)
        if espera > 0.0 and t is not None:
            if math.isfinite(self.speed) and self.speed < self.p["aeb"].get("stop_speed", 0.05):
                if self._t_quieto is None:
                    self._t_quieto = t
                if t - self._t_quieto >= espera:
                    logic.reset()
                    self._t_quieto = None
                    return "parada_cumplida"
            else:
                self._t_quieto = None
        return ""
