"""Objetivo del AEB: de los tracks del stack (fuente "tracks", al final) o de la lista de objetos del ARS548
(/radar_front/PointCloudObject, fuente "objetos").

Por qué no las detecciones crudas: en los bags del 2026-10-30 la elevación de cada detección es muy ruidosa
(los puntos de un auto a 10 m van de z = −3.7 a +0.3 m), así que el filtro de altura de RadarTarget descarta al
líder y deja pasar reflejos estáticos; en el replay daba decenas de activaciones falsas. El tracker interno del
radar ya agrupa, filtra y da la velocidad de cada objeto.

PointCloudObject (campos x, y, z, vx, vy): marco "de vehículo" del radar, origen 0.79 m detrás del sensor, x adelante,
y a la izquierda; vx, vy RELATIVAS al ego. El punto de referencia es aproximadamente el CENTRO del objeto.
Desfases medidos contra /leader/state (145 coincidencias, ros2/BTN_D_MAX_3.md):
    distancia de defensa a defensa ≈ x − 2.95 m      (0.79 origen + 0.17 radar-defensa + ~2.0 medio largo del líder)
    y respecto del eje del auto     ≈ y + 0.25 m
Para objetos cortos (peatón) el medio largo de 2 m subestima la distancia: es conservador.

Corredor: se curva con el giro del ego, y_camino(x) = κ x² / 2 con κ = yaw_rate / v (ROS: positivo a la izquierda).
"""

import math

import numpy as np

from aeb_core.interfaces import LeadState
from aeb_ros.conversions import T, box_extent


def in_corridor(x, y, v_ego, yaw_rate_left, p):
    """Máscara de objetos dentro del corredor (curvo con el giro). Devuelve (máscara, gap)."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    gap = x - p["x_to_gap"]
    yv = y + p["y_offset"]
    kappa = yaw_rate_left / v_ego if v_ego > p["v_min_curvature"] else 0.0
    kappa = max(-p["kappa_max"], min(p["kappa_max"], kappa))
    y_path = 0.5 * kappa * np.maximum(x, 0.0) ** 2
    return (gap > -0.5) & (gap < p["range_max"]) & (np.abs(yv - y_path) < p["half_width"]), gap


def select_lead(x, y, vx, v_ego, yaw_rate_left, p, z=None, first_gap=None):
    """Objeto más cercano dentro del corredor -> LeadState (distancia de defensas, velocidad absoluta) o None.

    x, y, vx: arrays del PointCloudObject. v_ego [m/s]. yaw_rate_left [rad/s] positivo a la izquierda.
    p: sección "objects" de params.
    z: altura del objeto; se descartan los de z < z_min (objetos bajos: piso, topes).
    first_gap: distancia a la que apareció cada objeto (ObjectTracks); se descartan los que aparecieron más cerca
        que birth_min (reflejos que nacen junto a la defensa; un obstáculo real se ve llegar desde lejos).
    """
    x, y, vx = (np.asarray(a, float) for a in (x, y, vx))
    if len(x) == 0:
        return None
    m, gap = in_corridor(x, y, v_ego, yaw_rate_left, p)
    if z is not None:
        m &= np.asarray(z, float) >= p.get("z_min", -np.inf)
    if first_gap is not None:
        m &= np.asarray(first_gap, float) >= p.get("birth_min", 0.0)
    if not m.any():
        return None
    i = np.flatnonzero(m)[np.argmin(gap[m])]
    return LeadState(distance=max(float(gap[i]), 0.0), speed=float(v_ego + vx[i]), accel=math.nan)


class ObjectTracks:
    """Asociación simple de los objetos entre ciclos (PointCloudObject no trae ID): vecino más cercano sobre (x, y)
    con la posición predicha por vx. Solo sirve para saber a qué distancia apareció cada objeto."""

    def __init__(self, gate_x=1.5, gate_y=1.0, max_missed=3):
        self.gate_x, self.gate_y, self.max_missed = gate_x, gate_y, max_missed
        self.tracks = []            # [x, y, vx, x_primera, perdidos]
        self._stamp = None

    def update(self, t, x, y, vx):
        """Devuelve, para cada objeto de entrada, la x a la que se vio por primera vez."""
        dt = t - self._stamp if self._stamp is not None else 0.0
        self._stamp = t
        x, y, vx = (np.asarray(a, float) for a in (x, y, vx))
        first = x.copy()
        free = set(range(len(x)))
        pairs = []
        for ti, tr in enumerate(self.tracks):
            px = tr[0] + tr[2] * dt
            for j in range(len(x)):
                ex, ey = abs(x[j] - px), abs(y[j] - tr[1])
                if ex < self.gate_x and ey < self.gate_y:
                    pairs.append((ex + ey, ti, j))
        used = set()
        for _, ti, j in sorted(pairs):
            if ti in used or j not in free:
                continue
            used.add(ti)
            free.discard(j)
            tr = self.tracks[ti]
            tr[0], tr[1], tr[2], tr[4] = x[j], y[j], vx[j], 0
            first[j] = tr[3]
        for ti, tr in enumerate(self.tracks):
            if ti not in used:
                tr[0] += tr[2] * dt
                tr[4] += 1
        self.tracks = [tr for tr in self.tracks if tr[4] <= self.max_missed]
        for j in free:
            self.tracks.append([x[j], y[j], vx[j], x[j], 0])
        return first


class LeadConfirm:
    """Confirmación del objetivo: solo se entrega cuando su distancia evoluciona como predice su velocidad de cierre,
    ACUMULADA desde que apareció, durante n_confirm ciclos seguidos.

    En los bags casi todas las activaciones falsas eran objetos a 1–3 m, con Doppler de objeto quieto, cuya distancia
    NO bajaba aunque el ego avanzaba (reflejos del piso / topes cerca de la defensa, z ≈ 0.4 m): no son obstáculos
    físicos. Comparando ciclo a ciclo pasan (0.15 m por ciclo); acumulado, en 0.3 s a 10 km/h la distancia debió bajar
    ~0.8 m y no bajó.
    Una vez confirmado, el objetivo se sigue entregando mientras cada ciclo siga siendo coherente con el anterior.
    """

    def __init__(self, n_confirm, gate):
        self.n_confirm, self.gate = n_confirm, gate
        self.reset()

    def reset(self):
        self.count = 0
        self._last = self._stamp = None
        self._anchor = None        # distancia al aparecer
        self._disp = 0.0           # acercamiento esperado acumulado desde entonces [m]

    def _restart(self, lead):
        self.count, self._anchor, self._disp = 1, lead.distance, 0.0

    def update(self, t, lead, v_ego):
        if lead is None:
            self.reset()
            return None
        if self._last is None or t <= self._stamp:
            self._restart(lead)
        else:
            dt = t - self._stamp
            closing = v_ego - 0.5 * (lead.speed + self._last.speed)
            step_pred = self._last.distance - closing * dt
            self._disp += closing * dt
            confirmed = self.count >= self.n_confirm
            if abs(lead.distance - step_pred) >= self.gate:
                self._restart(lead)                 # salto: otro objeto
            elif not confirmed and abs(lead.distance - (self._anchor - self._disp)) >= self.gate:
                self._restart(lead)                 # no se acerca como debería: no es un obstáculo
            else:
                self.count += 1
        self._last, self._stamp = lead, t
        return lead if self.count >= self.n_confirm else None


# ---------- Fuente "tracks": /tracking/fastpoly_smart/tracks (tracker del stack, LiDAR + radar) ----------
#
# Cajas 3D de la red del LiDAR seguidas por el tracker del stack, con ID estable y velocidad absoluta: no traen los
# reflejos del piso ni los objetos que nacen pegados a la defensa del radar, así que aquí no hacen falta z_min,
# birth_min ni la confirmación por distancia. Ver conversions.tracked_objects_array para el formato.
#   distancia de defensas = x_min de la caja (esquina más cercana) − front_x (eje trasero -> defensa delantera)
#   corredor: la caja tiene que entrar en ±half_width del camino (curvo con el giro), medido en su borde más cercano
#   velocidad del objetivo: la componente x de su velocidad absoluta

def select_lead_tracks(arr, v_ego, yaw_rate_left, p):
    """Track más cercano dentro del corredor -> (LeadState, id) o (None, None).

    arr: array de conversions.tracked_objects_array. v_ego [m/s]. yaw_rate_left [rad/s] positivo a la izquierda.
    p: sección "tracks" de params.
    """
    arr = np.asarray(arr, float).reshape(-1, len(T))
    if len(arr) == 0:
        return None, None
    x_min, y_min, y_max = box_extent(arr[:, T["x"]], arr[:, T["y"]], arr[:, T["yaw"]], arr[:, T["length"]],
                                     arr[:, T["width"]])
    gap = x_min - p["front_x"]
    kappa = yaw_rate_left / v_ego if v_ego > p["v_min_curvature"] else 0.0
    kappa = max(-p["kappa_max"], min(p["kappa_max"], kappa))
    y_path = 0.5 * kappa * np.maximum(x_min, 0.0) ** 2
    m = (gap > -0.5) & (gap < p["range_max"])
    m &= (y_max > y_path - p["half_width"]) & (y_min < y_path + p["half_width"])     # la caja toca el corredor
    if p.get("quietos_en_recta", False):
        # un objeto quieto solo cuenta si además está en el corredor recto: girando, el corredor curvo alcanza a los
        # autos estacionados del costado (en los bags, la mayoría de las activaciones falsas)
        quieto = np.hypot(arr[:, T["vx"]], arr[:, T["vy"]]) < p.get("v_quieto", 0.5)
        recto = (y_max > -p["half_width"]) & (y_min < p["half_width"])
        m &= ~quieto | recto
    m &= arr[:, T["prob"]] >= p.get("min_prob", 0.0)
    labels = p.get("labels")
    if labels:
        m &= np.isin(arr[:, T["label"]], labels)
    if not m.any():
        return None, None
    i = np.flatnonzero(m)[np.argmin(gap[m])]
    return LeadState(distance=max(float(gap[i]), 0.0), speed=float(arr[i, T["vx"]]), accel=math.nan), arr[i, T["id"]]


class TrackConfirm:
    """El objetivo se entrega cuando el MISMO track (mismo ID) fue el elegido en n_confirm mensajes seguidos."""

    def __init__(self, n_confirm):
        self.n_confirm = n_confirm
        self.reset()

    def reset(self):
        self.id, self.count = None, 0

    def update(self, lead, track_id):
        if lead is None:
            self.reset()
            return None
        self.count = self.count + 1 if track_id == self.id else 1
        self.id = track_id
        return lead if self.count >= self.n_confirm else None
