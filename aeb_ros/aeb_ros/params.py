"""Perfil del AEB para el vehículo real ("El Fantástico") y armado de la cadena de aeb_core.

Los valores salen de ros2/BTN_D_MAX_3.md (tope de 3 m/s², pruebas en estacionamiento). Son independientes del
perfil de CARLA en config.py: allá D_max = 6.8 m/s² es la capacidad del vehículo simulado; aquí 3 m/s² es el
límite de autoridad que se le da al AEB.

Todo se puede sobrescribir desde el YAML del nodo (config/aeb_fantastico.yaml) con claves "seccion.clave".
"""

import copy
import math

from aeb_core.crossing import CrossingPredictor
from aeb_core.lead import LeadTracker
from aeb_core.logic import RequiredDecelAEB
from aeb_core.perception import RadarTarget
from aeb_core.pipeline import AebPipeline

DEFAULTS = {
    "aeb": {
        "d_max": 3.0,               # [m/s²] escala del BTN y tope del mando (además se recorta con /supervisor/limits)
        "btn_on": 0.65,             # activa con d_req >= 0.65 × 3 ≈ 2.0 m/s²
        "tau": 0.5,                 # [s] retardo equivalente del freno real (modelo del pedal: 50 % en ~0.5 s)
        "d0": 2.5,                  # [m] distancia final buscada
        "btn_fcw": 0.40,
        "ttc_fcw": 2.6,             # [s]
        "d_off": 0.5,               # [m/s²]
        "release_closing_speed": 0.5,  # [m/s]
        "min_ego_speed": 10 / 3.6,  # [m/s]
        "standstill_speed": 0.3,    # [m/s]
        "static_speed": 0.5,        # [m/s]
        "n_conf_moving": 2,
        "n_conf_static": 3,
        "a_ego_limits": [-12.0, 5.0],  # [m/s²]
        "a_ego_alpha": 0.3,
        "yaw_rate_max_brake": math.radians(15.0),  # [rad/s] girando más que esto solo alerta (None: sin límite)
        "release_hold_speed": 1.0,  # [m/s] si el ego vuelve a moverse estando en DETENIDO, se libera la retención
        "hold_until_stop": True,    # en FRENANDO no suelta hasta detenerse (mando que nunca baja); solo el acelerador
        "hold_stop_s": 1.0,         # [s] en DETENIDO, suelta tras este tiempo completamente detenido (<= 0: no suelta)
        "stop_speed": 0.05,         # [m/s] "completamente detenido": /spdg/vehicle_speed en 0 (resolución 0.32 km/h)
    },
    "perception": {
        "lane_half_width": 1.6,     # [m]
        "min_height": 0.25,         # [m]
        "max_height": 2.5,          # [m]
        "cluster_depth": 1.0,       # [m]
        "ema_alpha": 0.6,
        "hold_frames": 3,
        "ab_alpha": 0.5,
        "new_track_jump": 2.5,      # [m]
        "a_lead_limits": [-10.0, 5.0],
        "a_lead_alpha": 0.3,
    },
    "crossing": {
        "activa": True,
        "ancho_vigilancia": 6.0, "alcance": 45.0, "eps_cluster": 0.6, "percentil_borde": 10,
        "doppler_min": 0.15,        # [m/s] más alto que en CARLA: el ARS548 real es más ruidoso
        "min_puntos": 1, "max_puntos": 400, "gate": 1.2, "ab_alpha": 0.35, "ema_doppler": 0.6,
        "edad_min": 6, "max_perdidos": 3, "v_lat_min": 0.5, "v_lat_max": 5.0, "margen_s": 0.5, "retencion": 4,
    },
    "radar": {
        "mount_z": 0.50,            # [m] sobre el piso (calibración: "z a guess, bumper height")
        "min_range": 0.2,           # [m]
        "pitch_deg": 0.0,           # cabeceo estático del radar
        "yaw_deg": -0.8,            # [°] yaw de montaje (radar_frames.yaml); se corrige en la conversión
        "lateral_offset": 0.50,     # [m] y del radar respecto del eje del auto (positivo a la izquierda)
        "to_bumper": 0.17,          # [m] el radar está esto detrás de la defensa (x 3.70 vs defensa ~3.87)
    },
    "objects": {
        "source": "tracks",         # "tracks" (/tracking/fastpoly_smart/tracks), "objetos" (/radar_front/PointCloudObject)
                                    # o "detecciones" (PointCloudDetection)
        "x_to_gap": 2.95,           # [m] distancia de defensas = x - esto (medido contra /leader/state)
        "y_offset": 0.25,           # [m] y respecto del eje del auto = y + esto
        "half_width": 1.6,          # [m] medio ancho del corredor (centro del objeto)
        "range_max": 60.0,          # [m]
        "kappa_max": 0.2,           # [1/m] curvatura máxima del corredor (radio 5 m)
        "v_min_curvature": 1.0,     # [m/s] por debajo, corredor recto (yaw/v no es confiable)
        "z_min": 0.4,               # [m] altura mínima del objeto (reflejos del piso/topes: mediana ~0.46; autos 0.7–1.1)
        "birth_min": 4.0,           # [m] se ignoran objetos que aparecieron a menos de esto (nacen junto a la defensa)
        "n_confirm": 6,             # ciclos del radar (20 Hz) con distancia coherente antes de aceptar el objetivo
        "confirm_gate": 0.5,        # [m] error permitido entre la distancia medida y la predicha
    },
    "tracks": {                     # fuente "tracks" (objects.py, select_lead_tracks). Calibrado con los bags del
                                    # 2026-10-30 (reporte_replay): 7 activaciones falsas en 28 min, 0 choques en 11
        "front_x": 3.897,           # [m] eje trasero (base_footprint) -> defensa delantera: wheelBase 2.900 + axleToFront 0.997
        "half_width": 1.25,         # [m] medio ancho del corredor: medio ancho del auto (0.98) + 0.27; la CAJA tiene que tocarlo
        "range_max": 60.0,          # [m]
        "kappa_max": 0.2,           # [1/m]
        "v_min_curvature": 1.0,     # [m/s]
        "min_prob": 0.0,            # existence_probability mínima
        "quietos_en_recta": True,   # objetos quietos: además del corredor curvo, tienen que estar en el recto
        "v_quieto": 0.5,            # [m/s] velocidad absoluta por debajo de la cual un objeto se considera quieto
        "labels": [0, 1, 2, 3, 4, 5, 6, 7],  # clases aceptadas: 0 desconocido, 1 auto, 2 camión, 3 bus, 4 remolque,
                                             # 5 moto, 6 bici, 7 peatón
        "n_confirm": 2,             # mensajes seguidos con el mismo ID antes de aceptar el objetivo (10 Hz)
        "compensar_latencia": True,  # proyectar la distancia de header.stamp al instante actual
        "latencia_max": 0.5,        # [s] tope de la compensación (y más vieja que esto el mensaje se descarta)
    },
    "inputs": {
        "target_timeout": 0.25,     # [s]
        "ego_timeout": 0.35,        # [s]
        "limits_timeout": 0.5,      # [s] /supervisor/limits más viejo que esto no cuenta
        "throttle_override": 16.0,  # /spdg/throttle crudo: 14.9 en reposo; por encima, el conductor acelera
        "use_slope_pitch": False,   # cabeceo desde /vehicle/slope (en un estacionamiento plano, 0)
    },
}


def merged(overrides=None):
    """DEFAULTS con overrides {"seccion.clave": valor} o {"seccion": {...}}."""
    p = copy.deepcopy(DEFAULTS)
    for k, v in (overrides or {}).items():
        if isinstance(v, dict):
            p.setdefault(k, {}).update(v)
        else:
            sec, key = k.split(".", 1)
            p[sec][key] = v
    return p


def build_pipeline(p):
    """AebPipeline con el perfil p (salida de merged()).

    objects.source = "tracks" u "objetos": objetivo elegido de los tracks del stack o de la lista de objetos del radar
        -> LeadTracker (fuente "lider").
    objects.source = "detecciones": detecciones crudas -> RadarTarget (+ predicción de cruce si está activa).
    """
    per, rad, aeb = p["perception"], p["radar"], p["aeb"]
    pitch = math.radians(rad["pitch_deg"])
    per = dict(per, a_lead_limits=tuple(per["a_lead_limits"]))
    logic_p = dict(aeb, a_ego_limits=tuple(aeb["a_ego_limits"]))
    logic = RequiredDecelAEB(logic_p, d_max=aeb["d_max"])
    if p["objects"]["source"] in ("objetos", "tracks"):
        return AebPipeline(LeadTracker(per), logic, p["inputs"]["target_timeout"], p["inputs"]["ego_timeout"],
                           "lider")
    perception = RadarTarget(per, rad["mount_z"], rad["min_range"], pitch)
    crossing = None
    if p["crossing"]["activa"]:
        crossing = CrossingPredictor(p["crossing"], per["lane_half_width"], rad["mount_z"], rad["min_range"],
                                     per["min_height"], per["max_height"], pitch)
    return AebPipeline(perception, logic, p["inputs"]["target_timeout"], p["inputs"]["ego_timeout"], "radar", crossing)


def parse_set(items):
    """["aeb.btn_on=0.75", "objects.source=detecciones"] -> {"aeb.btn_on": 0.75, ...} (para --set de tools/)."""
    import json
    ov = {}
    for it in items or []:
        k, v = it.split("=", 1)
        try:
            ov[k] = json.loads(v)
        except json.JSONDecodeError:
            ov[k] = v
    return ov
