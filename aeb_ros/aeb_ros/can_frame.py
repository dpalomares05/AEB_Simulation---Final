"""Trama CAN del AEB hacia la Speedgoat (sin ROS, se prueba sola).

ID 0xD2 (11 bits), 4 bytes, Intel (little-endian), 50 Hz:

    bytes 0-1  AEB_DecelReq   int16, 0.001 m/s² por bit, NEGATIVA al frenar (misma convención que /aeb/accel_cmd)
    byte 2     AEB_BrakeReq   bit 0: 1 = el AEB pide frenar (bits 1-7 en 0)
    byte 3     AEB_Counter    uint8, +1 por trama, vuelve a 0 después de 255

Ejemplo: frenar a -2.5 m/s² con el contador en 7 -> 3C F6 01 07.
"""
import math
import struct

CAN_ID = 0xD2
DLC = 4
ESCALA = 0.001                       # [m/s² por bit]
ESTADOS_FRENO = ("FRENANDO", "DETENIDO")


def encode(decel_req, brake_req, counter):
    """(m/s² con signo, bool, int) -> 8 bytes (los 4 últimos en 0)."""
    raw = int(round(decel_req / ESCALA))
    raw = max(-32768, min(32767, raw))
    return struct.pack("<hBB", raw, 1 if brake_req else 0, counter & 0xFF) + bytes(4)


def decode(data):
    """8 (o 4) bytes -> (decel_req [m/s²], brake_req, counter). Para pruebas y diagnóstico."""
    raw, flags, counter = struct.unpack_from("<hBB", bytes(data))
    return raw * ESCALA, bool(flags & 1), counter


class AebCan:
    """Decide qué va en la trama a partir de lo que publica aeb_node.

    - BrakeReq = 1 solo si el AEB está en FRENANDO o DETENIDO, pide desaceleración (/aeb/accel_cmd < 0), sus datos
      son recientes y el conductor no lo canceló. Si BrakeReq = 0, DecelReq = 0.
    - Freno del conductor (/spdg/driver_braking = 1), solo con cancelar_con_freno=True: manda 0 de inmediato y no
      vuelve a pedir hasta que el AEB sale de FRENANDO/DETENIDO. Apagado por defecto: en el vehículo esa señal también
      se activa con el frenado del propio AEB.
    - Si /aeb/accel_cmd o /aeb/state llevan más de `timeout` s sin llegar (aeb_node caído): 0. El contador sigue.
    - Modo de prueba: con `fijo = (decel, brake)` manda siempre ese valor e ignora al AEB (para probar la Speedgoat).
    """

    def __init__(self, timeout=0.2, cancelar_con_freno=False):
        self.timeout = timeout
        self.cancelar_con_freno = cancelar_con_freno
        self.accel = self.state = None
        self.t_accel = self.t_state = -math.inf
        self.conductor_frena = False
        self.cancelado = False
        self.counter = 0
        self.fijo = None              # (decel_req, brake_req): modo de prueba, manda siempre esto

    def on_accel_cmd(self, t, a):
        self.accel, self.t_accel = float(a), t

    def on_state(self, t, s):
        self.state, self.t_state = str(s), t
        if self.state not in ESTADOS_FRENO:
            self.cancelado = False

    def on_driver_braking(self, t, flag):
        self.conductor_frena = bool(flag > 0.5)

    def tick(self, t):
        """-> (bytes de la trama, decel_req, brake_req, motivo). Avanza el contador."""
        if self.fijo is not None:
            decel, brake = self.fijo
            data = encode(decel, brake, self.counter)
            self.counter = (self.counter + 1) & 0xFF
            return data, decel, brake, "PRUEBA: valor fijo, el AEB no se usa"
        if self.cancelar_con_freno and self.conductor_frena and self.state in ESTADOS_FRENO:
            self.cancelado = True
        fresco = t - self.t_accel <= self.timeout and t - self.t_state <= self.timeout
        if not fresco:
            motivo = "sin datos de aeb_node"
        elif self.cancelado:
            motivo = "cancelado por el conductor"
        elif self.state in ESTADOS_FRENO and self.accel is not None and self.accel < 0.0:
            motivo = ""
        else:
            motivo = "no frena"
        brake = motivo == ""
        decel = min(self.accel, 0.0) if brake else 0.0
        data = encode(decel, brake, self.counter)
        self.counter = (self.counter + 1) & 0xFF
        return data, decel, brake, motivo
