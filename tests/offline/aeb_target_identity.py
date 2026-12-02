"""Politica de evidencia de identidad para validacion OFFLINE del AEB.
No calcula ni publica comandos de freno, no importa ROS/CAN, no autoriza
actuacion. Las claves incluyen una generacion del tracker: no se presume
que un identificador reutilizado tras un reinicio sea el mismo objeto.
La desaparicion del peligro requiere evidencia independiente; esta clase
no implementa ni presume una politica de liberacion fisica.
"""
from dataclasses import dataclass
from enum import Enum
import math
import unittest


class Evidence(str, Enum):
    NO_EVENT = 'SIN_EMERGENCIA'
    ORIGINAL = 'OBJETIVO_ORIGINAL'
    LOST = 'OBJETIVO_PERDIDO'
    DIFFERENT = 'OBJETIVO_DIFERENTE'
    UNKNOWN = 'IDENTIDAD_DESCONOCIDA'
    STALE = 'PERCEPCION_NO_VIGENTE'
    OUT_OF_ORDER = 'MEDICION_FUERA_DE_ORDEN'
    STOPPED = 'PARADA_OBSERVADA'
    SUPERVISION = 'REQUIERE_SUPERVISION'


@dataclass(frozen=True)
class TrackKey:
    generation: str
    track_id: str

    def __post_init__(self):
        if not isinstance(self.generation, str) or not self.generation.strip():
            raise ValueError('Generacion del tracker desconocida')
        if not isinstance(self.track_id, str) or not self.track_id.strip():
            raise ValueError('ID desconocido')


class EmergencyIdentity:
    """Memoria de identidad, separada de cualquier demanda de frenado.

    begin/observe reciben eventos sinteticos o datos de replay offline.
    reset_for_new_trial solo se usa entre ensayos, NO equivale a liberar freno.
    """
    def __init__(self):
        self.reset_for_new_trial()

    def reset_for_new_trial(self):
        self.active = False
        self.original = None
        self.last_stamp = None
        self.stopped = False

    def begin(self, stamp, original=None):
        if self.active:
            raise RuntimeError('La identidad de una emergencia activa no se reemplaza')
        self._validate(stamp, original)
        self.active = True
        self.original = original
        self.last_stamp = stamp

    @staticmethod
    def _validate(stamp, key):
        if not math.isfinite(stamp):
            raise ValueError('Marca temporal invalida')
        if key is not None and not isinstance(key, TrackKey):
            raise TypeError('Se requiere TrackKey o None')

    def observe(self, stamp, *, fresh, present, confirmed=False, key=None,
                stopped=False, supervision_ok=False):
        self._validate(stamp, key)
        if not self.active:
            return Evidence.NO_EVENT
        if not supervision_ok:
            return Evidence.SUPERVISION
        if stamp <= self.last_stamp:
            return Evidence.OUT_OF_ORDER
        self.last_stamp = stamp
        if stopped:
            self.stopped = True
        if self.stopped:
            return Evidence.STOPPED
        if not fresh:
            return Evidence.STALE
        if not present:
            return Evidence.LOST
        if not confirmed or key is None or self.original is None:
            return Evidence.UNKNOWN
        if key == self.original:
            return Evidence.ORIGINAL
        if key.generation != self.original.generation:
            return Evidence.UNKNOWN
        return Evidence.DIFFERENT


class IdentityTests(unittest.TestCase):
    def setUp(self):
        self.a = TrackKey('session-1', 'A')
        self.b = TrackKey('session-1', 'B')
        self.m = EmergencyIdentity()
        self.m.begin(0.0, self.a)

    def obs(self, stamp=1.0, **kw):
        args = dict(fresh=True, present=True, confirmed=True,
                    key=self.a, supervision_ok=True)
        args.update(kw)
        return self.m.observe(stamp, **args)

    def test_lost(self):
        self.assertEqual(self.obs(present=False, key=None), Evidence.LOST)
        self.assertEqual(self.m.original, self.a)

    def test_reacquired(self):
        self.obs(present=False, key=None)
        self.assertEqual(self.obs(2), Evidence.ORIGINAL)

    def test_different(self):
        self.assertEqual(self.obs(key=self.b), Evidence.DIFFERENT)
        self.assertEqual(self.m.original, self.a)
        self.assertEqual(self.obs(2, present=False, key=None), Evidence.LOST)
        self.assertEqual(self.m.original, self.a)

    def test_unknown(self):
        self.assertEqual(self.obs(key=None), Evidence.UNKNOWN)

    def test_unconfirmed(self):
        self.assertEqual(self.obs(confirmed=False), Evidence.UNKNOWN)

    def test_tracker_restart(self):
        self.assertEqual(self.obs(key=TrackKey('session-2', 'A')), Evidence.UNKNOWN)

    def test_unknown_original(self):
        self.m.reset_for_new_trial()
        self.m.begin(0, None)
        self.assertEqual(self.obs(), Evidence.UNKNOWN)

    def test_stale(self):
        self.assertEqual(self.obs(fresh=False), Evidence.STALE)

    def test_out_of_order(self):
        self.obs(2)
        self.assertEqual(self.obs(1), Evidence.OUT_OF_ORDER)

    def test_supervision(self):
        self.assertEqual(self.obs(supervision_ok=False), Evidence.SUPERVISION)
        self.assertEqual(self.m.original, self.a)

    def test_stopped_not_rearmed(self):
        self.assertEqual(self.obs(stopped=True), Evidence.STOPPED)
        self.assertEqual(self.obs(2, stopped=False), Evidence.STOPPED)

    def test_no_overwrite(self):
        with self.assertRaises(RuntimeError):
            self.m.begin(1, self.b)

    def test_reset_between_trials(self):
        self.m.reset_for_new_trial()
        self.assertEqual(self.obs(), Evidence.NO_EVENT)
        self.assertIsNone(self.m.original)


if __name__ == '__main__':
    unittest.main(verbosity=2)
