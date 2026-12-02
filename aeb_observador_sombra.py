#!/usr/bin/env python3
"""Observador ROS 2 de SOLO LECTURA. No publica, no usa CAN, no controla el freno.
Ejecutar exclusivamente en banco aislado. Los resultados virtuales no son comandos.
"""
import argparse
import csv
import json
import math
import time
from pathlib import Path


def finite(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


class Reference:
    """Comparacion diagnostica, no controlador. Una sola emergencia por ejecucion."""
    def __init__(self, static_speed, stop_speed):
        self.static_speed = static_speed
        self.stop_speed = stop_speed
        self.mode = 'ESPERA'
        self.initial_shadow = None
        self.still = 0
        self.last_seq = None

    def step(self, d, speed, seq, speed_ok, authority, override):
        # El debug no expone target_valid: dist/cierre son solo un proxy.
        proxy = finite(d.get('dist')) and finite(d.get('closing')) and not d.get('fault')
        static_proxy = proxy and finite(speed) and abs(speed - d['closing']) < self.static_speed
        shadow = d.get('accel_shadow')
        if self.mode in ('DETENCION_VIRTUAL', 'SUPERVISOR_REQUERIDO'):
            return self.mode, None, proxy, static_proxy
        if not speed_ok or authority is not True or override is True or d.get('fault') == 'ego':
            if self.mode == 'EMERGENCIA_VIRTUAL':
                self.mode = 'SUPERVISOR_REQUERIDO'
            return self.mode if self.mode != 'ESPERA' else 'DATOS_INSUFICIENTES', None, proxy, static_proxy
        if self.mode == 'ESPERA':
            if d.get('state') == 'FRENANDO' and static_proxy and finite(shadow) and shadow < 0:
                self.mode = 'EMERGENCIA_VIRTUAL'
                self.initial_shadow = shadow
            else:
                return self.mode, None, proxy, static_proxy
        if seq != self.last_seq:
            self.still = self.still + 1 if 0 <= speed < self.stop_speed else 0
            self.last_seq = seq
        if self.still >= 3:
            self.mode = 'DETENCION_VIRTUAL'
            return self.mode, None, proxy, static_proxy
        return self.mode, self.initial_shadow, proxy, static_proxy


def selftest():
    r = Reference(.5, .3)
    valid = dict(state='FRENANDO', dist=4., closing=4., fault='', accel_shadow=-3.)
    lost = dict(state='INACTIVO', dist=None, closing=None, fault='lider', accel_shadow=0.)
    assert r.step(valid, 4., 1, True, True, False)[:2] == ('EMERGENCIA_VIRTUAL', -3.)
    assert r.step(lost, 3., 2, True, True, False)[:2] == ('EMERGENCIA_VIRTUAL', -3.)
    for seq in [3, 3, 4]:
        assert r.step(lost, .1, seq, True, True, False)[0] == 'EMERGENCIA_VIRTUAL'
    assert r.step(lost, .1, 5, True, True, False)[0] == 'DETENCION_VIRTUAL'
    for speed_ok, auth, override in [(False, True, False), (True, False, False), (True, True, True), (True, None, False)]:
        r = Reference(.5, .3)
        r.step(valid, 4., 1, True, True, False)
        assert r.step(lost, 3., 2, speed_ok, auth, override)[:2] == ('SUPERVISOR_REQUERIDO', None)
    print('PASS: continuidad virtual, muestras de velocidad distintas y bloqueo diagnostico')


def live(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String, Float64, Bool
    try:
        from av_msgs.msg import CommandLimits
    except ImportError:
        CommandLimits = None

    fields = ['receipt_monotonic_s', 't_debug', 'state_original', 'fault', 'btn', 'ttc', 'dist', 'closing',
              'accel_shadow_original', 'accel_cmd_original', 'enable_output_original', 'speed_mps_independent',
              'speed_age_s', 'authority_fresh', 'authority', 'override_seen', 'override', 'target_proxy',
              'static_proxy', 'reference_state', 'reference_hypothetical_mps2', 'debug_json']

    class Observer(Node):
        def __init__(self):
            super().__init__('aeb_observador_solo_lectura')
            self.r = Reference(args.static_speed, args.stop_speed)
            self.speed = None
            self.speed_stamp = None
            self.seq = 0
            self.authority = None
            self.limits_stamp = None
            self.override = None
            self.last_mode = None
            self.file = open(args.csv, 'x', newline='', encoding='utf-8')
            self.writer = csv.DictWriter(self.file, fieldnames=fields)
            self.writer.writeheader()
            self.create_subscription(String, '/aeb/debug', self.debug, qos_profile_sensor_data)
            self.create_subscription(Float64, '/spdg/vehicle_speed', self.on_speed, qos_profile_sensor_data)
            self.create_subscription(Bool, '/aeb/override', self.on_override, qos_profile_sensor_data)
            if CommandLimits is not None:
                self.create_subscription(CommandLimits, '/supervisor/limits', self.on_limits, qos_profile_sensor_data)
            else:
                self.get_logger().warning('Sin av_msgs: autoridad desconocida; solo registro, sin referencia activa.')
            self.get_logger().info('SOLO LECTURA. No publica comandos. CSV: ' + str(args.csv))

        def on_speed(self, msg):
            self.speed = msg.data / 3.6
            self.speed_stamp = time.monotonic()
            self.seq += 1

        def on_override(self, msg):
            self.override = bool(msg.data)

        def on_limits(self, msg):
            self.authority = bool(msg.longitudinal_authority)
            self.limits_stamp = time.monotonic()

        def debug(self, msg):
            try:
                d = json.loads(msg.data)
                if not isinstance(d, dict):
                    return
            except (ValueError, TypeError):
                return
            now = time.monotonic()
            age = None if self.speed_stamp is None else now - self.speed_stamp
            speed_ok = age is not None and age <= args.speed_timeout and finite(self.speed) and self.speed >= 0
            fresh = self.limits_stamp is not None and now - self.limits_stamp <= args.limits_timeout
            auth = self.authority if fresh else None
            mode, hypothetical, proxy, static = self.r.step(d, self.speed, self.seq, speed_ok, auth, self.override)
            self.writer.writerow(dict(receipt_monotonic_s=now, t_debug=d.get('t'), state_original=d.get('state'),
                fault=d.get('fault'), btn=d.get('btn'), ttc=d.get('ttc'), dist=d.get('dist'), closing=d.get('closing'),
                accel_shadow_original=d.get('accel_shadow'), accel_cmd_original=d.get('accel_cmd'),
                enable_output_original=d.get('enable_output'), speed_mps_independent=self.speed, speed_age_s=age,
                authority_fresh=fresh, authority=auth, override_seen=self.override is not None, override=self.override,
                target_proxy=proxy, static_proxy=static, reference_state=mode,
                reference_hypothetical_mps2=hypothetical, debug_json=msg.data))
            self.file.flush()
            if mode != self.last_mode:
                self.get_logger().info(f'Original={d.get("state")} | referencia={mode} | hipotetico={hypothetical}')
                self.last_mode = mode

    rclpy.init()
    node = None
    try:
        node = Observer()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.file.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--self-test', action='store_true')
    p.add_argument('--csv', type=Path, default=Path('aeb_observacion_' + time.strftime('%Y%m%d_%H%M%S') + '.csv'))
    p.add_argument('--static-speed', type=float, default=.5, help='umbral diagnostico hipotetico, m/s')
    p.add_argument('--stop-speed', type=float, default=.3, help='umbral diagnostico hipotetico, m/s')
    p.add_argument('--speed-timeout', type=float, default=.35, help='ventana diagnostica, s')
    p.add_argument('--limits-timeout', type=float, default=.5, help='ventana diagnostica, s')
    args = p.parse_args()
    if args.self_test:
        selftest()
    else:
        live(args)
