#!/usr/bin/env python3
"""Experimentos de rendimiento de kuka_bridge para el articulo.

Los movimientos se envian a traves del bridge (action FollowJointTrajectory), asi que
pasan por todas sus validaciones. En paralelo, una conexion propia a KUKAVARPROXY
registra $AXIS_ACT_MEAS (posicion medida, ver --axis-var) lo mas rapido posible, con
marca de tiempo del PC.

Requisitos: bridge en marcha (bridge.launch.py o moveit.launch.py con allow_motion:=true)
y el programa KRL del protocolo arrancado.

Experimentos:
  latency    lectura/escritura de variables por KVP (NO mueve el robot)
  response   tiempo desde la orden hasta que el robot empieza a moverse (como Arbo 2020)
  sine       senoide en un eje (por defecto A3, A=0.2 rad, w=0.2 rad/s, como Arbo 2020)
  path       trayectorias de prueba: duracion y desviacion respecto a la trayectoria pedida
  repeat     repetibilidad del punto final

Ejemplos:
  python3 tools/benchmark.py latency -n 2000
  python3 tools/benchmark.py response -n 20 --axis 5 --delta 5
  python3 tools/benchmark.py sine --label stream_cptp50
  python3 tools/benchmark.py path --shape zigzag --label stream_cptp50
  python3 tools/benchmark.py repeat -n 10

Todo movimiento es RELATIVO a la posicion actual y se pide confirmacion antes de mover
(salvo -y). --dry-run muestra la trayectoria sin enviarla. Resultados en
~/kuka_benchmarks/<fecha>_<experimento>_<etiqueta>/ (samples.csv, events.csv, summary.json).
Graficas: tools/plot_benchmark.py <carpeta>.

Para probar sin robot (dominio aislado, ver README):
  export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  python3 tools/benchmark.py --robot-ip 127.0.0.1 --robot-port 17000 ...
"""

import argparse
import csv
import datetime
import json
import math
import os
import statistics
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from kuka_bridge.kvp_client import KvpClient, KvpError, parse_axes
from kuka_bridge.trajectory import simplify_path

ACTION = '/joint_trajectory_controller/follow_joint_trajectory'
JOINTS = [f'joint_{i}' for i in range(1, 7)]
MOVE_THRESHOLD = 0.02   # grados: cambio minimo para considerar que el robot se movio


# --- utilidades ---------------------------------------------------------------

def stats(values):
    if not values:
        return {}
    v = sorted(values)

    def pct(p):
        return v[min(len(v) - 1, int(round(p / 100 * (len(v) - 1))))]
    return {'n': len(v), 'mean': statistics.fmean(v), 'median': statistics.median(v),
            'std': statistics.pstdev(v), 'min': v[0], 'p95': pct(95), 'p99': pct(99),
            'max': v[-1]}


def fmt_stats(s, unit='ms', scale=1000.0):
    if not s:
        return 'sin datos'
    return (f"n={s['n']}  media={s['mean'] * scale:.2f}  mediana={s['median'] * scale:.2f}  "
            f"std={s['std'] * scale:.2f}  min={s['min'] * scale:.2f}  p95={s['p95'] * scale:.2f}  "
            f"p99={s['p99'] * scale:.2f}  max={s['max'] * scale:.2f} {unit}")


def dist(a, b):
    """Distancia en espacio articular (grados, maximo por eje)."""
    return max(abs(x - y) for x, y in zip(a, b))


def point_segment_dist(p, a, b):
    seg = [y - x for x, y in zip(a, b)]
    l2 = sum(d * d for d in seg)
    t = 0.0 if l2 == 0 else max(0.0, min(1.0, sum((pi - ai) * di
                                                   for pi, ai, di in zip(p, a, seg)) / l2))
    return dist(p, [ai + t * di for ai, di in zip(a, seg)])


def path_deviation(actual, desired):
    """Desviacion geometrica entre dos caminos en espacio articular (grados).

    actual_to_desired: cuanto se aparta el robot del camino pedido.
    desired_to_actual: cuanto del camino pedido no se recorrio (p. ej. esquinas
    redondeadas por C_PTP). hausdorff = maximo de ambos.
    """
    def to_poly(points, poly):
        if len(poly) == 1:
            return [dist(p, poly[0]) for p in points]
        return [min(point_segment_dist(p, a, b) for a, b in zip(poly, poly[1:]))
                for p in points]
    if len(actual) > 1500:   # submuestrear para acotar el coste O(N*M)
        actual = actual[::len(actual) // 1500 + 1] + [actual[-1]]
    a2d = to_poly(actual, desired)
    d2a = to_poly(desired, actual) if len(actual) > 1 else [dist(d, actual[0]) for d in desired]
    return {'actual_to_desired_max': max(a2d), 'actual_to_desired_mean': statistics.fmean(a2d),
            'desired_to_actual_max': max(d2a), 'hausdorff': max(max(a2d), max(d2a))}


# --- registro de $AXIS_ACT ------------------------------------------------------

class AxisLogger(threading.Thread):
    """Lee la posicion de los ejes en bucle con su propia conexion KVP."""

    def __init__(self, ip, port, var='$AXIS_ACT_MEAS'):
        super().__init__(daemon=True)
        self.client = KvpClient(ip, port)
        self.var = var
        self.samples = []          # (t, [a1..a6], duracion_peticion)
        self.lock = threading.Lock()
        self.running = True
        self.errors = 0

    def run(self):
        while self.running:
            t0 = time.monotonic()
            try:
                axes = parse_axes(self.client.read(self.var))
            except KvpError:
                self.errors += 1
                time.sleep(0.05)
                continue
            t1 = time.monotonic()
            with self.lock:
                self.samples.append((t1, axes, t1 - t0))

    def latest(self):
        with self.lock:
            return self.samples[-1] if self.samples else None

    def since(self, t):
        with self.lock:
            return [s for s in self.samples if s[0] >= t]

    def stop(self):
        self.running = False
        self.join(timeout=2)
        self.client.close()


# --- cliente del bridge -----------------------------------------------------------

class Bridge:
    def __init__(self):
        import rclpy
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionClient
        self.rclpy = rclpy
        self.FJT = FollowJointTrajectory
        rclpy.init()
        self.node = rclpy.create_node('kuka_benchmark')
        self.client = ActionClient(self.node, FollowJointTrajectory, ACTION)
        if not self.client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(f'no esta el action server {ACTION}: lanza el bridge')

    def _wait(self, future, timeout=None):
        self.rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError('tiempo de espera agotado')
        return future.result()

    def execute(self, points_deg, dt=1.0):
        """Envia una trayectoria (grados) y espera. Devuelve (t_envio, t_fin, codigo, texto)."""
        from trajectory_msgs.msg import JointTrajectoryPoint
        goal = self.FJT.Goal()
        goal.trajectory.joint_names = JOINTS
        for k, p in enumerate(points_deg, start=1):
            pt = JointTrajectoryPoint(positions=[math.radians(v) for v in p])
            t = k * dt
            pt.time_from_start.sec = int(t)
            pt.time_from_start.nanosec = int((t - int(t)) * 1e9)
            goal.trajectory.points.append(pt)
        t_send = time.monotonic()
        handle = self._wait(self.client.send_goal_async(goal), 10.0)
        if not handle.accepted:
            return t_send, time.monotonic(), -100, 'goal rechazado (bridge ocupado?)'
        res = self._wait(handle.get_result_async()).result
        return t_send, time.monotonic(), res.error_code, res.error_string

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


# --- experimento base ---------------------------------------------------------------

class Experiment:
    name = ''

    def __init__(self, args):
        self.args = args
        stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
        label = f'_{args.label}' if args.label else ''
        self.outdir = os.path.join(os.path.expanduser(args.out), f'{stamp}_{self.name}{label}')
        self.kvp = KvpClient(args.robot_ip, args.robot_port)
        self.meta = {'experiment': self.name, 'label': args.label, 'date': stamp,
                     'robot': f'{args.robot_ip}:{args.robot_port}', 'args': vars(args)}
        self.events = []

    def read(self, var):
        try:
            return self.kvp.read(var).decode(errors='replace').strip()
        except KvpError:
            return None

    def controller_info(self):
        info = {v: self.read(v) for v in
                ['$MODE_OP', '$PRO_NAME1[]', '$PRO_STATE1', '$OV_PRO', '$ADVANCE',
                 '$APO.CPTP', '$VEL_AXIS[1]', '$ACC_AXIS[1]', 'COM_WR', 'COM_RD']}
        prog = (info.get('$PRO_NAME1[]') or '').strip('"').upper()
        info['protocol'] = {'ROS_STREAM': 'stream', 'ROS_SERVER': 'single'}.get(prog, prog)
        return info

    def current(self):
        # Para PLANIFICAR se usa la posicion comandada: con la medida, el error del servo
        # (centesimas de grado) se acumularia de un experimento al siguiente
        return parse_axes(self.kvp.read('$AXIS_ACT'))

    def save(self, summary, samples=None):
        os.makedirs(self.outdir, exist_ok=True)
        if samples:
            t0 = samples[0][0]
            with open(os.path.join(self.outdir, 'samples.csv'), 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t', 'a1', 'a2', 'a3', 'a4', 'a5', 'a6', 'read_s'])
                for t, axes, dur in samples:
                    w.writerow([f'{t - t0:.6f}'] + [f'{a:.5f}' for a in axes] + [f'{dur:.6f}'])
            self.meta['t0'] = t0
        if self.events:
            t0 = samples[0][0] if samples else self.events[0]['t']
            keys = sorted({k for e in self.events for k in e})
            with open(os.path.join(self.outdir, 'events.csv'), 'w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=keys)
                w.writeheader()
                for e in self.events:
                    w.writerow({k: (f'{v - t0:.6f}' if k.startswith('t') and isinstance(v, float)
                                    else v) for k, v in e.items()})
        with open(os.path.join(self.outdir, 'summary.json'), 'w') as f:
            json.dump({'meta': self.meta, 'summary': summary}, f, indent=2, default=str)
        print(f'\nResultados en {self.outdir}')

    def confirm(self, trajectories):
        """Muestra el alcance del movimiento y pide confirmacion."""
        start = self.current()
        reach = [max(abs(p[i] - start[i]) for traj in trajectories for p in traj)
                 for i in range(6)]
        print('Movimiento maximo respecto a la posicion actual (grados): ' +
              '  '.join(f'A{i + 1} {r:.1f}' for i, r in enumerate(reach)))
        print(f'Trayectorias: {len(trajectories)}, puntos totales: '
              f'{sum(len(t) for t in trajectories)}')
        info = self.meta['controller']
        print(f"Controlador: {info.get('$MODE_OP')}  programa {info.get('$PRO_NAME1[]')}  "
              f"override {info.get('$OV_PRO')} %")
        if self.args.dry_run:
            for k, traj in enumerate(trajectories[:3]):
                wp = simplify_path([start] + traj, 0.5)[1:]
                print(f'  trayectoria {k}: {len(traj)} puntos -> ~{len(wp)} waypoints: ' +
                      ' | '.join(' '.join(f'{v:.1f}' for v in p) for p in wp[:6]))
            print('--dry-run: no se envia nada')
            return False
        if self.args.yes:
            return True
        ans = input('Mover el robot? [s/N] ').strip().lower()
        return ans in ('s', 'si', 'sí', 'y', 'yes')

    def run(self):
        self.meta['controller'] = self.controller_info()
        try:
            return self.body()
        finally:
            self.kvp.close()


class MotionExperiment(Experiment):
    def body(self):
        start = self.current()
        trajectories = self.plan(start)
        if not self.confirm(trajectories):
            return 0
        logger = AxisLogger(self.args.robot_ip, self.args.robot_port, self.args.axis_var)
        bridge = Bridge()
        logger.start()
        time.sleep(0.5)
        try:
            summary = self.execute(bridge, logger, start, trajectories)
        finally:
            logger.stop()
            bridge.close()
        summary['logger_rate_hz'] = (len(logger.samples) /
                                     max(1e-9, logger.samples[-1][0] - logger.samples[0][0])
                                     if len(logger.samples) > 1 else 0)
        summary['logger_errors'] = logger.errors
        self.save(summary, logger.samples)
        return 0 if summary.get('ok', True) else 1

    def run_traj(self, bridge, logger, traj, tag):
        before = logger.latest()
        t_send, t_done, code, text = bridge.execute(traj, self.args.dt)
        samples = logger.since(t_send)
        t_move = next((t for t, a, _ in samples if dist(a, before[1]) > MOVE_THRESHOLD), None)
        final = logger.latest()[1]
        ev = {'tag': tag, 't_send': t_send, 't_move': t_move, 't_done': t_done,
              'code': code, 'text': text, 'final_err_deg': dist(final, traj[-1])}
        self.events.append(ev)
        if code != 0:
            print(f'  {tag}: ERROR del bridge ({code}): {text}')
        return ev, samples


# --- experimentos -------------------------------------------------------------------

class Latency(Experiment):
    name = 'latency'

    def body(self):
        info = self.meta['controller']
        if info.get('COM_WR') != info.get('COM_RD'):
            print('La cola de ros_stream no esta vacia: espera a que termine el movimiento')
            return 1
        n = self.args.n
        reads, writes = [], []
        for _ in range(n):
            t0 = time.monotonic()
            self.kvp.read(self.args.axis_var)
            reads.append(time.monotonic() - t0)
        # Escritura en COM_LAST: sin efecto con la cola vacia; se restaura al final
        original = self.read('COM_LAST') or '0'
        try:
            for i in range(n):
                t0 = time.monotonic()
                self.kvp.write('COM_LAST', original)
                writes.append(time.monotonic() - t0)
        finally:
            self.kvp.write('COM_LAST', original)
        summary = {'read_axis_act_s': stats(reads), 'write_int_s': stats(writes),
                   'read_rate_hz': n / sum(reads)}
        print(f'Lectura {self.args.axis_var}: {fmt_stats(summary["read_axis_act_s"])}')
        print(f'Escritura INT     : {fmt_stats(summary["write_int_s"])}')
        print(f'Frecuencia maxima de lectura: {summary["read_rate_hz"]:.0f} Hz')
        os.makedirs(self.outdir, exist_ok=True)
        with open(os.path.join(self.outdir, 'latency.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['kind', 'i', 'seconds'])
            w.writerows(('read', i, f'{v:.6f}') for i, v in enumerate(reads))
            w.writerows(('write', i, f'{v:.6f}') for i, v in enumerate(writes))
        self.save(summary)
        return 0


class Response(MotionExperiment):
    name = 'response'

    def plan(self, start):
        i = self.args.axis - 1
        trajs = []
        for k in range(self.args.n):
            p = list(start)
            p[i] += self.args.delta if k % 2 == 0 else 0.0
            trajs.append([p])
        return trajs

    def execute(self, bridge, logger, start, trajectories):
        resp, total = [], []
        for k, traj in enumerate(trajectories):
            ev, _ = self.run_traj(bridge, logger, traj, f'move{k}')
            if ev['code'] == 0 and ev['t_move']:
                resp.append(ev['t_move'] - ev['t_send'])
                total.append(ev['t_done'] - ev['t_send'])
                print(f'  {k + 1}/{len(trajectories)}: respuesta '
                      f'{resp[-1] * 1000:.0f} ms, total {total[-1]:.2f} s')
            time.sleep(self.args.pause)
        summary = {'response_s': stats(resp), 'total_s': stats(total),
                   'ok': len(resp) == len(trajectories)}
        print(f'Tiempo de respuesta: {fmt_stats(summary["response_s"])}')
        return summary


class Sine(MotionExperiment):
    name = 'sine'

    def desired(self, start):
        i = self.args.axis - 1
        amp = math.degrees(self.args.amplitude)
        w = self.args.omega
        dur = self.args.periods * 2 * math.pi / w
        pts, times = [], []
        steps = int(dur / self.args.dt)
        for k in range(1, steps + 1):
            t = k * self.args.dt
            p = list(start)
            p[i] += amp * math.sin(w * t)
            pts.append(p)
            times.append(t)
        return pts, times

    def plan(self, start):
        return [self.desired(start)[0]]

    def execute(self, bridge, logger, start, trajectories):
        traj = trajectories[0]
        ev, samples = self.run_traj(bridge, logger, traj, 'sine')
        i = self.args.axis - 1
        actual = [a for _, a, _ in samples]
        amp = math.degrees(self.args.amplitude)
        reached = [a[i] - start[i] for a in actual]
        summary = {
            'ok': ev['code'] == 0,
            'nominal_duration_s': len(traj) * self.args.dt,
            'actual_duration_s': ev['t_done'] - ev['t_send'],
            'response_s': (ev['t_move'] - ev['t_send']) if ev['t_move'] else None,
            'amplitude_cmd_deg': amp,
            'amplitude_reached_pos_deg': max(reached) if reached else None,
            'amplitude_reached_neg_deg': min(reached) if reached else None,
            'path': path_deviation(actual, [start] + traj) if actual else None,
            'waypoints_after_simplify': len(simplify_path([start] + traj, 0.5)) - 1,
        }
        print(f"Duracion: nominal {summary['nominal_duration_s']:.1f} s, "
              f"real {summary['actual_duration_s']:.1f} s")
        print(f"Amplitud pedida {amp:.2f} deg, alcanzada "
              f"+{summary['amplitude_reached_pos_deg']:.2f} / "
              f"{summary['amplitude_reached_neg_deg']:.2f} deg")
        print(f"Desviacion de camino: {summary['path']}")
        return summary


SHAPES = {
    # forma -> lista de esquinas (deltas en grados respecto al inicio, escalados por --size)
    'square': [[1, 0, 0, 0, 0, 0], [1, 1, 0, 0, 0, 0], [0, 1, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]],
    'zigzag': [[(0.5 if k % 2 == 0 else -0.5), 0, 0, 0, 0, 0] for k in range(8)] + [[0] * 6],
    'diag':   [[1, -0.6, 0.8, 0.5, 0.7, 1], [0, 0, 0, 0, 0, 0]],
}


class Path(MotionExperiment):
    name = 'path'

    def plan(self, start):
        corners = [start] + [[s + c * self.args.size for s, c in zip(start, d)]
                             for d in SHAPES[self.args.shape]]
        # densificar como haria MoveIt: puntos cada --step grados
        traj = []
        for a, b in zip(corners, corners[1:]):
            n = max(1, int(math.ceil(dist(a, b) / self.args.step)))
            traj += [[x + (y - x) * k / n for x, y in zip(a, b)] for k in range(1, n + 1)]
        self.corners = corners
        return [traj] * self.args.n

    def execute(self, bridge, logger, start, trajectories):
        durations, devs = [], []
        for k, traj in enumerate(trajectories):
            ev, samples = self.run_traj(bridge, logger, traj, f'{self.args.shape}{k}')
            actual = [a for _, a, _ in samples]
            if ev['code'] == 0 and actual:
                durations.append(ev['t_done'] - ev['t_send'])
                devs.append(path_deviation(actual, self.corners))
                print(f"  {k + 1}/{len(trajectories)}: {durations[-1]:.2f} s, "
                      f"hausdorff {devs[-1]['hausdorff']:.3f} deg, "
                      f"esquinas recortadas {devs[-1]['desired_to_actual_max']:.3f} deg")
            time.sleep(self.args.pause)
        summary = {
            'ok': len(durations) == len(trajectories),
            'shape': self.args.shape, 'size_deg': self.args.size,
            'points_sent': len(trajectories[0]),
            'waypoints_after_simplify': len(simplify_path([start] + trajectories[0], 0.5)) - 1,
            'duration_s': stats(durations),
            'hausdorff_deg': stats([d['hausdorff'] for d in devs]),
            'corner_cut_deg': stats([d['desired_to_actual_max'] for d in devs]),
            'deviation_mean_deg': stats([d['actual_to_desired_mean'] for d in devs]),
        }
        print(f"Duracion: {fmt_stats(summary['duration_s'], 's', 1)}")
        return summary


class Repeat(MotionExperiment):
    name = 'repeat'

    def plan(self, start):
        b = [s + d for s, d in zip(start, [self.args.size, -self.args.size, self.args.size,
                                           0, self.args.size, 0])]
        trajs = []
        for _ in range(self.args.n):
            trajs.append([b])
            trajs.append([list(start)])
        self.target = b
        return trajs

    def execute(self, bridge, logger, start, trajectories):
        errors, per_axis = [], []
        for k, traj in enumerate(trajectories):
            ev, _ = self.run_traj(bridge, logger, traj, f'leg{k}')
            if k % 2 == 0 and ev['code'] == 0:
                time.sleep(self.args.pause)
                final = logger.latest()[1]
                errors.append(dist(final, self.target))
                per_axis.append([f - t for f, t in zip(final, self.target)])
                print(f'  {k // 2 + 1}/{self.args.n}: error final {errors[-1]:.4f} deg')
        summary = {'ok': len(errors) == self.args.n, 'target_deg': self.target,
                   'final_error_deg': stats(errors),
                   'per_axis_std_deg': [statistics.pstdev(c) for c in zip(*per_axis)]
                   if len(per_axis) > 1 else None}
        print(f"Error final: {fmt_stats(summary['final_error_deg'], 'deg', 1)}")
        return summary


def main():
    def common(parser, suppress):
        d = (lambda v: argparse.SUPPRESS) if suppress else (lambda v: v)
        parser.add_argument('--robot-ip', default=d('172.31.1.147'))
        parser.add_argument('--robot-port', type=int, default=d(7000))
        parser.add_argument('--out', default=d('~/kuka_benchmarks'), help='carpeta de resultados')
        parser.add_argument('--label', default=d(''), help='etiqueta, p. ej. stream_cptp50_ov30')
        parser.add_argument('-y', '--yes', action='store_true', default=d(False),
                            help='no pedir confirmacion')
        parser.add_argument('--dry-run', action='store_true', default=d(False),
                            help='mostrar sin mover')
        parser.add_argument('--axis-var', default=d('$AXIS_ACT_MEAS'),
                            help='variable registrada: $AXIS_ACT_MEAS (encoders) o $AXIS_ACT '
                                 '(posicion comandada)')
        parser.add_argument('--dt', type=float, default=d(0.1),
                            help='paso de tiempo entre puntos (s)')

    p = argparse.ArgumentParser(description=__doc__.split('\n')[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter,
                                epilog=__doc__[__doc__.index('Experimentos:'):])
    common(p, suppress=False)
    sub = p.add_subparsers(dest='exp', required=True)
    _add = sub.add_parser

    def add_parser(name, **kw):
        sp = _add(name, **kw)
        common(sp, suppress=True)   # opciones globales tambien despues del experimento
        return sp
    sub.add_parser = add_parser

    s = sub.add_parser('latency', help='latencia de lectura/escritura KVP (no mueve)')
    s.add_argument('-n', type=int, default=1000)

    s = sub.add_parser('response', help='tiempo de respuesta')
    s.add_argument('-n', type=int, default=20, help='movimientos (ida y vuelta)')
    s.add_argument('--axis', type=int, default=5, choices=range(1, 7))
    s.add_argument('--delta', type=float, default=5.0, help='grados (<= max_step_deg)')
    s.add_argument('--pause', type=float, default=3.0, help='espera entre movimientos (s)')

    s = sub.add_parser('sine', help='senoide en un eje')
    s.add_argument('--axis', type=int, default=3, choices=range(1, 7))
    s.add_argument('--amplitude', type=float, default=0.2, help='rad (Arbo 2020: 0.2)')
    s.add_argument('--omega', type=float, default=0.2, help='rad/s (Arbo 2020: 0.2)')
    s.add_argument('--periods', type=float, default=1.0)

    s = sub.add_parser('path', help='trayectorias de prueba')
    s.add_argument('--shape', choices=sorted(SHAPES), default='square')
    s.add_argument('--size', type=float, default=5.0, help='tamano en grados')
    s.add_argument('--step', type=float, default=0.5, help='separacion entre puntos (grados)')
    s.add_argument('-n', type=int, default=5, help='repeticiones')
    s.add_argument('--pause', type=float, default=2.0)

    s = sub.add_parser('repeat', help='repetibilidad del punto final')
    s.add_argument('-n', type=int, default=10)
    s.add_argument('--size', type=float, default=5.0, help='grados del punto B')
    s.add_argument('--pause', type=float, default=1.0, help='espera antes de medir (s)')

    args = p.parse_args()
    cls = {'latency': Latency, 'response': Response, 'sine': Sine,
           'path': Path, 'repeat': Repeat}[args.exp]
    try:
        return cls(args).run()
    except (KvpError, RuntimeError) as e:
        print(f'benchmark: {e}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print('\nInterrumpido. Si el robot se mueve, termina los puntos ya enviados: '
              'usa Stop / pulsador si hace falta.', file=sys.stderr)
        return 130


if __name__ == '__main__':
    sys.exit(main())
