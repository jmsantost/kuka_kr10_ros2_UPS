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
  moveit     ciclo pick & place planificado por MoveIt (con la escena de colision):
             duracion, puntos -> waypoints y desviacion del TCP respecto al plan

Ejemplos:
  python3 tools/benchmark.py latency -n 2000
  python3 tools/benchmark.py response -n 20 --axis 5 --delta 5
  python3 tools/benchmark.py sine --label stream_cptp50
  python3 tools/benchmark.py path --shape zigzag --label stream_cptp50
  python3 tools/benchmark.py repeat -n 10
  python3 tools/benchmark.py moveit -n 5 --label stream_ov30
  python3 tools/benchmark.py moveit --plans ~/kuka_benchmarks/<carpeta>/plans.json --label single_ov30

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

    def __init__(self, ip, port, var='$AXIS_ACT_MEAS', hz=0.0):
        super().__init__(daemon=True)
        self.client = KvpClient(ip, port)
        self.var = var
        self.period = 1.0 / hz if hz > 0 else 0.0   # 0 = lo mas rapido posible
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
            if self.period:
                time.sleep(max(0.0, self.period - (time.monotonic() - t0)))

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
        from std_msgs.msg import String
        self.timings = {}       # goal_id -> marcas de tiempo del bridge (/kuka_bridge/timing)
        self.last_timing = None
        self.node.create_subscription(
            String, '/kuka_bridge/timing',
            lambda m: self.timings.__setitem__(json.loads(m.data)['goal_id'],
                                               json.loads(m.data)), 10)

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
        t_done = time.monotonic()
        # Marcas de tiempo del bridge (las publica al terminar el goal; bridges antiguos no)
        gid = bytes(handle.goal_id.uuid).hex()
        end = time.monotonic() + 1.0
        while gid not in self.timings and time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        self.last_timing = self.timings.pop(gid, None)
        return t_send, t_done, res.error_code, res.error_string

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
        logger = AxisLogger(self.args.robot_ip, self.args.robot_port, self.args.axis_var,
                            self.args.log_hz)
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
        bt = bridge.last_timing
        if bt:
            for k in ('t_goal', 't_execute', 't_validated', 't_checked', 't_command'):
                if k in bt:
                    ev['b' + k] = bt[k]
            ev['kvp_ops_before_command'] = bt.get('kvp_ops_before_command')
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
        # Desglose con las marcas del bridge (mismo reloj monotonic del PC)
        phases = [('ros_goal', 't_send', 'bt_goal'),          # cliente -> bridge (acepta)
                  ('ros_accept_execute', 'bt_goal', 'bt_execute'),
                  ('validation', 'bt_execute', 'bt_validated'),  # lee $AXIS_ACT, valida, RDP
                  ('controller_check', 'bt_validated', 'bt_checked'),  # modo, programa, estado
                  ('protocol_writes', 'bt_checked', 'bt_command'),     # cola / COM_ACTION
                  ('robot_start', 'bt_command', 't_move')]       # KRL + arranque + umbral
        evs = [e for e in self.events if e.get('code') == 0 and e.get('t_move')
               and all(k in e for _, a, b in phases for k in (a, b))]
        if evs:
            summary['breakdown_s'] = {n: stats([e[b] - e[a] for e in evs]) for n, a, b in phases}
            summary['kvp_ops_before_command'] = stats(
                [e['kvp_ops_before_command'] for e in evs])
            print('Desglose (mediana, ms):  ' + '  '.join(
                f"{n} {summary['breakdown_s'][n]['median'] * 1000:.1f}" for n, _, _ in phases))
            print(f"Operaciones KVP antes de la orden: "
                  f"{summary['kvp_ops_before_command']['median']:.0f}")
        else:
            print('Sin marcas de tiempo del bridge (bridge sin instrumentar?)')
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


# Obstaculo VIRTUAL (solo en la escena de MoveIt, no existe en la celda): columna sobre
# el centro de la mesa, entre pick y place, para que MoveIt tenga que rodearla y la
# trayectoria no sea una recta en espacio articular. Tablero en z = 0.22.
OBSTACLE = {'name': 'obstaculo_virtual', 'size': (0.30, 0.16, 0.60),
            'position': (0.62, 0.0, 0.22 + 0.30)}

# Ciclo tipo pick & place sobre la mesa (grados). Herramienta hacia abajo, tool0 a
# z = 0.60 m (38 cm sobre el tablero): margen para el gripper, que no esta modelado.
# Comprobadas sin colision con config/scene.yaml (/check_state_validity).
POSES = {
    'home':  [0.0, -90.0, 90.0, 0.0, 0.0, 0.0],
    'pick':  [25.0, -70.0, 100.0, 0.0, 60.0, 0.0],    # tool0 (0.61, -0.29, 0.60)
    'place': [-25.0, -70.0, 100.0, 0.0, 60.0, 0.0],   # tool0 (0.61, +0.29, 0.60)
}


class MoveItTools:
    """Planificacion (move_action, plan_only) y cinematica directa (/compute_fk)."""

    def __init__(self, node):
        from moveit_msgs.action import MoveGroup
        from moveit_msgs.srv import GetPositionFK
        from rclpy.action import ActionClient
        self.node = node
        self.MoveGroup = MoveGroup
        self.vel_scaling = 0.1
        self.plan_client = ActionClient(node, MoveGroup, 'move_action')
        self.fk_client = node.create_client(GetPositionFK, '/compute_fk')
        if not self.plan_client.wait_for_server(timeout_sec=10.0) or \
                not self.fk_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('move_group no responde: lanza moveit.launch.py (no bridge.launch.py)')

    def _wait(self, future, timeout):
        import rclpy
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError('tiempo de espera agotado (MoveIt)')
        return future.result()

    @staticmethod
    def _state(deg):
        from moveit_msgs.msg import RobotState
        from sensor_msgs.msg import JointState
        return RobotState(joint_state=JointState(
            name=JOINTS, position=[math.radians(v) for v in deg]))

    def plan(self, start, goal, attempts=5, time_s=5.0):
        """Plan de MoveIt (OMPL, con la escena de colision) de start a goal, en grados."""
        from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
        g = self.MoveGroup.Goal()
        r = g.request
        r.group_name = 'manipulator'
        r.num_planning_attempts = attempts
        r.allowed_planning_time = time_s
        # Escalado por defecto del panel MotionPlanning de RViz: la densidad de puntos
        # es la de un uso normal (el robot ignora los tiempos: velocidad = VEL_PTP x override)
        r.max_velocity_scaling_factor = self.vel_scaling
        r.max_acceleration_scaling_factor = self.vel_scaling
        r.start_state = self._state(start)
        tol = math.radians(0.01)
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=math.radians(v), tolerance_above=tol,
                            tolerance_below=tol, weight=1.0) for n, v in zip(JOINTS, goal)])]
        g.planning_options.plan_only = True
        handle = self._wait(self.plan_client.send_goal_async(g), 10.0)
        if not handle.accepted:
            raise RuntimeError('move_group rechazo la peticion de plan')
        res = self._wait(handle.get_result_async(), 30.0).result
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'MoveIt no pudo planificar (codigo {res.error_code.val})')
        jt = res.planned_trajectory.joint_trajectory
        idx = [list(jt.joint_names).index(n) for n in JOINTS]
        pts = [[math.degrees(p.positions[i]) for i in idx] for p in jt.points]
        last = jt.points[-1].time_from_start
        return {'points': pts, 'moveit_duration_s': last.sec + last.nanosec * 1e-9,
                'planning_time_s': res.planning_time}

    def set_box(self, name, size, position, add=True):
        """Anade (o quita) una caja de colision en base_link via /apply_planning_scene."""
        from geometry_msgs.msg import Pose
        from moveit_msgs.msg import CollisionObject, PlanningScene
        from moveit_msgs.srv import ApplyPlanningScene
        from shape_msgs.msg import SolidPrimitive
        cli = self.node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        if not cli.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('no esta /apply_planning_scene')
        co = CollisionObject(id=name)
        co.header.frame_id = 'base_link'
        if add:
            co.operation = CollisionObject.ADD
            co.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = position
            pose.orientation.w = 1.0
            co.primitive_poses = [pose]
        else:
            co.operation = CollisionObject.REMOVE
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [co]
        res = self._wait(cli.call_async(ApplyPlanningScene.Request(scene=scene)), 10.0)
        if not res.success:
            raise RuntimeError(f'no se pudo {"anadir" if add else "quitar"} {name}')

    def display(self, plans):
        """Publica los planes en display_planned_path para verlos animados en RViz."""
        from moveit_msgs.msg import DisplayTrajectory, RobotTrajectory
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        pub = self.node.create_publisher(
            DisplayTrajectory, 'display_planned_path',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        msg = DisplayTrajectory(trajectory_start=self._state(plans[0]['points'][0]))
        t = 0.0
        for pl in plans:
            jt = JointTrajectory(joint_names=JOINTS)
            n = len(pl['points'])
            for k, p in enumerate(pl['points']):
                pt = JointTrajectoryPoint(positions=[math.radians(v) for v in p])
                tk = t + pl['moveit_duration_s'] * k / max(1, n - 1)
                pt.time_from_start.sec = int(tk)
                pt.time_from_start.nanosec = int((tk - int(tk)) * 1e9)
                jt.points.append(pt)
            t += pl['moveit_duration_s']
            msg.trajectory.append(RobotTrajectory(joint_trajectory=jt))
        pub.publish(msg)
        time.sleep(0.5)

    def tcp(self, deg_list):
        """Posicion de tool0 (m, frame base_link) para cada configuracion."""
        from moveit_msgs.srv import GetPositionFK
        out = []
        for deg in deg_list:
            req = GetPositionFK.Request()
            req.header.frame_id = 'base_link'
            req.fk_link_names = ['tool0']
            req.robot_state = self._state(deg)
            p = self._wait(self.fk_client.call_async(req), 5.0).pose_stamped[0].pose.position
            out.append((p.x, p.y, p.z))
        return out


def cartesian_deviation(actual, planned):
    """Distancia (m) de cada punto real al camino planificado (polilinea en 3D)."""
    def seg_dist(p, a, b):
        ab = [y - x for x, y in zip(a, b)]
        l2 = sum(d * d for d in ab)
        t = 0.0 if l2 == 0 else max(0.0, min(1.0, sum((pi - ai) * di
                                                       for pi, ai, di in zip(p, a, ab)) / l2))
        return math.dist(p, [ai + t * di for ai, di in zip(a, ab)])
    if len(planned) == 1:
        return [math.dist(p, planned[0]) for p in actual]
    return [min(seg_dist(p, a, b) for a, b in zip(planned, planned[1:])) for p in actual]


class MoveItCycle(MotionExperiment):
    """Ciclo de trayectorias planificadas por MoveIt y ejecutadas a traves del bridge.

    Los planes se calculan una vez y se guardan (plans.json); con --plans se reutilizan,
    para comparar protocolos/override con EXACTAMENTE las mismas trayectorias.
    """
    name = 'moveit'

    def body(self):
        seq = self.args.cycle.split(',')
        for s in seq:
            if s not in POSES:
                raise RuntimeError(f'pose desconocida "{s}" (hay: {sorted(POSES)})')
        start = self.current()
        if dist(start, POSES[seq[0]]) > 0.5:
            raise RuntimeError(f'el robot no esta en "{seq[0]}" (error {dist(start, POSES[seq[0]]):.2f}'
                               f' deg): llevalo con  ros2 run kuka_bridge go_home')
        bridge = Bridge()
        try:
            mi = MoveItTools(bridge.node)
            obstacle = not self.args.no_obstacle
            self.meta['virtual_obstacle'] = OBSTACLE if obstacle else None
            if obstacle:
                mi.set_box(OBSTACLE['name'], OBSTACLE['size'], OBSTACLE['position'])
                print(f"Obstaculo virtual en la escena de MoveIt: {OBSTACLE}")
            if self.args.plans:
                with open(os.path.expanduser(self.args.plans)) as f:
                    plans = json.load(f)
                print(f'Planes reutilizados de {self.args.plans}')
            else:
                plans = []
                for a, b in zip(seq, seq[1:]):
                    pl = self.best_plan(mi, POSES[a], POSES[b])
                    pl['name'] = f'{a}->{b}'
                    plans.append(pl)
            for pl in plans:
                pl['tcp_planned'] = mi.tcp(pl['points'])
                zs = [p[2] for p in pl['tcp_planned']]
                xs = [p[0] for p in pl['tcp_planned']]
                print(f"  {pl['name']:12s} {len(pl['points']):4d} puntos MoveIt -> "
                      f"{len(simplify_path([pl['points'][0]] + pl['points'], 0.5)) - 1:2d} "
                      f"waypoints (duracion MoveIt {pl['moveit_duration_s']:.1f} s)  "
                      f"TCP z {min(zs):.2f}..{max(zs):.2f} m, x {min(xs):.2f}..{max(xs):.2f} m")
            mi.display(plans)
            print('Planes publicados en RViz (display_planned_path): revisa la animacion')
            os.makedirs(self.outdir, exist_ok=True)
            with open(os.path.join(self.outdir, 'plans.json'), 'w') as f:
                json.dump([{k: v for k, v in pl.items() if k != 'tcp_planned'} for pl in plans],
                          f, indent=1)
            print(f"Planes guardados en {os.path.join(self.outdir, 'plans.json')}")
            trajs = [pl['points'] for pl in plans] * self.args.n
            if not self.confirm(trajs):
                return 0
            logger = AxisLogger(self.args.robot_ip, self.args.robot_port, self.args.axis_var,
                            self.args.log_hz)
            logger.start()
            time.sleep(0.5)
            try:
                summary = self.execute(bridge, logger, mi, plans)
            finally:
                logger.stop()
        finally:
            try:
                if not self.args.no_obstacle:
                    mi.set_box(OBSTACLE['name'], None, None, add=False)
            except Exception:   # noqa: BLE001  (mi puede no existir si fallo antes)
                pass
            bridge.close()
        summary['logger_rate_hz'] = (len(logger.samples) /
                                     max(1e-9, logger.samples[-1][0] - logger.samples[0][0])
                                     if len(logger.samples) > 1 else 0)
        summary['logger_errors'] = logger.errors
        self.save(summary, logger.samples)
        return 0 if summary.get('ok') else 1

    def best_plan(self, mi, start, goal):
        """OMPL da UN camino valido, no el mejor: planificar varias veces y quedarse con
        el mas corto en espacio articular, descartando los que llevan el TCP por detras
        del robot (x < --min-tcp-x) o los que no se pueden ejecutar."""
        best, tried, rejected = None, 0, 0
        for _ in range(self.args.plan_tries):
            tried += 1
            try:
                pl = mi.plan(start, goal)
            except RuntimeError:
                rejected += 1
                continue
            pts = pl['points']
            if min(x for x, _, _ in mi.tcp(pts[::5] + [pts[-1]])) < self.args.min_tcp_x:
                rejected += 1
                continue
            pl['length_deg'] = sum(math.dist(p, q) for p, q in zip(pts, pts[1:]))
            if best is None or pl['length_deg'] < best['length_deg']:
                best = pl
        if best is None:
            raise RuntimeError(f'ningun plan valido en {tried} intentos')
        best['plan_tries'], best['plan_rejected'] = tried, rejected
        direct = math.dist(start, goal)
        print(f'    mejor de {tried} planes ({rejected} descartados): '
              f"{best['length_deg']:.0f} deg de camino articular (recta: {direct:.0f} deg)")
        return best

    def execute(self, bridge, logger, mi, plans):
        per = {pl['name']: {'duration': [], 'joint_dev': [], 'tcp_max': [], 'tcp_mean': [],
                            'final': []} for pl in plans}
        ok = True
        for rep in range(self.args.n):
            for pl in plans:
                ev, samples = self.run_traj(bridge, logger, pl['points'], f"{pl['name']}#{rep}")
                if ev['code'] != 0:
                    ok = False
                    print('  abortado: el robot puede no estar donde espera el siguiente tramo')
                    return {'ok': False}
                actual = [a for _, a, _ in samples]
                if len(actual) > 300:
                    actual = actual[::len(actual) // 300 + 1] + [actual[-1]]
                tcp_dev = cartesian_deviation(mi.tcp(actual), pl['tcp_planned'])
                jd = path_deviation(actual, pl['points'])
                r = per[pl['name']]
                r['duration'].append(ev['t_done'] - ev['t_send'])
                r['joint_dev'].append(jd['hausdorff'])
                r['tcp_max'].append(max(tcp_dev))
                r['tcp_mean'].append(statistics.fmean(tcp_dev))
                r['final'].append(ev['final_err_deg'])
                print(f"  {rep + 1}/{self.args.n} {pl['name']:12s} {r['duration'][-1]:5.2f} s  "
                      f"desviacion TCP max {r['tcp_max'][-1] * 1000:5.1f} mm  "
                      f"articular {jd['hausdorff']:.2f} deg")
                time.sleep(self.args.pause)
        summary = {'ok': ok, 'cycle': self.args.cycle, 'segments': {}}
        for pl in plans:
            r = per[pl['name']]
            summary['segments'][pl['name']] = {
                'moveit_points': len(pl['points']),
                'waypoints_after_simplify': len(simplify_path([pl['points'][0]] + pl['points'],
                                                              0.5)) - 1,
                'moveit_duration_s': pl['moveit_duration_s'],
                'duration_s': stats(r['duration']),
                'joint_hausdorff_deg': stats(r['joint_dev']),
                'tcp_dev_max_m': stats(r['tcp_max']),
                'tcp_dev_mean_m': stats(r['tcp_mean']),
                'final_error_deg': stats(r['final']),
            }
        cyc = [sum(per[pl['name']]['duration'][k] for pl in plans) for k in range(self.args.n)]
        summary['cycle_duration_s'] = stats(cyc)
        print(f"Ciclo completo: {fmt_stats(summary['cycle_duration_s'], 's', 1)}")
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
        parser.add_argument('--log-hz', type=float, default=d(0.0),
                            help='frecuencia del registro de ejes (0 = maxima). El registro '
                                 'comparte KUKAVARPROXY con el bridge y puede frenarlo')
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

    s = sub.add_parser('moveit', help='ciclo pick & place planificado por MoveIt '
                       '(requiere moveit.launch.py)')
    s.add_argument('--cycle', default='home,pick,place,home',
                   help=f'secuencia de poses ({", ".join(POSES)})')
    s.add_argument('--plans', default='', help='plans.json de una ejecucion anterior '
                   '(mismas trayectorias para comparar)')
    s.add_argument('-n', type=int, default=5, help='repeticiones del ciclo')
    s.add_argument('--pause', type=float, default=1.0)
    s.add_argument('--plan-tries', type=int, default=15,
                   help='planes por tramo; se usa el mas corto')
    s.add_argument('--min-tcp-x', type=float, default=0.15,
                   help='descartar planes con el TCP por detras de este x (m)')
    s.add_argument('--no-obstacle', action='store_true',
                   help='sin el obstaculo virtual (trayectorias en espacio libre)')

    args = p.parse_args()
    cls = {'latency': Latency, 'response': Response, 'sine': Sine,
           'path': Path, 'repeat': Repeat, 'moveit': MoveItCycle}[args.exp]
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
