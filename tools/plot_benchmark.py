#!/usr/bin/env python3
"""Graficas de los resultados de tools/benchmark.py.

    python3 tools/plot_benchmark.py ~/kuka_benchmarks/20261012-101500_sine_stream
    python3 tools/plot_benchmark.py ~/kuka_benchmarks/*_path_*      # compara varias

Guarda PNG (y PDF para el articulo) dentro de cada carpeta; si se pasan varias del
mismo experimento, ademas una comparativa en la carpeta padre.
"""

import csv
import json
import os
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def load(folder):
    with open(os.path.join(folder, 'summary.json')) as f:
        data = json.load(f)
    samples, events = [], []
    path = os.path.join(folder, 'samples.csv')
    if os.path.exists(path):
        with open(path) as f:
            for r in csv.DictReader(f):
                samples.append((float(r['t']), [float(r[f'a{i}']) for i in range(1, 7)]))
    path = os.path.join(folder, 'events.csv')
    if os.path.exists(path):
        with open(path) as f:
            events = list(csv.DictReader(f))
    return data, samples, events


def label_of(data):
    m = data['meta']
    proto = m.get('controller', {}).get('protocol', '')
    return m.get('label') or f"{proto} ov{m.get('controller', {}).get('$OV_PRO', '?')}"


def save(fig, folder, name):
    for ext in ('png', 'pdf'):
        fig.savefig(os.path.join(folder, f'{name}.{ext}'), dpi=200, bbox_inches='tight')
    plt.close(fig)
    print(f'  {os.path.join(folder, name)}.png')


def plot_latency(folder, data):
    reads, writes = [], []
    with open(os.path.join(folder, 'latency.csv')) as f:
        for r in csv.DictReader(f):
            (reads if r['kind'] == 'read' else writes).append(float(r['seconds']) * 1000)
    fig, ax = plt.subplots(figsize=(6, 3.5))
    ax.hist(reads, bins=60, alpha=0.7, label='lectura $AXIS_ACT')
    ax.hist(writes, bins=60, alpha=0.7, label='escritura INT')
    ax.set_xlabel('latencia [ms]')
    ax.set_ylabel('muestras')
    ax.legend()
    ax.set_title('Latencia KUKAVARPROXY')
    save(fig, folder, 'latency_hist')


def plot_response(folder, data, events):
    resp = [(float(e['t_move']) - float(e['t_send'])) * 1000
            for e in events if e.get('t_move') not in ('', None) and e['code'] == '0']
    fig, ax = plt.subplots(figsize=(6, 3.5))
    ax.hist(resp, bins=max(5, len(resp) // 2))
    ax.set_xlabel('tiempo de respuesta [ms]')
    ax.set_ylabel('movimientos')
    ax.set_title(f'Tiempo de respuesta ({label_of(data)})')
    save(fig, folder, 'response_hist')


def plot_motion(folder, data, samples, events):
    if not samples:
        return
    t = [s[0] for s in samples]
    moving = [i for i in range(6)
              if max(s[1][i] for s in samples) - min(s[1][i] for s in samples) > 0.05]
    fig, axes = plt.subplots(len(moving) or 1, 1, figsize=(7, 1.8 * max(1, len(moving))),
                             sharex=True, squeeze=False)
    for ax, i in zip(axes[:, 0], moving):
        ax.plot(t, [s[1][i] for s in samples], lw=1)
        ax.set_ylabel(f'A{i + 1} [deg]')
        for e in events:
            if e.get('t_send'):
                ax.axvline(float(e['t_send']), color='0.7', lw=0.5)
    axes[-1, 0].set_xlabel('t [s]')
    fig.suptitle(f"{data['meta']['experiment']} ({label_of(data)})")
    save(fig, folder, 'joints')

    if len(moving) >= 2:   # camino en el plano de los dos ejes que mas se mueven
        i, j = moving[:2]
        fig, ax = plt.subplots(figsize=(4.5, 4.5))
        ax.plot([s[1][i] for s in samples], [s[1][j] for s in samples], lw=1)
        ax.set_xlabel(f'A{i + 1} [deg]')
        ax.set_ylabel(f'A{j + 1} [deg]')
        ax.set_aspect('equal', adjustable='datalim')
        ax.set_title(f'Camino articular ({label_of(data)})')
        save(fig, folder, 'path_plane')


def compare(folders):
    loaded = [(f, *load(f)) for f in folders]
    exp = loaded[0][1]['meta']['experiment']
    if any(d['meta']['experiment'] != exp for _, d, _, _ in loaded):
        print('Comparativa omitida: experimentos distintos')
        return
    parent = os.path.dirname(os.path.abspath(folders[0]))
    fig, ax = plt.subplots(figsize=(7, 3.5))
    for f, d, samples, _ in loaded:
        if not samples:
            continue
        moving = max(range(6), key=lambda i: max(s[1][i] for s in samples) -
                     min(s[1][i] for s in samples))
        ax.plot([s[0] for s in samples], [s[1][moving] for s in samples], lw=1,
                label=f'{label_of(d)} (A{moving + 1})')
    ax.set_xlabel('t [s]')
    ax.set_ylabel('posicion [deg]')
    ax.legend(fontsize=8)
    ax.set_title(f'Comparativa: {exp}')
    save(fig, parent, f'compare_{exp}')
    print('\n  etiqueta                    resumen')
    for f, d, _, _ in loaded:
        s = d['summary']
        key = {'path': 'duration_s', 'response': 'response_s', 'repeat': 'final_error_deg',
               'latency': 'read_axis_act_s'}.get(exp)
        val = s.get(key, {}).get('mean') if key else s.get('actual_duration_s')
        print(f'  {label_of(d):26s}  {key or "actual_duration_s"} = {val}')


def main():
    folders = [f for f in sys.argv[1:] if os.path.isdir(f)]
    if not folders:
        print(__doc__)
        return 1
    for folder in folders:
        data, samples, events = load(folder)
        exp = data['meta']['experiment']
        print(f'{folder} ({exp})')
        if exp == 'latency':
            plot_latency(folder, data)
        else:
            if exp == 'response':
                plot_response(folder, data, events)
            plot_motion(folder, data, samples, events)
    if len(folders) > 1:
        compare(folders)
    return 0


if __name__ == '__main__':
    sys.exit(main())
