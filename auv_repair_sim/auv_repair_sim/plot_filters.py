"""Plots the errors of both filters from the newest log, or from the file given as an argument."""
import csv
import math
import pathlib
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

LOG_DIR = pathlib.Path.home() / 'auv_filter_logs'
COLOURS = {'kalman': '#257de0', 'robot_localization': '#f47230'}
INK, MUTED, GRID = '#191919', '#666666', '#e6e6e6'


def load(path):
    data, states = {f: [] for f in COLOURS}, []
    with open(path) as file:
        for r in csv.DictReader(file):
            est = [float(r[k]) for k in ('x', 'y', 'z', 'yaw')]
            true = [float(r['true_' + k]) for k in ('x', 'y', 'z', 'yaw')]
            t, d = float(r['time']), [a - b for a, b in zip(est, true)]
            data[r['filter']].append((t, math.hypot(d[0], d[1]) * 100, d[2] * 100,
                                      math.degrees(math.atan2(math.sin(d[3]), math.cos(d[3])))))
            if r['mission_state'] and (not states or states[-1][1] != r['mission_state']):
                states.append((t, r['mission_state']))
    return {f: np.array(d) for f, d in data.items() if d}, states


def plot(path):
    data, states = load(path)
    if not data:
        sys.exit(f'No filter data in {path}')
    plt.rcParams.update({'font.size': 10, 'text.color': INK, 'axes.labelcolor': MUTED, 'xtick.color': MUTED, 'ytick.color': MUTED})
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    for ax, k, title in zip(axes, (1, 2, 3), ('Horizontal position error (cm)', 'Depth error (cm)', 'Heading error (degrees)')):
        for f, d in data.items():
            ax.plot(d[:, 0], d[:, k], color=COLOURS[f], lw=1.6, label=f)
        ax.set_title(title, loc='left', fontsize=11, color=INK)
        ax.grid(axis='y', color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        ax.spines[['top', 'right', 'left']].set_visible(False)
        ax.spines['bottom'].set_color(GRID)
        ax.tick_params(length=0)
        ax.margins(x=0)
        for t, _ in states[1:]:
            ax.axvline(t, color=GRID, lw=0.8, zorder=0)
    axes[0].set_ylim(bottom=0)
    end, previous = axes[0].get_xlim()[1], -1e9
    for t, s in states[1:]:                                     # state names; skipped where they would overlap
        if t - previous > 0.05 * (end - axes[0].get_xlim()[0]) and end - t > 3:
            axes[2].annotate(s, (t, 0), xycoords=('data', 'axes fraction'), xytext=(2, 3), textcoords='offset points', fontsize=7, color=MUTED)
            previous = t
    axes[2].set_xlabel('Simulation time (s)')
    fig.suptitle('Position filters compared with the true motion', x=0.01, ha='left', fontsize=13, color=INK)
    fig.legend(*axes[0].get_legend_handles_labels(), loc='upper right', ncol=2, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    out = pathlib.Path(path).with_suffix('.png')
    fig.savefig(out, dpi=160, facecolor='white')
    return out


def main():
    logs = sorted(LOG_DIR.glob('run_*.csv'))
    if len(sys.argv) < 2 and not logs:
        sys.exit(f'No logs in {LOG_DIR}. Run the simulation first.')
    print('Saved', plot(sys.argv[1] if len(sys.argv) > 1 else logs[-1]))
