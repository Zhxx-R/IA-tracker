#!/usr/bin/python3
"""Plot individual replay traces without treating repeats as independent scenes."""
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import numpy as np


def plot(paths, output):
    data = [np.genfromtxt(p / 'trace.csv', delimiter=',', names=True) for p in paths]
    time = np.arange(len(data[0])) / 20
    for rows in data[1:]:
        for key in ('qx', 'qy'):
            np.testing.assert_allclose(rows[key], data[0][key], atol=1e-6)
    fig, (ax, view, dist) = plt.subplots(3, 1, figsize=(11, 6), sharex=True,
                                       gridspec_kw={'height_ratios': [1.4, 1, 1]})
    fig.subplots_adjust(left=.11, right=.945, bottom=.10, top=.88, hspace=.24)
    fig.text(.11, .95, 'IA-Tracker   /   Visibility on the recorded target path', fontsize=15, weight='bold')
    fig.text(.11, .91, 'ROS closed loop    •    Map 2027    •    117.5° field of view    •    5 m range    •    20 Hz', color='#425563')
    for i, (path, rows) in enumerate(zip(paths, data)):
        lost = rows['lost'].astype(bool)
        y = len(paths) - i
        ax.barh(y, len(rows)/20, color='#d7e9e7', height=.74)
        changes = np.diff(np.r_[0, lost.astype(int), 0])
        for start, end in zip(np.where(changes == 1)[0], np.where(changes == -1)[0]):
            ax.barh(y, (end-start)/20, left=start/20, height=.74, color='#bc4225')
        ax.text(time[-1]+1, y, f'{lost.sum()/20:.2f} s', va='center', fontsize=9)
    ax.set_yticks(range(len(paths), 0, -1))
    ax.set_yticklabels([p.name for p in paths])
    ax.set_ylabel('Replay')
    ax.legend(handles=[Patch(color='#d7e9e7', label='Visible'), Patch(color='#bc4225', label='Lost')],
              loc='lower right', bbox_to_anchor=(1.01, 1), ncol=2, frameon=False)
    ax.set_xlim(0, len(time)/20)
    for panel, key, label in [(view, 'angle_deg', 'Bearing (°)'), (dist, 'dist_m', 'Distance (m)')]:
        for source, color in zip(data[-3:], ['#28776f', '#627795', '#d09a44']):
            panel.plot(time, source[key], color=color, lw=.95, alpha=.85)
        panel.set_ylabel(label)
        panel.set_title('Mode E with braking  /  three repeats', loc='left', fontsize=9, color='#425563')
    for a in (45, 58.75):
        view.axhline(a, color='#bc4225', ls='--', lw=.9)
        view.text(time[-1]+1, a, f'{a}°', fontsize=8, va='center')
    view.set_ylim(0, 65)
    dist.set_ylim(bottom=0)
    dist.set_xlabel('Time (s)')
    for panel in (ax, view, dist):
        panel.grid(axis='x', color='#dde4ea', lw=.6)
        for edge in ('top', 'right', 'left'):
            panel.spines[edge].set_visible(False)
        panel.tick_params(length=0, pad=5)
    fig.savefig(output, dpi=155)


if __name__ == '__main__':
    plot([Path(s) for s in sys.argv[2:]], sys.argv[1])
