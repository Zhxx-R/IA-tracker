#!/usr/bin/python3
"""Metrics at the simulator tick rate. Loss episodes are not merged or debounced."""
from pathlib import Path
import csv
import re
import sys
import numpy as np


def summarize(directory):
    path = Path(directory)
    t = np.atleast_1d(np.genfromtxt(path / 'trace.csv', delimiter=',', names=True))
    lost = t['lost'].astype(bool)
    starts = np.where(lost & ~np.r_[False, lost[:-1]])[0]
    ends = np.where(lost & ~np.r_[lost[1:], False])[0] + 1
    def cause(i):
        return '+'.join(key for key in ('occ', 'fov', 'range') if t[key][i])
    with (path / 'loss.csv').open('w') as out:
        writer = csv.writer(out)
        writer.writerow(['start_s', 'duration_s', 'cause', 'angle_deg', 'dist_m'])
        for i, j in zip(starts, ends):
            writer.writerow([i/20, (j-i)/20, cause(i), t['angle_deg'][i], t['dist_m'][i]])
    visible = t[~lost]
    # Counterfactual threshold only. A narrower detector would alter the loop.
    outside90 = np.count_nonzero(t['angle_deg'] >= 45.) / 20
    dv = np.abs(np.diff(t['v']))
    ds = np.rad2deg(np.abs(np.diff(t['steer'])))
    x, y = t['qx'] - t['x'], t['qy'] - t['y']
    c, s = np.cos(t['yaw']), np.sin(t['yaw'])
    gap = np.hypot(np.maximum(0, abs(x*c + y*s) - 0.5),
                   np.maximum(0, abs(y*c - x*s) - 0.4)) - 0.25
    log = (path / 'launch.log').read_text(errors='ignore')
    search = [float(ms) for ms in re.findall(r'reuse=0 init_ms=([\d.]+) ', log)]
    solve = [float(ms) for ms in re.findall(r'mpc_ms=([\d.]+)', log)]
    def percentile(v, p=95):
        return np.percentile(v, p) if len(v) else np.nan
    return dict(run=path.name, frames=len(t), lost_s=lost.sum()/20,
                first_s=starts[0]/20 if starts.size else np.nan,
                over45_s=outside90, episodes=len(starts), occ=int(t['occ'][starts].sum()),
                fov=int(t['fov'][starts].sum()), far=int(t['range'][starts].sum()),
                max_loss_s=max(ends-starts, default=0)/20,
                mean_deg=visible['angle_deg'].mean(), p95_deg=percentile(visible['angle_deg']),
                peak_dv=max(dv, default=0.), peak_dsteer_deg=max(ds, default=0.),
                mean_m=visible['dist_m'].mean(), min_m=t['dist_m'].min(),
                min_wall_m=t['wall_m'].min(), min_target_gap_m=gap.min(),
                reverse_s=(t['v'] < -0.05).sum()/20, vmax=abs(t['v']).max(),
                steer_max_deg=np.rad2deg(abs(t['steer']).max()),
                search_n=len(search), search_med_ms=percentile(search, 50),
                search_p95_ms=percentile(search), mpc_p95_ms=percentile(solve))


if __name__ == '__main__':
    for index, folder in enumerate(sys.argv[1:]):
        metrics = summarize(folder)
        if not index:
            writer = csv.writer(sys.stdout, lineterminator='\n')
            writer.writerow(metrics)
        writer.writerow(round(v, 3) if isinstance(v, float) else v for v in metrics.values())
