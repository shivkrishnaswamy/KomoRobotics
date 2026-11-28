#!/usr/bin/env python3
"""
Plots drives logged by pose_logger.py: ground truth vs EKF odometry vs SLAM localization.

  ros2 run neos_sim plot_runs.py /workspace/eval/drive1.csv /workspace/eval/drive2.csv /workspace/eval/drive3.csv

Only needs numpy + matplotlib, so it also runs on the host (python3 plot_runs.py ...).

Outputs (in --out, default <csv folder>/plots):
  <run>.png    per drive: path overlay, position error and heading error vs distance travelled
  summary.png  every drive's error curves on one set of axes
  summary.csv  RMSE / max / final error per drive and method (also printed)

ALIGNMENT: ground truth is in the Gazebo world frame, while odom (EKF) and map (SLAM) start wherever the robot was
when they started. Each estimate is rigidly moved so its first sample sits exactly on ground truth's pose at that
same instant. This removes only the starting offset. Drift that happens after that is kept, which is what is being
measured. Don't use a best-fit alignment over the whole path here: it spreads the drift out and makes the
odometry look better than it is.

Error is plotted against distance travelled, not time, because odometry drift grows with distance driven (it stops
growing while the robot sits still).
"""

import argparse
import csv
import os

import numpy as np
import matplotlib

# Colours by role. Ground truth is the reference, so it is neutral ink. The two estimates use categorical slots 1 and 2
GT_COLOR = '#191919'
METHODS = {               # key: (CSV column prefix, label, colour)
    'slam': ('slam', 'SLAM localization', '#257de0'),
    'ekf':  ('ekf',  'EKF odometry',      '#f47230'),
}
GRID_COLOR = '#e6e6e6'
TEXT_SECONDARY = '#666666'


def load(path):
    # Blank SLAM cells (SLAM not up yet) become NaN
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise SystemExit(f'{path} has no data rows')
    return {k: np.array([float(r[k]) if r[k] != '' else np.nan for r in rows]) for k in rows[0]}


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))   # Angle into [-pi, pi]


def align_to_gt(x, y, yaw, gx, gy, gyaw):
    """Rigid 2D transform of the estimate so its first valid sample equals ground truth at that sample."""
    valid = ~np.isnan(x)
    if not valid.any():
        return x, y, yaw
    i = np.argmax(valid)                       # First sample this source has
    dyaw = gyaw[i] - yaw[i]                    # Rotation that takes the estimate's heading onto ground truth's
    c, s = np.cos(dyaw), np.sin(dyaw)
    dx, dy = x - x[i], y - y[i]                # Rotate about the estimate's first point, then move it onto ground truth's
    return gx[i] + c * dx - s * dy, gy[i] + s * dx + c * dy, wrap(yaw + dyaw)


def analyse(d):
    gx, gy, gyaw = d['gt_x'], d['gt_y'], d['gt_yaw']
    dist = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(gx), np.diff(gy)))])   # Metres driven so far
    out = {'gt': (gx, gy), 'dist': dist}
    for key, (prefix, _, _) in METHODS.items():
        x, y, yaw = align_to_gt(d[f'{prefix}_x'], d[f'{prefix}_y'], d[f'{prefix}_yaw'], gx, gy, gyaw)
        out[key] = {
            'x': x, 'y': y,
            'pos_err': np.hypot(x - gx, y - gy),                       # m
            'yaw_err': np.degrees(np.abs(wrap(yaw - gyaw))),           # deg
        }
    return out


def stats(err):
    e = err[~np.isnan(err)]
    if e.size == 0:
        return [np.nan] * 3
    return [float(np.sqrt(np.mean(e ** 2))), float(e.max()), float(e[-1])]


def style(ax, xlabel, ylabel):
    ax.set_xlabel(xlabel, color=TEXT_SECONDARY)
    ax.set_ylabel(ylabel, color=TEXT_SECONDARY)
    ax.grid(True, color=GRID_COLOR, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    for side in ('left', 'bottom'):
        ax.spines[side].set_color('#c4c4c4')
    ax.tick_params(colors=TEXT_SECONDARY)


def plot_run(name, a, out_dir, plt):
    fig, (ax_xy, ax_pos, ax_yaw) = plt.subplots(1, 3, figsize=(17, 5.2), gridspec_kw={'width_ratios': [1.3, 1, 1]})
    fig.suptitle(f'{name}: {a["dist"][-1]:.1f} m driven', x=0.01, ha='left', fontsize=13, fontweight='bold')

    # Path overlay. Ground truth drawn last and on top as the reference
    for key, (_, label, color) in METHODS.items():
        ax_xy.plot(a[key]['x'], a[key]['y'], color=color, linewidth=1.6, label=label)
    gx, gy = a['gt']
    ax_xy.plot(gx, gy, color=GT_COLOR, linewidth=1.6, linestyle='--', label='Ground truth')
    ax_xy.plot(gx[0], gy[0], 'o', color=GT_COLOR, markersize=8, markeredgecolor='white', markeredgewidth=2, zorder=5)
    ax_xy.annotate('start', (gx[0], gy[0]), xytext=(8, 8), textcoords='offset points', color=TEXT_SECONDARY)
    ax_xy.set_aspect('equal', adjustable='datalim')
    ax_xy.set_title('Path (world frame)', loc='left')
    style(ax_xy, 'x (m)', 'y (m)')
    ax_xy.legend(frameon=False, loc='best')

    # Error vs distance, with the final value labelled directly at the end of each line
    for ax, field, unit, title in ((ax_pos, 'pos_err', 'm', 'Position error'),
                                   (ax_yaw, 'yaw_err', '°', 'Heading error')):
        for key, (_, label, color) in METHODS.items():
            err = a[key][field]
            ax.plot(a['dist'], err, color=color, linewidth=1.6, label=label)
            valid = np.where(~np.isnan(err))[0]
            if valid.size:
                j = valid[-1]
                ax.annotate(f'{err[j]:.2f} {unit}', (a['dist'][j], err[j]), xytext=(4, 0),
                            textcoords='offset points', va='center', color=TEXT_SECONDARY, fontsize=9)
        ax.set_ylim(bottom=0)
        ax.set_title(title, loc='left')
        style(ax, 'distance travelled (m)', f'error ({unit})')
        ax.legend(frameon=False, loc='upper left')

    fig.tight_layout()
    path = os.path.join(out_dir, f'{name}.png')
    fig.savefig(path, dpi=150)
    return fig, path


def plot_summary(analyses, out_dir, plt):
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.8))
    fig.suptitle(f'All drives ({len(analyses)})', x=0.01, ha='left', fontsize=13, fontweight='bold')
    for ax, field, unit, title in ((axes[0], 'pos_err', 'm', 'Position error'),
                                   (axes[1], 'yaw_err', '°', 'Heading error')):
        for key, (_, label, color) in METHODS.items():
            for i, (_, a) in enumerate(analyses):
                # Colour = method, one thin line per drive. Only the first line of each method goes in the legend
                ax.plot(a['dist'], a[key][field], color=color, linewidth=1.3, alpha=0.85,
                        label=label if i == 0 else None)
        ax.set_ylim(bottom=0)
        ax.set_title(f'{title} (one line per drive)', loc='left')
        style(ax, 'distance travelled (m)', f'error ({unit})')
        ax.legend(frameon=False, loc='upper left')
    fig.tight_layout()
    path = os.path.join(out_dir, 'summary.png')
    fig.savefig(path, dpi=150)
    return fig, path


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('csvs', nargs='+', help='CSV files written by pose_logger.py')
    p.add_argument('--out', help='Output folder (default: <first csv folder>/plots)')
    p.add_argument('--show', action='store_true', help='Also open the figures in a window')
    args = p.parse_args()

    if not args.show:
        matplotlib.use('Agg')   # Write files only, works in the container without a display
    import matplotlib.pyplot as plt

    out_dir = args.out or os.path.join(os.path.dirname(os.path.abspath(args.csvs[0])), 'plots')
    os.makedirs(out_dir, exist_ok=True)

    analyses = []
    table = []
    for path in args.csvs:
        name = os.path.splitext(os.path.basename(path))[0]
        a = analyse(load(path))
        analyses.append((name, a))
        _, png = plot_run(name, a, out_dir, plt)
        print(f'wrote {png}')
        for key, (_, label, _) in METHODS.items():
            table.append([name, label, f'{a["dist"][-1]:.1f}']
                         + [f'{v:.3f}' for v in stats(a[key]['pos_err'])]
                         + [f'{v:.2f}' for v in stats(a[key]['yaw_err'])])

    _, png = plot_summary(analyses, out_dir, plt)
    print(f'wrote {png}')

    header = ['run', 'method', 'dist_m', 'pos_rmse_m', 'pos_max_m', 'pos_final_m',
              'yaw_rmse_deg', 'yaw_max_deg', 'yaw_final_deg']
    with open(os.path.join(out_dir, 'summary.csv'), 'w', newline='') as f:
        csv.writer(f).writerows([header] + table)

    widths = [max(len(str(r[i])) for r in [header] + table) for i in range(len(header))]
    print()
    for r in [header] + table:
        print('  '.join(str(v).rjust(w) for v, w in zip(r, widths)))

    if args.show:
        plt.show()


if __name__ == '__main__':
    main()
